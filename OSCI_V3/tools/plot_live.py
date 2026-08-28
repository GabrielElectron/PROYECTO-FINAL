"""Grafica en tiempo real los ocho canales del AD7606."""

import argparse
from collections import deque
from itertools import islice
import math
import threading
import time

import pyqtgraph as pg
from pyqtgraph.Qt import QtCore, QtWidgets
import serial

from capture import ENCODER_COUNTS_PER_REV, FRAME, MAGIC, crc16_ccitt


SAMPLE_RATE_HZ = 10_000
HX711_NOT_READY = -(1 << 31)
HX711_COUNTS_PER_GRAM = 104.59993038674033
STANDARD_GRAVITY_M_S2 = 9.80665
TORQUE_ARM_LENGTH_M = 0.5
# Relacion entre la magnitud real y la tension medida por cada canal del ADC.
# CH4, CH5 y CH6 quedan con ganancia nominal hasta medir sus factores reales.
CHANNEL_SCALE_FACTORS = (98.50, 98.50, 98.50, 2.125, 2.125, 2.125, 1.0, 1.0)


class FrameReader(threading.Thread):
    def __init__(self, port: serial.Serial, history: deque, lock: threading.Lock):
        super().__init__(daemon=True)
        self.port = port
        self.history = history
        self.lock = lock
        self.stop_event = threading.Event()
        self.buffer = bytearray()
        self.valid_frames = 0
        self.bad_crc = 0
        self.busy_timeouts = 0
        self.buffer_overflows = 0
        self.sequence_gaps = 0
        self.last_sequence = None
        self.hx711_zero = None

    def run(self):
        while not self.stop_event.is_set():
            chunk = self.port.read(self.port.in_waiting or FRAME.size)
            if not chunk:
                continue
            self.buffer.extend(chunk)
            self._decode_available_frames()

    def _decode_available_frames(self):
        while True:
            start = self.buffer.find(MAGIC)
            if start < 0:
                # Conserva un posible primer byte del magic entre lecturas.
                self.buffer[:] = self.buffer[-1:] if self.buffer[-1:] == MAGIC[:1] else b""
                return
            if start:
                del self.buffer[:start]
            if len(self.buffer) < FRAME.size:
                return

            raw = bytes(self.buffer[: FRAME.size])
            values = FRAME.unpack(raw)
            if crc16_ccitt(raw[2:-2]) != values[-1]:
                self.bad_crc += 1
                del self.buffer[0]
                continue

            del self.buffer[: FRAME.size]
            _, sequence, *tail = values
            with self.lock:
                if self.last_sequence is not None:
                    self.sequence_gaps += (sequence - self.last_sequence - 1) & 0xFFFFFFFF
                self.last_sequence = sequence
                self.history.append((sequence, *tail[:10]))
                self.busy_timeouts = tail[10]
                self.buffer_overflows = tail[11]
                self.valid_frames += 1


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "port",
        nargs="?",
        default="COM8",
        help="Puerto de la Pico (predeterminado: COM8)",
    )
    parser.add_argument("--seconds", type=float, default=10.0, help="Ventana visible en segundos")
    parser.add_argument("--range", type=float, choices=(5.0, 10.0), default=10.0, dest="voltage_range")
    parser.add_argument("--max-points", type=int, default=5000, help="Puntos dibujados por canal")
    parser.add_argument(
        "--speed-window-ms",
        type=float,
        default=20.0,
        help="Ventana para calcular la velocidad del encoder en ms",
    )
    parser.add_argument(
        "--motor-poles",
        type=int,
        default=4,
        help="Cantidad de polos del motor para calcular la frecuencia electrica",
    )
    args = parser.parse_args()

    if args.speed_window_ms <= 0:
        parser.error("--speed-window-ms debe ser mayor que cero")
    if args.motor_poles <= 0 or args.motor_poles % 2:
        parser.error("--motor-poles debe ser un numero par mayor que cero")

    history_size = max(2, round(SAMPLE_RATE_HZ * args.seconds))
    history = deque(maxlen=history_size)
    lock = threading.Lock()

    with serial.Serial(args.port, 2_000_000, timeout=0.1) as port:
        port.reset_input_buffer()
        reader = FrameReader(port, history, lock)
        reader.start()

        app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
        pg.setConfigOptions(antialias=False)

        window = QtWidgets.QMainWindow()
        window.setWindowTitle("AD7606 - Canales en tiempo real")
        window.resize(1400, 900)

        central_widget = QtWidgets.QWidget()
        main_layout = QtWidgets.QHBoxLayout(central_widget)
        main_layout.setContentsMargins(0, 0, 0, 0)
        main_layout.setSpacing(0)
        window.setCentralWidget(central_widget)

        graphics = pg.GraphicsLayoutWidget()
        main_layout.addWidget(graphics, 1)

        tools_container = QtWidgets.QWidget()
        tools_container.setFixedWidth(580)
        tools_container.setStyleSheet("background: #30343b;")
        tools_container_layout = QtWidgets.QStackedLayout(tools_container)
        tools_container_layout.setContentsMargins(0, 0, 0, 0)

        tools_panel = QtWidgets.QFrame(tools_container)
        tools_panel.setStyleSheet(
            "QFrame { background: #25282e; color: #f0f0f0; }"
            "QPushButton { background: #3a3f48; border: 1px solid #555b66;"
            " border-radius: 4px; padding: 8px; text-align: left; }"
            "QPushButton:hover { background: #484e59; }"
            "QPushButton:checked { background: #8a5a16; }"
        )
        tools_layout = QtWidgets.QVBoxLayout(tools_panel)
        tools_layout.setContentsMargins(16, 16, 16, 16)
        tools_layout.setSpacing(10)

        pause_button = QtWidgets.QPushButton("RUN")
        pause_button.setCheckable(True)
        pause_button.setFixedHeight(48)
        pause_button.setSizePolicy(
            QtWidgets.QSizePolicy.Policy.Expanding,
            QtWidgets.QSizePolicy.Policy.Fixed,
        )

        def update_run_button(stopped):
            background_color = "#b32622" if stopped else "#178a43"
            hover_color = "#d32f2f" if stopped else "#20a653"
            border_color = "#ff5252" if stopped else "#39d978"
            pause_button.setText("STOP" if stopped else "RUN")
            pause_button.setStyleSheet(
                "QPushButton {"
                f" background: {background_color}; color: #ffffff;"
                f" border: 2px solid {border_color};"
                " border-radius: 4px; padding: 0;"
                " text-align: center; font-weight: bold; font-size: 18px;"
                "}"
                f"QPushButton:hover {{ background: {hover_color}; color: #ffffff; }}"
            )

        pause_button.toggled.connect(update_run_button)
        update_run_button(False)
        tools_layout.addWidget(pause_button)

        record_test_button = QtWidgets.QPushButton("Grabar ensayo")
        record_test_button.setFixedHeight(38)
        record_test_button.setSizePolicy(
            QtWidgets.QSizePolicy.Policy.Expanding,
            QtWidgets.QSizePolicy.Policy.Fixed,
        )
        record_test_button.setStyleSheet(
            "QPushButton {"
            " background: #178a43; color: #ffffff;"
            " border: 2px solid #39d978;"
            " border-radius: 4px; padding: 0;"
            " text-align: center; font-weight: bold; font-size: 15px;"
            "}"
            "QPushButton:hover { background: #20a653; color: #ffffff; }"
        )
        tools_layout.addWidget(record_test_button)

        stop_test_button = QtWidgets.QPushButton("Detener ensayo")
        stop_test_button.setFixedHeight(38)
        stop_test_button.setSizePolicy(
            QtWidgets.QSizePolicy.Policy.Expanding,
            QtWidgets.QSizePolicy.Policy.Fixed,
        )
        stop_test_button.setStyleSheet(
            "QPushButton {"
            " background: #b32622; color: #ffffff;"
            " border: 2px solid #ff5252;"
            " border-radius: 4px; padding: 0;"
            " text-align: center; font-weight: bold; font-size: 15px;"
            "}"
            "QPushButton:hover { background: #d32f2f; color: #ffffff; }"
            "QPushButton:disabled {"
            " background: #454950; color: #8f949c; border-color: #626770;"
            "}"
        )
        stop_test_button.setEnabled(False)
        tools_layout.addWidget(stop_test_button)

        test_status_label = QtWidgets.QLabel("Ensayo: detenido")
        test_status_label.setAlignment(
            QtCore.Qt.AlignmentFlag.AlignRight
            | QtCore.Qt.AlignmentFlag.AlignVCenter
        )
        test_status_label.setFixedHeight(20)
        test_status_label.setStyleSheet(
            "QLabel {"
            " background: transparent; color: #ffffff;"
            " border: none; padding: 0;"
            " font-size: 12px;"
            "}"
        )
        tools_layout.addWidget(test_status_label)

        channels_grid_widget = QtWidgets.QWidget()
        channels_grid = QtWidgets.QGridLayout(channels_grid_widget)
        channels_grid.setContentsMargins(0, 0, 0, 0)
        channels_grid.setHorizontalSpacing(8)
        channels_grid.setVerticalSpacing(8)
        channels_grid.setColumnStretch(0, 1)
        channels_grid.setColumnStretch(1, 1)

        channel_1_box = QtWidgets.QFrame()
        channel_1_box.setStyleSheet(
            "QFrame#channelBox {"
            " background: #25282e; border: 1px solid #ffffff;"
            " border-radius: 4px;"
            "}"
        )
        channel_1_box.setObjectName("channelBox")
        channel_1_layout = QtWidgets.QVBoxLayout(channel_1_box)
        channel_1_layout.setContentsMargins(10, 7, 10, 9)
        channel_1_layout.setSpacing(5)

        channel_1_header = QtWidgets.QLabel("CH1 (VAB)")
        channel_1_header.setStyleSheet(
            "color: #ffff00; border: none; font-size: 16px; font-weight: bold;"
        )
        channel_1_layout.addWidget(channel_1_header)
        channel_1_box.value_header = channel_1_header

        channel_1_mode_layout = QtWidgets.QHBoxLayout()
        channel_1_mode_layout.setContentsMargins(0, 0, 0, 0)
        channel_1_mode_layout.setSpacing(12)
        channel_1_mode_group = QtWidgets.QButtonGroup(channel_1_box)
        channel_1_mode_buttons = {}
        for mode in ("AC", "DC", "OFF"):
            mode_button = QtWidgets.QRadioButton(mode)
            mode_button.setStyleSheet(
                "QRadioButton { color: #ffffff; border: none; font-size: 12px; }"
                "QRadioButton::indicator { width: 16px; height: 16px; }"
                "QRadioButton::indicator:unchecked {"
                " border: 2px solid #d8d8d8; border-radius: 8px;"
                " background: #25282e;"
                "}"
                "QRadioButton::indicator:checked {"
                " border: 2px solid #ffffff; border-radius: 8px;"
                " background: #ffff00;"
                "}"
            )
            channel_1_mode_group.addButton(mode_button)
            channel_1_mode_buttons[mode] = mode_button
            channel_1_mode_layout.addWidget(mode_button)
        channel_1_mode_buttons["DC"].setChecked(True)
        channel_1_layout.addLayout(channel_1_mode_layout)

        channel_1_rms_button = QtWidgets.QPushButton("RMS")
        channel_1_rms_button.setCheckable(True)
        channel_1_rms_button.setFixedHeight(28)
        channel_1_rms_button.setStyleSheet(
            "QPushButton {"
            " background: #25282e; color: #ffffff;"
            " border: 1px solid #737982; border-radius: 4px;"
            " padding: 0; text-align: center; font-size: 12px; font-weight: bold;"
            "}"
            "QPushButton:hover { background: #30343b; color: #ffffff; }"
            "QPushButton:checked {"
            " background: #178a43; color: #ffffff; border-color: #39d978;"
            "}"
        )
        channel_1_layout.addWidget(channel_1_rms_button)

        channel_1_volts_div = QtWidgets.QComboBox()
        channel_1_volts_div.setStyleSheet(
            "QComboBox {"
            " background: #30343b; color: #ffffff;"
            " border: 1px solid #737982; border-radius: 3px; padding: 4px 8px;"
            "}"
            "QComboBox QAbstractItemView {"
            " background: #30343b; color: #ffffff; selection-background-color: #555b66;"
            "}"
        )
        default_ch1_volts_div = args.voltage_range / 4.0
        volts_div_values = sorted(
            {0.01, 0.02, 0.05, 0.1, 0.2, 0.5, 1.0, 2.0, 5.0, 10.0,
             20.0, 50.0, 100.0, 200.0, 500.0,
             default_ch1_volts_div}
        )
        for volts_div in volts_div_values:
            channel_1_volts_div.addItem(f"{volts_div:g} V", volts_div)
        default_index = channel_1_volts_div.findData(default_ch1_volts_div)
        channel_1_volts_div.setCurrentIndex(default_index)
        # CH1 representa una tension escalada x103,04, igual que CH3 se inicia
        # en 100 V/div para mostrar la forma de onda completa.
        channel_1_volts_div.setCurrentIndex(channel_1_volts_div.findData(100.0))
        channel_1_layout.addWidget(channel_1_volts_div)
        channels_grid.addWidget(channel_1_box, 0, 0)

        channel_2_box = QtWidgets.QFrame()
        channel_2_box.setObjectName("channelBox")
        channel_2_box.setStyleSheet(
            "QFrame#channelBox {"
            " background: #25282e; border: 1px solid #ffffff;"
            " border-radius: 4px;"
            "}"
        )
        channel_2_layout = QtWidgets.QVBoxLayout(channel_2_box)
        channel_2_layout.setContentsMargins(10, 7, 10, 9)
        channel_2_layout.setSpacing(5)

        channel_2_header = QtWidgets.QLabel("CH2 (VBC)")
        channel_2_header.setStyleSheet(
            "color: #00ffff; border: none; font-size: 16px; font-weight: bold;"
        )
        channel_2_layout.addWidget(channel_2_header)
        channel_2_box.value_header = channel_2_header

        channel_2_mode_layout = QtWidgets.QHBoxLayout()
        channel_2_mode_layout.setContentsMargins(0, 0, 0, 0)
        channel_2_mode_layout.setSpacing(12)
        channel_2_mode_group = QtWidgets.QButtonGroup(channel_2_box)
        channel_2_mode_buttons = {}
        for mode in ("AC", "DC", "OFF"):
            mode_button = QtWidgets.QRadioButton(mode)
            mode_button.setStyleSheet(
                "QRadioButton { color: #ffffff; border: none; font-size: 12px; }"
                "QRadioButton::indicator { width: 16px; height: 16px; }"
                "QRadioButton::indicator:unchecked {"
                " border: 2px solid #d8d8d8; border-radius: 8px;"
                " background: #25282e;"
                "}"
                "QRadioButton::indicator:checked {"
                " border: 2px solid #ffffff; border-radius: 8px;"
                " background: #00ffff;"
                "}"
            )
            channel_2_mode_group.addButton(mode_button)
            channel_2_mode_buttons[mode] = mode_button
            channel_2_mode_layout.addWidget(mode_button)
        channel_2_mode_buttons["DC"].setChecked(True)
        channel_2_layout.addLayout(channel_2_mode_layout)

        channel_2_rms_button = QtWidgets.QPushButton("RMS")
        channel_2_rms_button.setCheckable(True)
        channel_2_rms_button.setFixedHeight(28)
        channel_2_rms_button.setStyleSheet(
            "QPushButton {"
            " background: #25282e; color: #ffffff;"
            " border: 1px solid #737982; border-radius: 4px;"
            " padding: 0; text-align: center; font-size: 12px; font-weight: bold;"
            "}"
            "QPushButton:hover { background: #30343b; color: #ffffff; }"
            "QPushButton:checked {"
            " background: #178a43; color: #ffffff; border-color: #39d978;"
            "}"
        )
        channel_2_layout.addWidget(channel_2_rms_button)

        channel_2_volts_div = QtWidgets.QComboBox()
        channel_2_volts_div.setStyleSheet(
            "QComboBox {"
            " background: #30343b; color: #ffffff;"
            " border: 1px solid #737982; border-radius: 3px; padding: 4px 8px;"
            "}"
            "QComboBox QAbstractItemView {"
            " background: #30343b; color: #ffffff; selection-background-color: #555b66;"
            "}"
        )
        default_ch2_volts_div = args.voltage_range / 4.0
        for volts_div in volts_div_values:
            channel_2_volts_div.addItem(f"{volts_div:g} V", volts_div)
        default_index = channel_2_volts_div.findData(default_ch2_volts_div)
        channel_2_volts_div.setCurrentIndex(default_index)
        # CH2 es un canal de tension escalado, por lo que se inicia en
        # 100 V/div igual que CH1 y CH3.
        channel_2_volts_div.setCurrentIndex(channel_2_volts_div.findData(100.0))
        channel_2_layout.addWidget(channel_2_volts_div)
        channels_grid.addWidget(channel_2_box, 1, 0)

        def create_channel_box(channel_name, channel_color, division_unit="V"):
            channel_box = QtWidgets.QFrame()
            channel_box.setObjectName("channelBox")
            channel_box.setStyleSheet(
                "QFrame#channelBox {"
                " background: #25282e; border: 1px solid #ffffff;"
                " border-radius: 4px;"
                "}"
            )
            channel_layout = QtWidgets.QVBoxLayout(channel_box)
            channel_layout.setContentsMargins(10, 7, 10, 9)
            channel_layout.setSpacing(5)

            channel_header = QtWidgets.QLabel(channel_name)
            channel_header.setStyleSheet(
                f"color: {channel_color}; border: none;"
                " font-size: 16px; font-weight: bold;"
            )
            channel_layout.addWidget(channel_header)
            channel_box.value_header = channel_header

            mode_layout = QtWidgets.QHBoxLayout()
            mode_layout.setContentsMargins(0, 0, 0, 0)
            mode_layout.setSpacing(12)
            mode_group = QtWidgets.QButtonGroup(channel_box)
            mode_buttons = {}
            for mode in ("AC", "DC", "OFF"):
                mode_button = QtWidgets.QRadioButton(mode)
                mode_button.setStyleSheet(
                    "QRadioButton { color: #ffffff; border: none; font-size: 12px; }"
                    "QRadioButton::indicator { width: 16px; height: 16px; }"
                    "QRadioButton::indicator:unchecked {"
                    " border: 2px solid #d8d8d8; border-radius: 8px;"
                    " background: #25282e;"
                    "}"
                    "QRadioButton::indicator:checked {"
                    " border: 2px solid #ffffff; border-radius: 8px;"
                    f" background: {channel_color};"
                    "}"
                )
                mode_group.addButton(mode_button)
                mode_buttons[mode] = mode_button
                mode_layout.addWidget(mode_button)
            mode_buttons["DC"].setChecked(True)
            channel_layout.addLayout(mode_layout)

            rms_button = QtWidgets.QPushButton("RMS")
            rms_button.setCheckable(True)
            rms_button.setFixedHeight(28)
            rms_button.setStyleSheet(
                "QPushButton {"
                " background: #25282e; color: #ffffff;"
                " border: 1px solid #737982; border-radius: 4px;"
                " padding: 0; text-align: center;"
                " font-size: 12px; font-weight: bold;"
                "}"
                "QPushButton:hover { background: #30343b; color: #ffffff; }"
                "QPushButton:checked {"
                " background: #178a43; color: #ffffff; border-color: #39d978;"
                "}"
            )
            channel_layout.addWidget(rms_button)

            volts_div_selector = QtWidgets.QComboBox()
            volts_div_selector.setStyleSheet(
                "QComboBox {"
                " background: #30343b; color: #ffffff;"
                " border: 1px solid #737982; border-radius: 3px; padding: 4px 8px;"
                "}"
                "QComboBox QAbstractItemView {"
                " background: #30343b; color: #ffffff;"
                " selection-background-color: #555b66;"
                "}"
            )
            default_volts_div = args.voltage_range / 4.0
            for volts_div in volts_div_values:
                volts_div_selector.addItem(
                    f"{volts_div:g} {division_unit}", volts_div
                )
            default_index = volts_div_selector.findData(default_volts_div)
            volts_div_selector.setCurrentIndex(default_index)
            channel_layout.addWidget(volts_div_selector)
            return (
                channel_box, mode_buttons, rms_button,
                volts_div_selector, default_volts_div,
            )

        (
            channel_3_box,
            channel_3_mode_buttons,
            channel_3_rms_button,
            channel_3_volts_div,
            default_ch3_volts_div,
        ) = create_channel_box("CH3 (VCA)", "#ff00ff")
        # CH3 representa una tension escalada x48,95; 100 V/div permite verla
        # completa al iniciar sin perder las escalas menores del selector.
        channel_3_volts_div.setCurrentIndex(channel_3_volts_div.findData(100.0))
        (
            channel_4_box,
            channel_4_mode_buttons,
            channel_4_rms_button,
            channel_4_volts_div,
            default_ch4_volts_div,
        ) = create_channel_box("CH4 (I1)", "#00ff00", "A")
        (
            channel_5_box,
            channel_5_mode_buttons,
            channel_5_rms_button,
            channel_5_volts_div,
            default_ch5_volts_div,
        ) = create_channel_box("CH5 (I2)", "#ff8000", "A")
        (
            channel_6_box,
            channel_6_mode_buttons,
            channel_6_rms_button,
            channel_6_volts_div,
            default_ch6_volts_div,
        ) = create_channel_box("CH6 (I3)", "#4080ff", "A")
        (
            channel_7_box,
            channel_7_mode_buttons,
            channel_7_rms_button,
            channel_7_volts_div,
            default_ch7_volts_div,
        ) = create_channel_box("CH7", "#ff4040")
        (
            channel_8_box,
            channel_8_mode_buttons,
            channel_8_rms_button,
            channel_8_volts_div,
            default_ch8_volts_div,
        ) = create_channel_box("CH8", "#ffffff")
        channel_7_mode_buttons["OFF"].setChecked(True)
        channel_8_mode_buttons["OFF"].setChecked(True)

        channels_grid.addWidget(channel_5_box, 0, 1)
        channels_grid.addWidget(channel_6_box, 1, 1)
        channels_grid.addWidget(channel_3_box, 2, 0)
        channels_grid.addWidget(channel_7_box, 2, 1)
        channels_grid.addWidget(channel_4_box, 3, 0)
        channels_grid.addWidget(channel_8_box, 3, 1)
        tools_layout.addWidget(channels_grid_widget)

        time_box = QtWidgets.QFrame()
        time_box.setObjectName("timeBox")
        time_box.setFixedHeight(channel_1_box.sizeHint().height())
        time_box.setSizePolicy(
            QtWidgets.QSizePolicy.Policy.Expanding,
            QtWidgets.QSizePolicy.Policy.Fixed,
        )
        time_box.setStyleSheet(
            "QFrame#timeBox {"
            " background: #25282e; border: 1px solid #ffffff;"
            " border-radius: 4px;"
            "}"
        )
        time_layout = QtWidgets.QVBoxLayout(time_box)
        time_layout.setContentsMargins(10, 7, 10, 9)
        time_layout.setSpacing(5)

        time_header = QtWidgets.QLabel("TIME")
        time_header.setStyleSheet(
            "color: #ffffff; border: none; font-size: 16px; font-weight: bold;"
        )
        time_layout.addWidget(time_header)

        time_per_div = QtWidgets.QComboBox()
        time_per_div.setStyleSheet(
            "QComboBox {"
            " background: #30343b; color: #ffffff;"
            " border: 1px solid #737982; border-radius: 3px; padding: 4px 8px;"
            "}"
            "QComboBox QAbstractItemView {"
            " background: #30343b; color: #ffffff;"
            " selection-background-color: #555b66;"
            "}"
        )
        default_time_per_div_ms = 20.0
        time_per_div_values = sorted(
            {0.1, 0.2, 0.5, 1.0, 2.0, 5.0, 10.0, 20.0, 50.0,
             100.0, 200.0, 500.0, 1000.0, default_time_per_div_ms}
        )
        for milliseconds in time_per_div_values:
            time_per_div.addItem(f"{milliseconds:g} ms/div", milliseconds)
        default_time_index = time_per_div.findData(default_time_per_div_ms)
        time_per_div.setCurrentIndex(default_time_index)
        time_layout.addWidget(time_per_div)

        time_window_label = QtWidgets.QLabel()
        time_window_label.setAlignment(
            QtCore.Qt.AlignmentFlag.AlignRight
            | QtCore.Qt.AlignmentFlag.AlignVCenter
        )
        time_window_label.setStyleSheet(
            "color: #ffffff; border: none; font-size: 12px;"
        )
        time_layout.addWidget(time_window_label)
        channels_grid.addWidget(time_box, 4, 0)

        motor_box = QtWidgets.QFrame()
        motor_box.setObjectName("motorBox")
        motor_box.setFixedHeight(channel_1_box.sizeHint().height())
        motor_box.setSizePolicy(
            QtWidgets.QSizePolicy.Policy.Expanding,
            QtWidgets.QSizePolicy.Policy.Fixed,
        )
        motor_box.setStyleSheet(
            "QFrame#motorBox {"
            " background: #25282e; border: 1px solid #ffffff;"
            " border-radius: 4px;"
            "}"
        )
        motor_layout = QtWidgets.QVBoxLayout(motor_box)
        motor_layout.setContentsMargins(10, 7, 10, 9)
        motor_layout.setSpacing(5)

        motor_header = QtWidgets.QLabel("MOTOR")
        motor_header.setStyleSheet(
            "color: #ffffff; border: none; font-size: 16px; font-weight: bold;"
        )
        motor_layout.addWidget(motor_header)

        motor_speed_label = QtWidgets.QLabel("Velocidad: -- RPM")
        motor_frequency_label = QtWidgets.QLabel("Frecuencia: -- Hz")
        for motor_value_label in (motor_speed_label, motor_frequency_label):
            motor_value_label.setAlignment(
                QtCore.Qt.AlignmentFlag.AlignLeft
                | QtCore.Qt.AlignmentFlag.AlignVCenter
            )
            motor_value_label.setStyleSheet(
                "color: #ffffff; border: none; font-size: 17px;"
                " font-weight: bold;"
            )
            motor_layout.addWidget(motor_value_label)

        channels_grid.addWidget(motor_box, 4, 1)

        mechanical_box = QtWidgets.QFrame()
        mechanical_box.setObjectName("mechanicalBox")
        mechanical_box.setFixedHeight(channel_1_box.sizeHint().height())
        mechanical_box.setSizePolicy(
            QtWidgets.QSizePolicy.Policy.Expanding,
            QtWidgets.QSizePolicy.Policy.Fixed,
        )
        mechanical_box.setStyleSheet(
            "QFrame#mechanicalBox {"
            " background: #25282e; border: 1px solid #ffffff;"
            " border-radius: 4px;"
            "}"
        )
        mechanical_layout = QtWidgets.QVBoxLayout(mechanical_box)
        mechanical_layout.setContentsMargins(10, 7, 10, 9)
        mechanical_layout.setSpacing(5)

        mechanical_header_row = QtWidgets.QHBoxLayout()
        mechanical_header_row.setContentsMargins(0, 0, 0, 0)
        mechanical_header_row.setSpacing(8)

        mechanical_header = QtWidgets.QLabel("MECANICA")
        mechanical_header.setStyleSheet(
            "color: #ffffff; border: none; font-size: 16px; font-weight: bold;"
        )
        mechanical_header_row.addWidget(mechanical_header)
        mechanical_header_row.addStretch(1)

        tare_button = QtWidgets.QPushButton("TARA")
        tare_button.setFixedSize(92, 30)
        tare_button.setToolTip("Usar el promedio de los ultimos 2 s como cero")
        tare_button.setStyleSheet(
            "QPushButton {"
            " background: #178a43; color: #ffffff;"
            " border: 2px solid #39d978; border-radius: 4px;"
            " padding: 0; text-align: center;"
            " font-size: 14px; font-weight: bold;"
            "}"
            "QPushButton:hover { background: #20a653; color: #ffffff; }"
            "QPushButton:pressed { background: #106b33; color: #ffffff; }"
        )
        mechanical_header_row.addWidget(tare_button)
        mechanical_layout.addLayout(mechanical_header_row)

        torque_label = QtWidgets.QLabel("Torque: -- N·m")
        mechanical_power_label = QtWidgets.QLabel("Potencia mec.: -- W")
        for mechanical_value_label in (torque_label, mechanical_power_label):
            mechanical_value_label.setAlignment(
                QtCore.Qt.AlignmentFlag.AlignLeft
                | QtCore.Qt.AlignmentFlag.AlignVCenter
            )
            mechanical_value_label.setStyleSheet(
                "color: #ffffff; border: none; font-size: 17px;"
                " font-weight: bold;"
            )
            mechanical_layout.addWidget(mechanical_value_label)

        channels_grid.addWidget(mechanical_box, 5, 0, 1, 2)

        load_cell_box = QtWidgets.QFrame()
        load_cell_box.setObjectName("loadCellBox")
        load_cell_box.setSizePolicy(
            QtWidgets.QSizePolicy.Policy.Expanding,
            QtWidgets.QSizePolicy.Policy.Fixed,
        )
        load_cell_box.setStyleSheet(
            "QFrame#loadCellBox {"
            " background: #25282e; border: 1px solid #ff8040;"
            " border-radius: 4px;"
            "}"
        )
        load_cell_layout = QtWidgets.QGridLayout(load_cell_box)
        load_cell_layout.setContentsMargins(10, 7, 10, 9)
        load_cell_layout.setHorizontalSpacing(18)
        load_cell_layout.setVerticalSpacing(4)

        load_cell_header = QtWidgets.QLabel("CELDA DE CARGA (HX711)")
        load_cell_header.setStyleSheet(
            "color: #ff8040; border: none; font-size: 16px; font-weight: bold;"
        )
        load_cell_layout.addWidget(load_cell_header, 0, 0, 1, 2)

        load_raw_label = QtWidgets.QLabel("Crudo actual: -- cuentas")
        load_zero_label = QtWidgets.QLabel("Cero: -- cuentas")
        load_average_label = QtWidgets.QLabel("Diferencia prom.: -- cuentas")
        load_noise_label = QtWidgets.QLabel("Ruido pico a pico: -- cuentas")
        load_mass_label = QtWidgets.QLabel("Carga calibrada: -- g")
        for load_value_label in (
            load_raw_label,
            load_zero_label,
            load_average_label,
            load_noise_label,
            load_mass_label,
        ):
            load_value_label.setStyleSheet(
                "color: #ffffff; border: none; font-size: 15px;"
                " font-weight: bold;"
            )
        load_cell_layout.addWidget(load_raw_label, 1, 0)
        load_cell_layout.addWidget(load_zero_label, 1, 1)
        load_cell_layout.addWidget(load_average_label, 2, 0)
        load_cell_layout.addWidget(load_noise_label, 2, 1)
        load_cell_layout.addWidget(load_mass_label, 3, 0, 1, 2)
        channels_grid.addWidget(load_cell_box, 6, 0, 1, 2)

        def tare_load_cell():
            averaging_samples = round(2.0 * SAMPLE_RATE_HZ)
            with lock:
                recent_samples = list(islice(reversed(history), averaging_samples))
                raw_values = [
                    sample[10]
                    for sample in recent_samples
                    if sample[10] != HX711_NOT_READY
                ]
                if raw_values:
                    reader.hx711_zero = round(sum(raw_values) / len(raw_values))

            if not raw_values:
                tare_button.setText("SIN DATOS")
            else:
                tare_button.setText("TARA OK")
                load_zero_label.setText(
                    f"Cero: {reader.hx711_zero:d} cuentas"
                )
            QtCore.QTimer.singleShot(1200, lambda: tare_button.setText("TARA"))

        tare_button.clicked.connect(tare_load_cell)

        def start_test_recording():
            record_test_button.setEnabled(False)
            stop_test_button.setEnabled(True)
            test_status_label.setText("Ensayo: en ejecucion")

        def stop_test_recording():
            stop_test_button.setEnabled(False)
            record_test_button.setEnabled(True)
            test_status_label.setText("Ensayo: detenido")

        record_test_button.clicked.connect(start_test_recording)
        stop_test_button.clicked.connect(stop_test_recording)

        tools_layout.addStretch(1)
        tools_scroll_area = QtWidgets.QScrollArea(tools_container)
        tools_scroll_area.setWidgetResizable(True)
        tools_scroll_area.setHorizontalScrollBarPolicy(
            QtCore.Qt.ScrollBarPolicy.ScrollBarAlwaysOff
        )
        tools_scroll_area.setVerticalScrollBarPolicy(
            QtCore.Qt.ScrollBarPolicy.ScrollBarAsNeeded
        )
        tools_scroll_area.setFrameShape(QtWidgets.QFrame.Shape.NoFrame)
        tools_scroll_area.setStyleSheet(
            "QScrollArea { background: #25282e; border: none; }"
            "QScrollBar:vertical {"
            " background: #30343b; width: 12px; margin: 0;"
            "}"
            "QScrollBar::handle:vertical {"
            " background: #737982; min-height: 30px; border-radius: 5px;"
            "}"
            "QScrollBar::handle:vertical:hover { background: #969ca5; }"
            "QScrollBar::add-line:vertical, QScrollBar::sub-line:vertical {"
            " height: 0;"
            "}"
            "QScrollBar::add-page:vertical, QScrollBar::sub-page:vertical {"
            " background: transparent;"
            "}"
        )
        tools_scroll_area.setWidget(tools_panel)
        tools_container_layout.addWidget(tools_scroll_area)
        main_layout.addWidget(tools_container)

        # El boton queda superpuesto en la esquina superior derecha del panel.
        # Al cerrarlo, el contenedor conserva solo el ancho del boton para que
        # siempre sea posible volver a abrir las herramientas.
        toggle_tools_button = QtWidgets.QPushButton(">>", tools_container)
        toggle_tools_button.setFixedSize(30, 38)
        toggle_tools_button.move(tools_container.width() - toggle_tools_button.width(), 0)
        toggle_tools_button.setToolTip("Cerrar herramientas")
        toggle_tools_button.setStyleSheet(
            "QPushButton {"
            " background: #30343b; color: #f0f0f0;"
            " border: 1px solid #555;"
            " font-weight: bold; font-size: 14px;"
            "}"
            "QPushButton:hover { background: #454b54; }"
        )
        toggle_tools_button.raise_()

        def toggle_tools_panel():
            is_open = tools_scroll_area.isVisible()
            tools_scroll_area.setVisible(not is_open)
            tools_container.setFixedWidth(30 if is_open else 580)
            toggle_tools_button.move(
                tools_container.width() - toggle_tools_button.width(), 0
            )
            toggle_tools_button.setText("<<" if is_open else ">>")
            toggle_tools_button.setToolTip(
                "Abrir herramientas" if is_open else "Cerrar herramientas"
            )

        toggle_tools_button.clicked.connect(toggle_tools_panel)

        status = graphics.addLabel("Esperando datos...", row=0, col=0)
        plot = graphics.addPlot(row=1, col=0, title="AD7606 - 8 canales")
        # El eje vertical representa divisiones de osciloscopio. La tension
        # fisica se convierte mas abajo dividiendo por la escala V/div elegida.
        plot.setYRange(-4.0, 4.0, padding=0)
        plot.setXRange(-args.seconds, 0, padding=0)
        plot.setLabel("bottom", "Tiempo", units="s")
        plot.setLabel("left", "Amplitud", units="div")
        plot.showGrid(x=True, y=True, alpha=0.3)
        plot.addLegend()
        colors = [
            "#ffff00", "#00ffff", "#ff00ff", "#00ff00",
            "#ff8000", "#4080ff", "#ff4040", "#ffffff",
        ]
        curves = []
        for channel, color in enumerate(colors, start=1):
            curves.append(
                plot.plot(pen=pg.mkPen(color, width=1.5), name=f"CH{channel}")
            )
        ch1_rms_curve = plot.plot(
            pen=pg.mkPen("#ffff80", width=2, style=QtCore.Qt.PenStyle.DashLine),
            name="CH1 RMS",
        )
        ch1_rms_curve.setVisible(False)
        ch2_rms_curve = plot.plot(
            pen=pg.mkPen("#80ffff", width=2, style=QtCore.Qt.PenStyle.DashLine),
            name="CH2 RMS",
        )
        ch2_rms_curve.setVisible(False)
        ch3_rms_curve = plot.plot(
            pen=pg.mkPen("#ff80ff", width=2, style=QtCore.Qt.PenStyle.DashLine),
            name="CH3 RMS",
        )
        ch3_rms_curve.setVisible(False)
        ch4_rms_curve = plot.plot(
            pen=pg.mkPen("#80ff80", width=2, style=QtCore.Qt.PenStyle.DashLine),
            name="CH4 RMS",
        )
        ch4_rms_curve.setVisible(False)
        ch5_rms_curve = plot.plot(
            pen=pg.mkPen("#ffc080", width=2, style=QtCore.Qt.PenStyle.DashLine),
            name="CH5 RMS",
        )
        ch5_rms_curve.setVisible(False)
        ch6_rms_curve = plot.plot(
            pen=pg.mkPen("#80aaff", width=2, style=QtCore.Qt.PenStyle.DashLine),
            name="CH6 RMS",
        )
        ch6_rms_curve.setVisible(False)
        ch7_rms_curve = plot.plot(
            pen=pg.mkPen("#ff9090", width=2, style=QtCore.Qt.PenStyle.DashLine),
            name="CH7 RMS",
        )
        ch7_rms_curve.setVisible(False)
        ch8_rms_curve = plot.plot(
            pen=pg.mkPen("#d0d0d0", width=2, style=QtCore.Qt.PenStyle.DashLine),
            name="CH8 RMS",
        )
        ch8_rms_curve.setVisible(False)

        encoder_plot = graphics.addPlot(
            row=2, col=0, title="Velocidad y torque del motor"
        )
        encoder_plot.setXRange(-args.seconds, 0, padding=0)
        encoder_plot.setYRange(0, 4000, padding=0)
        encoder_plot.setMouseEnabled(x=False, y=False)
        encoder_plot.setMenuEnabled(False)
        encoder_plot.hideButtons()
        encoder_plot.setLabel("bottom", "Tiempo", units="s")
        encoder_plot.setLabel("left", "Velocidad", units="RPM")
        encoder_plot.showGrid(x=True, y=True, alpha=0.3)
        encoder_plot.addLegend()
        encoder_curve = encoder_plot.plot(
            pen=pg.mkPen("#00ff80", width=2), name="Velocidad"
        )

        def update_time_per_div():
            milliseconds_per_division = time_per_div.currentData()
            visible_seconds = milliseconds_per_division * 20.0 / 1000.0
            plot.setXRange(-visible_seconds, 0, padding=0)
            encoder_plot.setXRange(-visible_seconds, 0, padding=0)
            visible_milliseconds = milliseconds_per_division * 20.0
            if visible_milliseconds >= 1000.0:
                time_window_label.setText(
                    f"Ventana: {visible_milliseconds / 1000.0:g} s"
                )
            else:
                time_window_label.setText(f"Ventana: {visible_milliseconds:g} ms")

        time_per_div.currentIndexChanged.connect(update_time_per_div)
        update_time_per_div()

        # Segundo eje Y para superponer la carga sin mezclar su escala con RPM.
        encoder_plot.showAxis("right")
        load_axis = encoder_plot.getAxis("right")
        load_axis.setLabel("Carga", units="kg")
        load_axis.setPen(pg.mkPen("#ff8040"))
        load_axis.setTextPen(pg.mkPen("#ff8040"))
        load_view = pg.ViewBox()
        encoder_plot.scene().addItem(load_view)
        load_axis.linkToView(load_view)
        load_view.setXLink(encoder_plot)
        load_view.setYRange(0.0, 1.0, padding=0)
        load_view.setMouseEnabled(x=False, y=False)
        load_view.setMenuEnabled(False)
        load_curve = pg.PlotCurveItem(pen=pg.mkPen("#ff8040", width=2))
        load_view.addItem(load_curve)
        encoder_plot.legend.addItem(load_curve, "Carga")

        def align_load_view():
            load_view.setGeometry(encoder_plot.vb.sceneBoundingRect())
            load_view.linkedViewChanged(encoder_plot.vb, load_view.XAxis)

        encoder_plot.vb.sigResized.connect(align_load_view)
        align_load_view()

        # Las formas de onda instantaneas reciben la mayor parte de la altura.
        graphics.ci.layout.setRowStretchFactor(1, 3)
        graphics.ci.layout.setRowStretchFactor(2, 1)

        def apply_channel_controls(
            channel_index, values, mode_buttons, volts_div_selector,
            default_volts_div, rms_button, rms_curve, x_values, stride,
        ):
            mode = next(
                name for name, button in mode_buttons.items() if button.isChecked()
            )
            finite_values = [value for value in values if math.isfinite(value)]
            if mode == "AC" and finite_values:
                average = sum(finite_values) / len(finite_values)
                values = [
                    value - average if math.isfinite(value) else value
                    for value in values
                ]

            selected_volts_div = volts_div_selector.currentData()
            values = [value / selected_volts_div for value in values]
            curves[channel_index].setVisible(mode != "OFF")

            show_rms = rms_button.isChecked()
            rms_curve.setVisible(show_rms)
            if show_rms:
                displayed_values = [
                    value for value in values if math.isfinite(value)
                ]
                rms_value = (
                    math.sqrt(
                        sum(value * value for value in displayed_values)
                        / len(displayed_values)
                    )
                    if displayed_values else math.nan
                )
                rms_values = [
                    rms_value if math.isfinite(value) else math.nan
                    for value in values
                ]
                rms_curve.setData(x_values, rms_values, connect="finite")
            return values

        displayed_samples = []
        last_mechanical_update = -math.inf

        def update():
            nonlocal displayed_samples, last_mechanical_update
            visible_seconds = time_per_div.currentData() * 20.0 / 1000.0
            visible_sample_count = max(2, round(SAMPLE_RATE_HZ * visible_seconds))
            speed_window_samples = max(
                1, round(SAMPLE_RATE_HZ * args.speed_window_ms / 1000.0)
            )
            requested_sample_count = visible_sample_count + speed_window_samples
            with lock:
                live_samples = list(
                    islice(reversed(history), requested_sample_count)
                )
                live_samples.reverse()
                valid = reader.valid_frames
                busy_timeouts = reader.busy_timeouts
                buffer_overflows = reader.buffer_overflows
                sequence_gaps = reader.sequence_gaps
                bad_crc = reader.bad_crc
            if pause_button.isChecked():
                samples = displayed_samples
            else:
                samples = live_samples
                displayed_samples = samples
            if not samples:
                return

            now = time.monotonic()
            mechanical_update_due = (
                now - last_mechanical_update >= 0.5
            )
            if mechanical_update_due:
                last_mechanical_update = now

            if len(samples) > visible_sample_count:
                samples = samples[-visible_sample_count:]

            stride = max(1, (len(samples) + args.max_points - 1) // args.max_points)
            visible_indices = range(0, len(samples), stride)
            visible = [samples[index] for index in visible_indices]
            last_sequence = visible[-1][0]
            x = []
            y = [[] for _ in range(8)]
            encoder_y = []
            load_y = []
            scale = args.voltage_range / 32768.0
            previous_sequence = None
            for sample_index, sample in zip(visible_indices, visible):
                if previous_sequence is not None and sample[0] - previous_sequence != stride:
                    x.append(math.nan)
                    for values in y:
                        values.append(math.nan)
                    encoder_y.append(math.nan)
                    load_y.append(math.nan)
                x.append((sample[0] - last_sequence) / SAMPLE_RATE_HZ)
                for channel in range(8):
                    y[channel].append(
                        sample[channel + 1]
                        * scale
                        * CHANNEL_SCALE_FACTORS[channel]
                    )
                reference_index = sample_index - speed_window_samples
                if reference_index < 0:
                    encoder_y.append(math.nan)
                else:
                    reference = samples[reference_index]
                    elapsed_samples = (sample[0] - reference[0]) & 0xFFFFFFFF
                    encoder_delta = (sample[9] - reference[9]) & 0xFFFFFFFF
                    if encoder_delta & 0x80000000:
                        encoder_delta -= 0x100000000
                    encoder_y.append(
                        encoder_delta * 60.0 * SAMPLE_RATE_HZ
                        / (ENCODER_COUNTS_PER_REV * elapsed_samples)
                        if elapsed_samples else math.nan
                    )
                hx711_value = sample[10]
                if hx711_value == HX711_NOT_READY:
                    load_y.append(math.nan)
                else:
                    if reader.hx711_zero is None:
                        reader.hx711_zero = hx711_value
                    load_y.append(reader.hx711_zero - hx711_value)
                previous_sequence = sample[0]
            y[0] = apply_channel_controls(
                0, y[0], channel_1_mode_buttons, channel_1_volts_div,
                default_ch1_volts_div, channel_1_rms_button, ch1_rms_curve,
                x, stride,
            )
            y[1] = apply_channel_controls(
                1, y[1], channel_2_mode_buttons, channel_2_volts_div,
                default_ch2_volts_div, channel_2_rms_button, ch2_rms_curve,
                x, stride,
            )
            y[2] = apply_channel_controls(
                2, y[2], channel_3_mode_buttons, channel_3_volts_div,
                default_ch3_volts_div, channel_3_rms_button, ch3_rms_curve,
                x, stride,
            )
            y[3] = apply_channel_controls(
                3, y[3], channel_4_mode_buttons, channel_4_volts_div,
                default_ch4_volts_div, channel_4_rms_button, ch4_rms_curve,
                x, stride,
            )
            y[4] = apply_channel_controls(
                4, y[4], channel_5_mode_buttons, channel_5_volts_div,
                default_ch5_volts_div, channel_5_rms_button, ch5_rms_curve,
                x, stride,
            )
            y[5] = apply_channel_controls(
                5, y[5], channel_6_mode_buttons, channel_6_volts_div,
                default_ch6_volts_div, channel_6_rms_button, ch6_rms_curve,
                x, stride,
            )
            y[6] = apply_channel_controls(
                6, y[6], channel_7_mode_buttons, channel_7_volts_div,
                default_ch7_volts_div, channel_7_rms_button, ch7_rms_curve,
                x, stride,
            )
            y[7] = apply_channel_controls(
                7, y[7], channel_8_mode_buttons, channel_8_volts_div,
                default_ch8_volts_div, channel_8_rms_button, ch8_rms_curve,
                x, stride,
            )
            for curve, values in zip(curves, y):
                curve.setData(x, values, connect="finite")
            encoder_curve.setData(x, encoder_y, connect="finite")
            load_curve.setData(
                x,
                [value / HX711_COUNTS_PER_GRAM / 1000.0 for value in load_y],
                connect="finite",
            )
            if mechanical_update_due:
                raw_load_values = [
                    sample[10]
                    for sample in visible
                    if sample[10] != HX711_NOT_READY
                ]
                net_load_values = [
                    value for value in load_y if math.isfinite(value)
                ]
                load_mass_grams = math.nan
                torque_nm = math.nan
                if raw_load_values and reader.hx711_zero is not None:
                    average_load_counts = (
                        sum(net_load_values) / len(net_load_values)
                    )
                    load_mass_grams = (
                        average_load_counts / HX711_COUNTS_PER_GRAM
                    )
                    torque_nm = (
                        load_mass_grams / 1000.0
                        * STANDARD_GRAVITY_M_S2
                        * TORQUE_ARM_LENGTH_M
                    )
                    load_raw_label.setText(
                        f"Crudo actual: {raw_load_values[-1]:d} cuentas"
                    )
                    load_zero_label.setText(
                        f"Cero: {reader.hx711_zero:d} cuentas"
                    )
                    load_average_label.setText(
                        f"Diferencia prom.: {average_load_counts:.1f} cuentas"
                    )
                    load_mass_label.setText(
                        f"Carga calibrada: {load_mass_grams:.2f} g"
                    )
                    load_noise_label.setText(
                        f"Ruido pico a pico: "
                        f"{max(raw_load_values) - min(raw_load_values):d} cuentas"
                    )
                else:
                    load_raw_label.setText("Crudo actual: -- cuentas")
                    load_zero_label.setText("Cero: -- cuentas")
                    load_average_label.setText("Diferencia prom.: -- cuentas")
                    load_noise_label.setText("Ruido pico a pico: -- cuentas")
                    load_mass_label.setText("Carga calibrada: -- g")
                current_speed = next(
                    (value for value in reversed(encoder_y) if math.isfinite(value)),
                    math.nan,
                )
                if math.isfinite(current_speed):
                    motor_speed_label.setText(f"Velocidad: {current_speed:.1f} RPM")
                    motor_frequency_label.setText(
                        f"Frecuencia: "
                        f"{abs(current_speed) * args.motor_poles / 120.0:.2f} Hz"
                    )
                else:
                    motor_speed_label.setText("Velocidad: -- RPM")
                    motor_frequency_label.setText("Frecuencia: -- Hz")
                if math.isfinite(torque_nm):
                    torque_label.setText(f"Torque: {torque_nm:.3f} N·m")
                    if math.isfinite(current_speed):
                        mechanical_power_w = (
                            abs(torque_nm)
                            * 2.0 * math.pi * abs(current_speed) / 60.0
                        )
                        mechanical_power_label.setText(
                            f"Potencia mec.: {mechanical_power_w:.1f} W"
                        )
                    else:
                        mechanical_power_label.setText("Potencia mec.: -- W")
                else:
                    torque_label.setText("Torque: -- N·m")
                    mechanical_power_label.setText("Potencia mec.: -- W")
            status.setText(
                f"Validas: {valid} | Huecos: {sequence_gaps} | "
                f"Timeout BUSY: {busy_timeouts} | Buffer lleno: {buffer_overflows} | "
                f"CRC: {bad_crc}"
            )

        timer = QtCore.QTimer()
        timer.timeout.connect(update)
        timer.start(50)
        window.showMaximized()
        try:
            app.exec()
        finally:
            timer.stop()
            reader.stop_event.set()
            reader.join(timeout=1)


if __name__ == "__main__":
    main()
