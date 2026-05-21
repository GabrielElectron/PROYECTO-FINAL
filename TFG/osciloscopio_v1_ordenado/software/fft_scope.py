import sys
import struct
import time

import serial
import numpy as np
import pyqtgraph as pg
from pyqtgraph.Qt import QtWidgets, QtCore

PORT = "COM8"
BAUD = 2000000

SYNC = b"\xA5\x5A\xC3\x3C"
HDR_LEN = 10

CH_PHY = 8
BYTES_PER_FRAME = 16
MAX_FRAMES = 4096

V_RANGE = 10.0
ADC_SCALE = V_RANGE / 32768.0

FS_HZ = 32000
MAX_POINTS = FS_HZ * 2

class Reader(QtCore.QThread):
    packet = QtCore.Signal(object, int)

    def __init__(self, port, baud):
        super().__init__()

        self.ser = serial.Serial(port, baud, timeout=0.2)
        time.sleep(1.0)
        self.ser.reset_input_buffer()
        self.ser.reset_output_buffer()

        self.buf = bytearray()
        self.running = True

    def stop(self):
        self.running = False

        try:
            self.ser.cancel_read()
        except Exception:
            pass

    def run(self):
        while self.running:
            chunk = self.ser.read(65536)

            if chunk:
                self.buf += chunk

                if len(self.buf) > 262144:
                    self.buf = self.buf[-4096:]

            while True:
                idx = self.buf.find(SYNC)

                if idx < 0:
                    if len(self.buf) > 262144:
                        self.buf = self.buf[-64:]
                    break

                if idx > 0:
                    del self.buf[:idx]

                if len(self.buf) < HDR_LEN:
                    break

                try:
                    seq = struct.unpack_from("<I", self.buf, 4)[0]
                    frames = struct.unpack_from("<H", self.buf, 8)[0]
                except struct.error:
                    break

                if frames == 0 or frames > MAX_FRAMES:
                    del self.buf[:1]
                    continue

                pkt_len = HDR_LEN + frames * BYTES_PER_FRAME

                if len(self.buf) < pkt_len:
                    break

                payload = bytes(self.buf[HDR_LEN:pkt_len])
                del self.buf[:pkt_len]

                data = np.frombuffer(payload, dtype=">i2")

                if data.size != frames * CH_PHY:
                    continue

                data = data.reshape(frames, CH_PHY)

                self.packet.emit(data, seq)

        try:
            self.ser.reset_input_buffer()
            self.ser.close()
        except Exception:
            pass


class FFTScope(QtWidgets.QMainWindow):
    def __init__(self):
        super().__init__()

        self.setWindowTitle("Osciloscopio FFT")

        self.buffer = np.zeros((MAX_POINTS, CH_PHY), dtype=np.float32)
        self.wr = 0
        self.filled = False

        self.reader = None
        self.lectura_activa = False

        self.reader = None
        self.lectura_activa = False

        self.setStyleSheet("""
            QMainWindow {
                background-color: white;
            }

            QLabel {
                color: black;
                font-size: 16px;
                font-weight: bold;
            }

            QPushButton {
                background-color: #f2f2f2;
                color: black;
                border: 2px solid #999999;
                border-radius: 8px;
                font-size: 16px;
                font-weight: bold;
                padding: 8px;
            }

            QPushButton:hover {
                background-color: #e0e0e0;
            }
                           
            QPushButton:checked {
                background-color: #0b6b2b;
                color: white;
                border: 2px solid #064d1f;
            }

            QComboBox {
                background-color: white;
                color: black;
                border: 1px solid #999999;
                padding: 4px;
                font-size: 14px;
            }

            QGroupBox {
                color: black;
                font-weight: bold;
                border: 2px solid #999999;
                border-radius: 8px;
                margin-top: 10px;
                padding: 8px;
            }

            QGroupBox::title {
                subcontrol-origin: margin;
                left: 10px;
                padding: 0px 4px 0px 4px;
            }
        """)

        central = QtWidgets.QWidget()
        self.setCentralWidget(central)

        main_layout = QtWidgets.QHBoxLayout(central)
        main_layout.setContentsMargins(15, 15, 15, 15)
        main_layout.setSpacing(15)

        # =========================
        # ZONA IZQUIERDA: GRÁFICA
        # =========================

        left_layout = QtWidgets.QVBoxLayout()
        left_layout.setSpacing(10)

        titulo = QtWidgets.QLabel("FFT - Análisis en frecuencia")
        titulo.setAlignment(QtCore.Qt.AlignCenter)
        titulo.setStyleSheet("""
            QLabel {
                font-size: 28px;
                font-weight: bold;
            }
        """)

        self.plot_fft = pg.PlotWidget()
        self.plot_fft.setBackground("w")
        self.plot_fft.showGrid(x=True, y=True)
        self.plot_fft.setLabel("bottom", "Frecuencia", units="Hz")
        self.plot_fft.setLabel("left", "Magnitud")
        self.plot_fft.setTitle("Espectro FFT")

        self.curva_fft = self.plot_fft.plot([], [], pen=pg.mkPen(width=2))

        left_layout.addWidget(titulo)
        left_layout.addWidget(self.plot_fft)

        # =========================
        # ZONA DERECHA: CONTROLES
        # =========================

        panel = QtWidgets.QFrame()
        panel.setFixedWidth(260)
        panel.setStyleSheet("""
            QFrame {
                background-color: #f7f7f7;
                border: 1px solid #cccccc;
            }
        """)

        panel_layout = QtWidgets.QVBoxLayout(panel)
        panel_layout.setContentsMargins(10, 10, 10, 10)
        panel_layout.setSpacing(10)

        self.btn_run = QtWidgets.QPushButton("RUN")
        self.btn_run.setCheckable(True)
        self.btn_run.setChecked(False)
        self.btn_run.setMinimumHeight(50)
        self.btn_run.clicked.connect(self.toggle_run)
        panel_layout.addWidget(self.btn_run)

        grupo_canales = QtWidgets.QGroupBox("CANAL")
        canales_layout = QtWidgets.QGridLayout(grupo_canales)

        self.btn_canales = []

        self.canal_seleccionado = 0

        for i in range(8):
            btn = QtWidgets.QPushButton(f"CH{i + 1}")
            btn.setCheckable(True)
            btn.setMinimumHeight(40)

            if i == 0:
                btn.setChecked(True)

            btn.clicked.connect(lambda checked, ch=i: self.seleccionar_canal(ch))

            self.btn_canales.append(btn)

            fila = i // 2
            columna = i % 2
            canales_layout.addWidget(btn, fila, columna)

        panel_layout.addWidget(grupo_canales)

        grupo_config = QtWidgets.QGroupBox("CONFIGURACIÓN")
        config_layout = QtWidgets.QVBoxLayout(grupo_config)

        lbl_escala = QtWidgets.QLabel("Rango de frecuencia")
        self.cmb_rango = QtWidgets.QComboBox()
        self.cmb_rango.addItems([
            "0 - 500 Hz",
            "0 - 1 kHz",
            "0 - 2 kHz",
            "0 - 5 kHz",
            "0 - 10 kHz",
            "0 - 20 kHz",
        ])

        lbl_freq_prueba = QtWidgets.QLabel("Frecuencia de prueba")

        self.spin_freq_prueba = QtWidgets.QDoubleSpinBox()
        self.spin_freq_prueba.setRange(1, 20000)
        self.spin_freq_prueba.setValue(280)
        self.spin_freq_prueba.setSingleStep(10)
        self.spin_freq_prueba.setSuffix(" Hz")

        self.btn_calcular = QtWidgets.QPushButton("CALCULAR FFT")
        self.btn_calcular.setMinimumHeight(45)
        self.btn_calcular.clicked.connect(self.calcular_fft_prueba)

        config_layout.addWidget(lbl_escala)
        config_layout.addWidget(self.cmb_rango)

        config_layout.addWidget(lbl_freq_prueba)
        config_layout.addWidget(self.spin_freq_prueba)

        config_layout.addWidget(self.btn_calcular)

        panel_layout.addWidget(grupo_config)

        grupo_mediciones = QtWidgets.QGroupBox("MEDICIONES")
        mediciones_layout = QtWidgets.QVBoxLayout(grupo_mediciones)

        self.lbl_fundamental = QtWidgets.QLabel("Fundamental: --- Hz")
        self.lbl_magnitud = QtWidgets.QLabel("Magnitud: --- V")

        self.lbl_h3 = QtWidgets.QLabel("H3: --- Hz | --- V")
        self.lbl_h5 = QtWidgets.QLabel("H5: --- Hz | --- V")
        self.lbl_h7 = QtWidgets.QLabel("H7: --- Hz | --- V")
        self.lbl_h9 = QtWidgets.QLabel("H9: --- Hz | --- V")

        self.lbl_thd = QtWidgets.QLabel("THD: --- %")

        mediciones_layout.addWidget(self.lbl_fundamental)
        mediciones_layout.addWidget(self.lbl_magnitud)

        mediciones_layout.addWidget(self.lbl_h3)
        mediciones_layout.addWidget(self.lbl_h5)
        mediciones_layout.addWidget(self.lbl_h7)
        mediciones_layout.addWidget(self.lbl_h9)

        mediciones_layout.addWidget(self.lbl_thd)

        panel_layout.addWidget(grupo_mediciones)

        panel_layout.addStretch()

        main_layout.addLayout(left_layout)
        main_layout.addWidget(panel)

        self.timer_fft = QtCore.QTimer()
        self.timer_fft.timeout.connect(self.calcular_fft_real)
        self.timer_fft.setInterval(200)

    def seleccionar_canal(self, canal):
        self.canal_seleccionado = canal
        
        for i, btn in enumerate(self.btn_canales):
            btn.setChecked(i == canal)

        print(f"Canal seleccionado para FFT: CH{canal + 1}")

    def toggle_run(self):
        if self.btn_run.isChecked():
            self.btn_run.setText("STOP")

            if self.reader is None:
                try:
                    self.reader = Reader(PORT, BAUD)
                    self.reader.packet.connect(self.on_packet)
                    self.reader.start()
                except Exception as e:
                    self.btn_run.setChecked(False)
                    self.btn_run.setText("RUN")
                    print("Error abriendo puerto serial:", e)
                    return

            self.lectura_activa = True
            self.timer_fft.start()

        else:
            self.btn_run.setText("RUN")
            self.lectura_activa = False
            self.timer_fft.stop()


    def on_packet(self, data_i16, seq):
        if not self.lectura_activa:
            return

        data_volts = data_i16.astype(np.float32) * ADC_SCALE
        n = data_volts.shape[0]

        if n >= MAX_POINTS:
            self.buffer[:, :] = data_volts[-MAX_POINTS:, :]
            self.wr = 0
            self.filled = True
        else:
            end = self.wr + n

            if end <= MAX_POINTS:
                self.buffer[self.wr:end, :] = data_volts

                if end == MAX_POINTS:
                    self.filled = True
            else:
                first = MAX_POINTS - self.wr
                self.buffer[self.wr:, :] = data_volts[:first, :]
                self.buffer[:end % MAX_POINTS, :] = data_volts[first:]
                self.filled = True

            self.wr = end % MAX_POINTS


    def get_y_all_from_buffer(self):
        if self.filled:
            return np.vstack((self.buffer[self.wr:, :], self.buffer[:self.wr, :]))

        return self.buffer[:self.wr, :]


    def calcular_fft_real(self):
        y_all = self.get_y_all_from_buffer()

        if y_all.shape[0] < 1024:
            return

        canal = self.canal_seleccionado
        y = y_all[:, canal]

        n = min(4096, y.shape[0])
        y = y[-n:]

        # Quitamos offset DC para que no domine la FFT.
        y = y - np.mean(y)

        ventana = np.hanning(n)
        y_ventaneada = y * ventana

        fft = np.fft.rfft(y_ventaneada)
        freqs = np.fft.rfftfreq(n, d=1 / FS_HZ)

        magnitud = np.abs(fft) / (n / 2)

        texto_rango = self.cmb_rango.currentText()

        if texto_rango == "0 - 500 Hz":
            f_max = 500
        elif texto_rango == "0 - 1 kHz":
            f_max = 1000
        elif texto_rango == "0 - 2 kHz":
            f_max = 2000
        elif texto_rango == "0 - 5 kHz":
            f_max = 5000
        elif texto_rango == "0 - 10 kHz":
            f_max = 10000
        else:
            f_max = 20000

        mascara = freqs <= f_max

        self.curva_fft.setData(freqs[mascara], magnitud[mascara])
        self.plot_fft.setXRange(0, f_max)

        magnitud_sin_dc = magnitud.copy()
        magnitud_sin_dc[0] = 0

        indice_fundamental = np.argmax(magnitud_sin_dc)
        frecuencia_fundamental = freqs[indice_fundamental]
        magnitud_fundamental = magnitud[indice_fundamental]

        # Buscamos armónicos impares típicos de onda cuadrada
        f3, m3 = self.buscar_armonico(freqs, magnitud, frecuencia_fundamental * 3)
        f5, m5 = self.buscar_armonico(freqs, magnitud, frecuencia_fundamental * 5)
        f7, m7 = self.buscar_armonico(freqs, magnitud, frecuencia_fundamental * 7)
        f9, m9 = self.buscar_armonico(freqs, magnitud, frecuencia_fundamental * 9)

        self.lbl_fundamental.setText(
            f"Fundamental: {frecuencia_fundamental:.2f} Hz"
        )

        self.lbl_magnitud.setText(
            f"Magnitud: {magnitud_fundamental:.3f} V"
    )

        self.lbl_h3.setText(
            f"H3: {f3:.2f} Hz | {m3:.3f} V" if f3 is not None else "H3: --- Hz | --- V"
        )

        self.lbl_h5.setText(
            f"H5: {f5:.2f} Hz | {m5:.3f} V" if f5 is not None else "H5: --- Hz | --- V"
        )

        self.lbl_h7.setText(
            f"H7: {f7:.2f} Hz | {m7:.3f} V" if f7 is not None else "H7: --- Hz | --- V"
        )

        self.lbl_h9.setText(
            f"H9: {f9:.2f} Hz | {m9:.3f} V" if f9 is not None else "H9: --- Hz | --- V"
        )

        # THD aproximado usando H3, H5, H7 y H9
        if magnitud_fundamental > 0:
            thd = np.sqrt(m3**2 + m5**2 + m7**2 + m9**2) / magnitud_fundamental * 100
        else:
            thd = 0.0

        self.lbl_thd.setText(f"THD: {thd:.2f} %")
        
    def buscar_armonico(self, freqs, magnitud, frecuencia_objetivo, ancho_busqueda=20):
        mascara = (
            (freqs >= frecuencia_objetivo - ancho_busqueda) &
            (freqs <= frecuencia_objetivo + ancho_busqueda)
        )

        if not np.any(mascara):
            return None, 0.0

        freqs_zona = freqs[mascara]
        mag_zona = magnitud[mascara]

        idx = np.argmax(mag_zona)

        return freqs_zona[idx], mag_zona[idx]

    def calcular_fft_prueba(self):
        # Señal de prueba
        fs = 32000          # Frecuencia de muestreo: 32 kS/s
        f_senal = self.spin_freq_prueba.value()
        n = 4096            # Cantidad de muestras

        t = np.arange(n) / fs

        # Señal con fundamental de 50 Hz y un poco de tercer armónico
        y = (
            1.0 * np.sin(2 * np.pi * f_senal * t) +
            0.25 * np.sin(2 * np.pi * 3 * f_senal * t)
        )

        # Ventana Hann para mejorar el espectro
        ventana = np.hanning(n)
        y_ventaneada = y * ventana

        # FFT real
        fft = np.fft.rfft(y_ventaneada)
        freqs = np.fft.rfftfreq(n, d=1 / fs)

        # Magnitud normalizada
        magnitud = np.abs(fft) / (n / 2)

        # Rango elegido en el combo
        texto_rango = self.cmb_rango.currentText()

        if texto_rango == "0 - 500 Hz":
            f_max = 500
        elif texto_rango == "0 - 1 kHz":
            f_max = 1000
        elif texto_rango == "0 - 2 kHz":
            f_max = 2000
        elif texto_rango == "0 - 5 kHz":
            f_max = 5000
        elif texto_rango == "0 - 10 kHz":
            f_max = 10000
        else:
            f_max = 20000

        mascara = freqs <= f_max

        self.curva_fft.setData(freqs[mascara], magnitud[mascara])
        self.plot_fft.setXRange(0, f_max)

        # Buscar fundamental ignorando DC
        magnitud_sin_dc = magnitud.copy()
        magnitud_sin_dc[0] = 0

        indice_fundamental = np.argmax(magnitud_sin_dc)
        frecuencia_fundamental = freqs[indice_fundamental]
        magnitud_fundamental = magnitud[indice_fundamental]

        self.lbl_fundamental.setText(f"Fundamental: {frecuencia_fundamental:.2f} Hz")
        self.lbl_magnitud.setText(f"Magnitud: {magnitud_fundamental:.3f}")
        self.lbl_thd.setText("THD: prueba")

    def closeEvent(self, event):
        self.timer_fft.stop()

        if self.reader is not None:
            self.reader.stop()
            self.reader.wait(1000)

        event.accept()


if __name__ == "__main__":
    import sys

    app = QtWidgets.QApplication(sys.argv)

    win = FFTScope()
    win.showMaximized()

    sys.exit(app.exec())