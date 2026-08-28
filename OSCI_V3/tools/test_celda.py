"""Visualiza en tiempo real la prueba independiente de la celda de carga."""

import argparse
from collections import deque
import threading

import pyqtgraph as pg
from pyqtgraph.Qt import QtCore, QtWidgets
import serial


DEFAULT_COUNTS_PER_GRAM = 104.59993038674033


class SerialReader(threading.Thread):
    def __init__(self, port, samples, lock):
        super().__init__(daemon=True)
        self.port = port
        self.samples = samples
        self.lock = lock
        self.stop_event = threading.Event()
        self.last_raw = None
        self.last_net = None
        self.message = "Esperando datos..."

    def run(self):
        while not self.stop_event.is_set():
            line = self.port.readline().decode("ascii", errors="replace").strip()
            if not line:
                continue
            if line.startswith("#"):
                self.message = line[1:].strip()
                continue
            try:
                timestamp_ms, raw, net = (int(value) for value in line.split(","))
            except ValueError:
                continue
            with self.lock:
                self.samples.append((timestamp_ms / 1000.0, raw, net))
                self.last_raw = raw
                self.last_net = net


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("port", nargs="?", default="COM8", help="Puerto serie")
    parser.add_argument("--seconds", type=float, default=20.0, help="Ventana visible")
    parser.add_argument(
        "--counts-per-gram",
        type=float,
        default=DEFAULT_COUNTS_PER_GRAM,
        help="Factor de calibracion del HX711",
    )
    args = parser.parse_args()
    if args.seconds <= 0:
        parser.error("--seconds debe ser mayor que cero")
    if args.counts_per_gram == 0:
        parser.error("--counts-per-gram no puede ser cero")

    samples = deque(maxlen=max(100, round(args.seconds * 100)))
    lock = threading.Lock()
    port = serial.Serial(args.port, 115200, timeout=0.2)
    port.reset_input_buffer()
    reader = SerialReader(port, samples, lock)
    reader.start()

    app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
    window = QtWidgets.QMainWindow()
    window.setWindowTitle("Prueba de celda de carga")
    central = QtWidgets.QWidget()
    layout = QtWidgets.QVBoxLayout(central)
    window.setCentralWidget(central)

    status = QtWidgets.QLabel("Esperando datos...")
    status.setStyleSheet("font-size: 16px; padding: 8px")
    layout.addWidget(status)

    graph = pg.PlotWidget(title="Celda de carga HX711")
    graph.setLabel("bottom", "Tiempo", units="s")
    graph.setLabel("left", "Carga", units="g")
    graph.showGrid(x=True, y=True, alpha=0.3)
    curve = graph.plot(pen=pg.mkPen("#ff8040", width=2))
    layout.addWidget(graph, 1)

    tare_button = QtWidgets.QPushButton("TARAR")
    tare_button.setFixedHeight(44)
    tare_button.clicked.connect(lambda: port.write(b"t\n"))
    layout.addWidget(tare_button)

    def update():
        with lock:
            current = list(samples)
            raw = reader.last_raw
            net = reader.last_net
            message = reader.message
        if current:
            latest_time = current[-1][0]
            visible = [sample for sample in current if sample[0] >= latest_time - args.seconds]
            x = [sample[0] - latest_time for sample in visible]
            y = [sample[2] / args.counts_per_gram for sample in visible]
            curve.setData(x, y)
            graph.setXRange(-args.seconds, 0, padding=0)
        if raw is None:
            status.setText(message)
        else:
            grams = net / args.counts_per_gram
            status.setText(f"Carga: {grams:.2f} g | Neto: {net} | Crudo: {raw} | {message}")

    timer = QtCore.QTimer()
    timer.timeout.connect(update)
    timer.start(50)
    window.resize(1000, 650)
    window.show()
    try:
        app.exec()
    finally:
        timer.stop()
        reader.stop_event.set()
        reader.join(timeout=1)
        port.close()


if __name__ == "__main__":
    main()
