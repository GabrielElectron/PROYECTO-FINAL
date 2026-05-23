# scope_replay.py

import numpy as np
import pyqtgraph as pg
from pyqtgraph.Qt import QtWidgets, QtCore

from fuente_replay import FuenteReplayCSV


FS_HZ = 32000
CH_PHY = 8
MAX_DISPLAY_POINTS = 5000


class ScopeReplayV2(QtWidgets.QMainWindow):
    def __init__(self, ruta_archivo):
        super().__init__()

        self.ruta_archivo = ruta_archivo
        self.fuente = FuenteReplayCSV(ruta_archivo, fs_hz=FS_HZ, ch_phy=CH_PHY)

        self.channel_colors = [
            (255, 220, 0),
            (0, 255, 0),
            (0, 200, 255),
            (255, 80, 80),
            (255, 0, 255),
            (255, 140, 0),
            (180, 120, 255),
            (180, 180, 180),
        ]

        self.setWindowTitle("Replay de ensayo - Osciloscopio V2")

        central = QtWidgets.QWidget()
        self.setCentralWidget(central)

        layout = QtWidgets.QVBoxLayout(central)

        self.titulo = QtWidgets.QLabel("Replay de ensayo grabado")
        self.titulo.setAlignment(QtCore.Qt.AlignCenter)
        self.titulo.setStyleSheet("""
            QLabel {
                font-size: 26px;
                font-weight: bold;
                color: #eeeeee;
            }
        """)

        self.subtitulo = QtWidgets.QLabel(ruta_archivo)
        self.subtitulo.setAlignment(QtCore.Qt.AlignCenter)
        self.subtitulo.setStyleSheet("""
            QLabel {
                font-size: 14px;
                color: #aaaaaa;
            }
        """)

        self.plot = pg.PlotWidget()
        self.plot.setBackground("k")
        self.plot.setLabel("left", "Amplitud", units="V", color="#bbbbbb")
        self.plot.setLabel("bottom", "Tiempo", units="s", color="#bbbbbb")
        self.plot.showGrid(x=True, y=True, alpha=0.25)

        self.plot.getAxis("left").setPen(pg.mkPen("#888888"))
        self.plot.getAxis("bottom").setPen(pg.mkPen("#888888"))
        self.plot.getAxis("left").setTextPen(pg.mkPen("#bbbbbb"))
        self.plot.getAxis("bottom").setTextPen(pg.mkPen("#bbbbbb"))

        layout.addWidget(self.titulo)
        layout.addWidget(self.subtitulo)
        layout.addWidget(self.plot)

        self.setStyleSheet("""
            QMainWindow {
                background-color: #111111;
            }
            QWidget {
                background-color: #111111;
                color: #dddddd;
            }
        """)

        self.cargar_y_graficar()

    def cargar_y_graficar(self):
        data = self.fuente.obtener_datos()
        t_s = self.fuente.obtener_tiempos()

        if data is None or len(data) == 0:
            self.titulo.setText("No se pudieron cargar datos")
            return

        step = max(1, data.shape[0] // MAX_DISPLAY_POINTS)

        t_plot = t_s[::step]
        data_plot = data[::step, :]

        for ch in range(CH_PHY):
            self.plot.plot(
                t_plot,
                data_plot[:, ch],
                pen=pg.mkPen(self.channel_colors[ch], width=1),
                name=f"CH{ch + 1}"
            )

        duracion = t_s[-1] - t_s[0] if len(t_s) > 1 else 0
        self.titulo.setText(f"Replay de ensayo grabado | {duracion:.2f} s")