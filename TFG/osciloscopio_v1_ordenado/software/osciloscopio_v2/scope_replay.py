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

        # Nombres físicos de los canales del motor trifásico
        self.channel_names = [
            "Va",
            "Vb",
            "Vc",
            "Ia",
            "Ib",
            "Ic",
            "Torque",
            "Velocidad",
        ]

        self.channel_colors = [
            (255, 220, 0),    # Va
            (0, 255, 0),      # Vb
            (0, 200, 255),    # Vc
            (255, 80, 80),    # Ia
            (255, 0, 255),    # Ib
            (255, 140, 0),    # Ic
            (180, 120, 255),  # Torque
            (180, 180, 180),  # Velocidad
        ]

        # Estado de visualización de cada canal
        self.channel_enabled = [True] * CH_PHY

        # Más adelante vamos a usar esto para escalar cada canal
        self.channel_scale = [1.0] * CH_PHY
        self.channel_offset = [0.0] * CH_PHY

        self.curves = []
        self.data_plot = None
        self.t_plot = None
        self.t_s = None

        self.setWindowTitle("Replay de ensayo - Osciloscopio V2")

        central = QtWidgets.QWidget()
        self.setCentralWidget(central)

        layout_principal = QtWidgets.QVBoxLayout(central)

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

        layout_principal.addWidget(self.titulo)
        layout_principal.addWidget(self.subtitulo)

        # Contenedor horizontal: gráfica + panel lateral
        layout_centro = QtWidgets.QHBoxLayout()
        layout_principal.addLayout(layout_centro)

        self.plot = pg.PlotWidget()
        self.plot.setBackground("k")
        self.plot.setLabel("left", "Amplitud", color="#bbbbbb")
        self.plot.setLabel("bottom", "Tiempo", units="s", color="#bbbbbb")
        self.plot.showGrid(x=True, y=True, alpha=0.25)

        self.plot.getAxis("left").setPen(pg.mkPen("#888888"))
        self.plot.getAxis("bottom").setPen(pg.mkPen("#888888"))
        self.plot.getAxis("left").setTextPen(pg.mkPen("#bbbbbb"))
        self.plot.getAxis("bottom").setTextPen(pg.mkPen("#bbbbbb"))

        # Leyenda dentro de la gráfica
        self.plot.addLegend(offset=(10, 10))

        layout_centro.addWidget(self.plot, stretch=1)

        # Panel lateral de controles
        self.panel = QtWidgets.QFrame()
        self.panel.setFixedWidth(220)
        self.panel.setStyleSheet("""
            QFrame {
                background-color: #1a1a1a;
                border-left: 1px solid #333333;
            }
            QLabel {
                color: #dddddd;
                font-size: 13px;
            }
            QCheckBox {
                color: #dddddd;
                font-size: 13px;
                padding: 4px;
            }
            QPushButton {
                background-color: #333333;
                color: #eeeeee;
                border: 1px solid #555555;
                border-radius: 4px;
                padding: 6px;
            }
            QPushButton:hover {
                background-color: #444444;
            }
        """)

        panel_layout = QtWidgets.QVBoxLayout(self.panel)

        lbl_canales = QtWidgets.QLabel("Canales")
        lbl_canales.setAlignment(QtCore.Qt.AlignCenter)
        lbl_canales.setStyleSheet("""
            QLabel {
                font-size: 18px;
                font-weight: bold;
                color: #ffffff;
                padding-bottom: 8px;
            }
        """)
        panel_layout.addWidget(lbl_canales)

        self.checkboxes = []

        for ch in range(CH_PHY):
            cb = QtWidgets.QCheckBox(f"CH{ch + 1}  {self.channel_names[ch]}")
            cb.setChecked(True)

            color = self.channel_colors[ch]
            cb.setStyleSheet(f"""
                QCheckBox {{
                    color: rgb({color[0]}, {color[1]}, {color[2]});
                    font-size: 14px;
                    padding: 4px;
                }}
            """)

            cb.stateChanged.connect(lambda state, ch=ch: self.on_channel_toggled(ch, state))

            self.checkboxes.append(cb)
            panel_layout.addWidget(cb)

        panel_layout.addSpacing(12)

        btn_todos = QtWidgets.QPushButton("Mostrar todos")
        btn_todos.clicked.connect(self.mostrar_todos)
        panel_layout.addWidget(btn_todos)

        btn_ninguno = QtWidgets.QPushButton("Ocultar todos")
        btn_ninguno.clicked.connect(self.ocultar_todos)
        panel_layout.addWidget(btn_ninguno)

        panel_layout.addSpacing(12)

        btn_tensiones = QtWidgets.QPushButton("Solo tensiones")
        btn_tensiones.clicked.connect(self.mostrar_tensiones)
        panel_layout.addWidget(btn_tensiones)

        btn_corrientes = QtWidgets.QPushButton("Solo corrientes")
        btn_corrientes.clicked.connect(self.mostrar_corrientes)
        panel_layout.addWidget(btn_corrientes)

        btn_mecanicas = QtWidgets.QPushButton("Torque / Velocidad")
        btn_mecanicas.clicked.connect(self.mostrar_mecanicas)
        panel_layout.addWidget(btn_mecanicas)

        panel_layout.addStretch()

        layout_centro.addWidget(self.panel)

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
        self.t_s = self.fuente.obtener_tiempos()

        if data is None or len(data) == 0:
            self.titulo.setText("No se pudieron cargar datos")
            return

        step = max(1, data.shape[0] // MAX_DISPLAY_POINTS)

        self.t_plot = self.t_s[::step]
        self.data_plot = data[::step, :]

        self.plot.clear()
        self.plot.addLegend(offset=(10, 10))
        self.curves = []

        for ch in range(CH_PHY):
            y = self.data_plot[:, ch]

            y_display = y * self.channel_scale[ch] + self.channel_offset[ch]

            curve = self.plot.plot(
                self.t_plot,
                y_display,
                pen=pg.mkPen(self.channel_colors[ch], width=1),
                name=f"CH{ch + 1} {self.channel_names[ch]}"
            )

            self.curves.append(curve)

        duracion = self.t_s[-1] - self.t_s[0] if len(self.t_s) > 1 else 0
        self.titulo.setText(f"Replay de ensayo grabado | {duracion:.2f} s")

    def actualizar_grafica(self):
        if self.data_plot is None or self.t_plot is None:
            return

        for ch in range(CH_PHY):
            if self.channel_enabled[ch]:
                y = self.data_plot[:, ch]
                y_display = y * self.channel_scale[ch] + self.channel_offset[ch]
                self.curves[ch].setData(self.t_plot, y_display)
            else:
                self.curves[ch].setData([], [])

    def on_channel_toggled(self, ch, state):
        self.channel_enabled[ch] = state == QtCore.Qt.Checked
        self.actualizar_grafica()

    def mostrar_todos(self):
        for ch in range(CH_PHY):
            self.channel_enabled[ch] = True
            self.checkboxes[ch].setChecked(True)
        self.actualizar_grafica()

    def ocultar_todos(self):
        for ch in range(CH_PHY):
            self.channel_enabled[ch] = False
            self.checkboxes[ch].setChecked(False)
        self.actualizar_grafica()

    def mostrar_tensiones(self):
        for ch in range(CH_PHY):
            activo = ch in [0, 1, 2]
            self.channel_enabled[ch] = activo
            self.checkboxes[ch].setChecked(activo)
        self.actualizar_grafica()

    def mostrar_corrientes(self):
        for ch in range(CH_PHY):
            activo = ch in [3, 4, 5]
            self.channel_enabled[ch] = activo
            self.checkboxes[ch].setChecked(activo)
        self.actualizar_grafica()

    def mostrar_mecanicas(self):
        for ch in range(CH_PHY):
            activo = ch in [6, 7]
            self.channel_enabled[ch] = activo
            self.checkboxes[ch].setChecked(activo)
        self.actualizar_grafica()