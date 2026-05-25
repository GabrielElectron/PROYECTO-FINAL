# scope_replay.py

import numpy as np
import pyqtgraph as pg
from pyqtgraph.Qt import QtWidgets, QtCore

from fuente_replay import FuenteReplayCSV
from mediciones_v2 import calcular_mediciones_basicas, formatear_mediciones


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
        self.t_inicio_visible = 0.0
        self.ventana_tiempo_s = None
        self.cursor_a = None
        self.cursor_b = None
        self.lbl_cursores = None
        self.cursores_visibles = False
        self.lbl_mediciones = None


        self.setWindowTitle("Replay de ensayo - Osciloscopio V2")

        central = QtWidgets.QWidget()
        self.setCentralWidget(central)

        layout_principal = QtWidgets.QVBoxLayout(central)

        self.titulo = QtWidgets.QLabel("Replay de ensayo grabado")
        self.titulo.setAlignment(QtCore.Qt.AlignCenter)
        self.titulo.setFixedHeight(40)
        self.titulo.setStyleSheet("""
            QLabel {
                font-size: 26px;
                font-weight: bold;
                color: #eeeeee;
            }
        """)

        self.subtitulo = QtWidgets.QLabel(ruta_archivo)
        self.subtitulo.setAlignment(QtCore.Qt.AlignCenter)
        self.subtitulo.setFixedHeight(25)
        self.subtitulo.setStyleSheet("""
            QLabel {
                font-size: 14px;
                color: #aaaaaa;
            }
        """)

        layout_principal.addWidget(self.titulo)
        layout_principal.addWidget(self.subtitulo)

        # Contenedor redimensionable: gráfica + panel lateral
        self.splitter = QtWidgets.QSplitter(QtCore.Qt.Horizontal)
        layout_principal.addWidget(self.splitter, stretch=1)

        self.plot = pg.PlotWidget()
        self.plot.setBackground("k")
        self.plot.setLabel("left", "Amplitud", color="#bbbbbb")
        self.plot.setLabel("bottom", "Tiempo", units="s", color="#bbbbbb")
        self.plot.showGrid(x=True, y=True, alpha=0.25)

        self.plot.getAxis("left").setPen(pg.mkPen("#888888"))
        self.plot.getAxis("bottom").setPen(pg.mkPen("#888888"))
        self.plot.getAxis("left").setTextPen(pg.mkPen("#bbbbbb"))
        self.plot.getAxis("bottom").setTextPen(pg.mkPen("#bbbbbb"))

        # Cursores verticales de tiempo
        self.cursor_a = pg.InfiniteLine(
            pos=0.0,
            angle=90,
            movable=True,
            pen=pg.mkPen((255, 255, 255), width=1)
        )

        self.cursor_b = pg.InfiniteLine(
            pos=0.02,
            angle=90,
            movable=True,
            pen=pg.mkPen((255, 180, 0), width=1)
        )

        self.cursor_a.setVisible(self.cursores_visibles)
        self.cursor_b.setVisible(self.cursores_visibles)

        self.cursor_a.setZValue(1000)
        self.cursor_b.setZValue(1000)

        self.cursor_a.setVisible(self.cursores_visibles)
        self.cursor_b.setVisible(self.cursores_visibles)

        self.cursor_a.sigPositionChanged.connect(self.actualizar_info_cursores)
        self.cursor_b.sigPositionChanged.connect(self.actualizar_info_cursores)

        self.splitter.addWidget(self.plot)

        # Panel lateral de controles
        self.panel = QtWidgets.QFrame()
        self.panel.setMinimumWidth(260)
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
        self.labels_estado = []

        for ch in range(CH_PHY):
            color = self.channel_colors[ch]

            fila = QtWidgets.QFrame()
            fila.setStyleSheet("""
                QFrame {
                    border: 1px solid #333333;
                    border-radius: 6px;
                    background-color: #151515;
                    margin-bottom: 4px;
                }
            """)

            fila_layout = QtWidgets.QVBoxLayout(fila)
            fila_layout.setContentsMargins(6, 4, 6, 4)
            fila_layout.setSpacing(4)

            cb = QtWidgets.QCheckBox(f"CH{ch + 1}  {self.channel_names[ch]}")
            cb.setChecked(True)
            cb.setStyleSheet(f"""
                QCheckBox {{
                    color: rgb({color[0]}, {color[1]}, {color[2]});
                    font-size: 14px;
                    font-weight: bold;
                    padding: 2px;
                }}
            """)
            cb.stateChanged.connect(lambda state, ch=ch: self.on_channel_toggled(ch, state))

            self.checkboxes.append(cb)
            fila_layout.addWidget(cb)

            lbl_estado = QtWidgets.QLabel("Esc: 1.00 | Off: 0.00")
            lbl_estado.setStyleSheet("""
                QLabel {
                    color: #aaaaaa;
                    font-size: 11px;
                    padding-left: 6px;
                }
            """)
            fila_layout.addWidget(lbl_estado)
            self.labels_estado.append(lbl_estado)

            botones_layout = QtWidgets.QHBoxLayout()

            btn_esc_menos = QtWidgets.QPushButton("-Esc")
            btn_esc_menos.clicked.connect(lambda _, ch=ch: self.disminuir_escala(ch))
            botones_layout.addWidget(btn_esc_menos)

            btn_esc_mas = QtWidgets.QPushButton("+Esc")
            btn_esc_mas.clicked.connect(lambda _, ch=ch: self.aumentar_escala(ch))
            botones_layout.addWidget(btn_esc_mas)

            btn_bajar = QtWidgets.QPushButton("↓")
            btn_bajar.clicked.connect(lambda _, ch=ch: self.bajar_offset(ch))
            botones_layout.addWidget(btn_bajar)

            btn_subir = QtWidgets.QPushButton("↑")
            btn_subir.clicked.connect(lambda _, ch=ch: self.subir_offset(ch))
            botones_layout.addWidget(btn_subir)

            fila_layout.addLayout(botones_layout)

            btn_reset = QtWidgets.QPushButton("Reset canal")
            btn_reset.clicked.connect(lambda _, ch=ch: self.reset_canal(ch))
            fila_layout.addWidget(btn_reset)

            panel_layout.addWidget(fila)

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

        panel_layout.addSpacing(12)

        lbl_comparacion = QtWidgets.QLabel("Comparación por fase")
        lbl_comparacion.setAlignment(QtCore.Qt.AlignCenter)
        lbl_comparacion.setStyleSheet("""
            QLabel {
                font-size: 15px;
                font-weight: bold;
                color: #ffffff;
                padding-top: 8px;
            }
        """)
        panel_layout.addWidget(lbl_comparacion)

        btn_va_ia = QtWidgets.QPushButton("Va + Ia")
        btn_va_ia.clicked.connect(self.mostrar_va_ia)
        panel_layout.addWidget(btn_va_ia)

        btn_vb_ib = QtWidgets.QPushButton("Vb + Ib")
        btn_vb_ib.clicked.connect(self.mostrar_vb_ib)
        panel_layout.addWidget(btn_vb_ib)

        btn_vc_ic = QtWidgets.QPushButton("Vc + Ic")
        btn_vc_ic.clicked.connect(self.mostrar_vc_ic)
        panel_layout.addWidget(btn_vc_ic)

        panel_layout.addSpacing(12)

        lbl_tiempo = QtWidgets.QLabel("Navegación de tiempo")
        lbl_tiempo.setAlignment(QtCore.Qt.AlignCenter)
        lbl_tiempo.setStyleSheet("""
            QLabel {
                font-size: 15px;
                font-weight: bold;
                color: #ffffff;
                padding-top: 8px;
            }
        """)
        panel_layout.addWidget(lbl_tiempo)

        btn_ver_todo = QtWidgets.QPushButton("Ver todo el ensayo")
        btn_ver_todo.clicked.connect(self.ver_todo_el_ensayo)
        panel_layout.addWidget(btn_ver_todo)

        fila_zoom = QtWidgets.QHBoxLayout()

        btn_zoom_menos = QtWidgets.QPushButton("- Zoom")
        btn_zoom_menos.clicked.connect(self.zoom_out_tiempo)
        fila_zoom.addWidget(btn_zoom_menos)

        btn_zoom_mas = QtWidgets.QPushButton("+ Zoom")
        btn_zoom_mas.clicked.connect(self.zoom_in_tiempo)
        fila_zoom.addWidget(btn_zoom_mas)

        panel_layout.addLayout(fila_zoom)

        fila_mover = QtWidgets.QHBoxLayout()

        btn_izq = QtWidgets.QPushButton("← Tiempo")
        btn_izq.clicked.connect(self.mover_tiempo_izquierda)
        fila_mover.addWidget(btn_izq)

        btn_der = QtWidgets.QPushButton("Tiempo →")
        btn_der.clicked.connect(self.mover_tiempo_derecha)
        fila_mover.addWidget(btn_der)

        panel_layout.addLayout(fila_mover)

        fila_ventanas_1 = QtWidgets.QHBoxLayout()

        btn_20ms = QtWidgets.QPushButton("20 ms")
        btn_20ms.clicked.connect(lambda: self.set_ventana_tiempo(0.020))
        fila_ventanas_1.addWidget(btn_20ms)

        btn_100ms = QtWidgets.QPushButton("100 ms")
        btn_100ms.clicked.connect(lambda: self.set_ventana_tiempo(0.100))
        fila_ventanas_1.addWidget(btn_100ms)

        btn_500ms = QtWidgets.QPushButton("500 ms")
        btn_500ms.clicked.connect(lambda: self.set_ventana_tiempo(0.500))
        fila_ventanas_1.addWidget(btn_500ms)

        panel_layout.addLayout(fila_ventanas_1)

        fila_ventanas_2 = QtWidgets.QHBoxLayout()

        btn_1s = QtWidgets.QPushButton("1 s")
        btn_1s.clicked.connect(lambda: self.set_ventana_tiempo(1.0))
        fila_ventanas_2.addWidget(btn_1s)

        btn_5s = QtWidgets.QPushButton("5 s")
        btn_5s.clicked.connect(lambda: self.set_ventana_tiempo(5.0))
        fila_ventanas_2.addWidget(btn_5s)

        btn_10s = QtWidgets.QPushButton("10 s")
        btn_10s.clicked.connect(lambda: self.set_ventana_tiempo(10.0))
        fila_ventanas_2.addWidget(btn_10s)

        panel_layout.addLayout(fila_ventanas_2)

        self.lbl_ventana_tiempo = QtWidgets.QLabel("Ventana: todo")
        self.lbl_ventana_tiempo.setAlignment(QtCore.Qt.AlignCenter)
        self.lbl_ventana_tiempo.setStyleSheet("""
            QLabel {
                color: #aaaaaa;
                font-size: 12px;
                padding: 4px;
            }
        """)
        panel_layout.addWidget(self.lbl_ventana_tiempo)

        panel_layout.addSpacing(12)

        lbl_cursores_titulo = QtWidgets.QLabel("Cursores de tiempo")
        lbl_cursores_titulo.setAlignment(QtCore.Qt.AlignCenter)
        lbl_cursores_titulo.setStyleSheet("""
            QLabel {
                font-size: 15px;
                font-weight: bold;
                color: #ffffff;
                padding-top: 8px;
            }
        """)
        panel_layout.addWidget(lbl_cursores_titulo)

        self.chk_mostrar_cursores = QtWidgets.QCheckBox("Mostrar cursores")
        self.chk_mostrar_cursores.setChecked(True)
        self.chk_mostrar_cursores.stateChanged.connect(self.toggle_cursores)
        self.chk_mostrar_cursores.setStyleSheet("""
            QCheckBox {
                color: #dddddd;
                font-size: 13px;
                padding: 4px;
            }
        """)
        panel_layout.addWidget(self.chk_mostrar_cursores)

        self.lbl_cursores = QtWidgets.QLabel("A: 0.000 s | B: 0.020 s\nΔt: 0.020 s | f: 50.00 Hz")
        self.lbl_cursores.setAlignment(QtCore.Qt.AlignCenter)
        self.lbl_cursores.setStyleSheet("""
            QLabel {
                color: #dddddd;
                font-size: 12px;
                padding: 6px;
                border: 1px solid #333333;
                border-radius: 4px;
                background-color: #151515;
            }
        """)
        panel_layout.addWidget(self.lbl_cursores)

        btn_cursores_inicio = QtWidgets.QPushButton("Cursores al inicio")
        btn_cursores_inicio.clicked.connect(self.cursores_al_inicio)
        panel_layout.addWidget(btn_cursores_inicio)

        btn_cursores_vista = QtWidgets.QPushButton("Cursores en vista actual")
        btn_cursores_vista.clicked.connect(self.cursores_en_vista_actual)
        panel_layout.addWidget(btn_cursores_vista)

        panel_layout.addSpacing(12)

        lbl_mediciones_titulo = QtWidgets.QLabel("Mediciones ventana visible")
        lbl_mediciones_titulo.setAlignment(QtCore.Qt.AlignCenter)
        lbl_mediciones_titulo.setStyleSheet("""
            QLabel {
                font-size: 15px;
                font-weight: bold;
                color: #ffffff;
                padding-top: 8px;
            }
        """)
        panel_layout.addWidget(lbl_mediciones_titulo)

        self.lbl_mediciones = QtWidgets.QLabel("Sin mediciones")
        self.lbl_mediciones.setAlignment(QtCore.Qt.AlignLeft)
        self.lbl_mediciones.setWordWrap(True)
        self.lbl_mediciones.setStyleSheet("""
            QLabel {
                color: #dddddd;
                font-size: 11px;
                padding: 6px;
                border: 1px solid #333333;
                border-radius: 4px;
                background-color: #151515;
            }
        """)
        panel_layout.addWidget(self.lbl_mediciones)

        btn_actualizar_mediciones = QtWidgets.QPushButton("Actualizar mediciones")
        btn_actualizar_mediciones.clicked.connect(self.actualizar_mediciones_visibles)
        panel_layout.addWidget(btn_actualizar_mediciones)

        panel_layout.addStretch()

        # Scroll para el panel lateral
        self.scroll_panel = QtWidgets.QScrollArea()
        self.scroll_panel.setWidgetResizable(True)
        self.scroll_panel.setWidget(self.panel)
        self.scroll_panel.setMinimumWidth(280)

        self.scroll_panel.setStyleSheet("""
            QScrollArea {
                background-color: #1a1a1a;
                border-left: 1px solid #333333;
            }
            QScrollBar:vertical {
                background: #222222;
                width: 12px;
                margin: 0px;
            }
            QScrollBar::handle:vertical {
                background: #555555;
                min-height: 20px;
                border-radius: 5px;
            }
            QScrollBar::handle:vertical:hover {
                background: #777777;
            }
        """)

        self.splitter.addWidget(self.scroll_panel)

        # Tamaño inicial: gráfica grande + panel lateral más ancho
        self.splitter.setSizes([1300, 280])

        # Permite contraer el panel si querés más espacio para la gráfica
        self.splitter.setCollapsible(0, False)
        self.splitter.setCollapsible(1, True)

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

        # Volver a agregar los cursores porque self.plot.clear() los borra
        self.plot.addItem(self.cursor_a)
        self.plot.addItem(self.cursor_b)

        self.cursor_a.setZValue(1000)
        self.cursor_b.setZValue(1000)

        duracion = self.t_s[-1] - self.t_s[0] if len(self.t_s) > 1 else 0
        self.titulo.setText(f"Replay de ensayo grabado | {duracion:.2f} s")
        self.actualizar_vista_tiempo()
        self.cursores_al_inicio()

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

        self.actualizar_mediciones_visibles()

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

    def aumentar_escala(self, ch):
        self.channel_scale[ch] *= 1.25
        self.actualizar_label_estado(ch)
        self.actualizar_grafica()

    def disminuir_escala(self, ch):
        self.channel_scale[ch] /= 1.25
        self.actualizar_label_estado(ch)
        self.actualizar_grafica()

    def subir_offset(self, ch):
        self.channel_offset[ch] += 0.1
        self.actualizar_label_estado(ch)
        self.actualizar_grafica()

    def bajar_offset(self, ch):
        self.channel_offset[ch] -= 0.1
        self.actualizar_label_estado(ch)
        self.actualizar_grafica()

    def reset_canal(self, ch):
        self.channel_scale[ch] = 1.0
        self.channel_offset[ch] = 0.0
        self.actualizar_label_estado(ch)
        self.actualizar_grafica()

    def actualizar_label_estado(self, ch):
        self.labels_estado[ch].setText(
            f"Esc: {self.channel_scale[ch]:.2f} | Off: {self.channel_offset[ch]:.2f}"
        )

    def mostrar_va_ia(self):
        for ch in range(CH_PHY):
            activo = ch in [0, 3]  # Va + Ia
            self.channel_enabled[ch] = activo
            self.checkboxes[ch].setChecked(activo)
        self.actualizar_grafica()

    def mostrar_vb_ib(self):
        for ch in range(CH_PHY):
            activo = ch in [1, 4]  # Vb + Ib
            self.channel_enabled[ch] = activo
            self.checkboxes[ch].setChecked(activo)
        self.actualizar_grafica()

    def mostrar_vc_ic(self):
        for ch in range(CH_PHY):
            activo = ch in [2, 5]  # Vc + Ic
            self.channel_enabled[ch] = activo
            self.checkboxes[ch].setChecked(activo)
        self.actualizar_grafica()

    def actualizar_vista_tiempo(self):
        if self.t_s is None or len(self.t_s) < 2:
            return

        t_min = float(self.t_s[0])
        t_max = float(self.t_s[-1])
        duracion = t_max - t_min

        if self.ventana_tiempo_s is None:
            self.plot.setXRange(t_min, t_max, padding=0)
            self.lbl_ventana_tiempo.setText("Ventana: todo")
            self.actualizar_mediciones_visibles()
            return

        if self.ventana_tiempo_s >= duracion:
            self.ventana_tiempo_s = None
            self.plot.setXRange(t_min, t_max, padding=0)
            self.lbl_ventana_tiempo.setText("Ventana: todo")
            return

        # Limitar inicio visible para no salirnos del ensayo
        self.t_inicio_visible = max(t_min, min(self.t_inicio_visible, t_max - self.ventana_tiempo_s))

        t_fin_visible = self.t_inicio_visible + self.ventana_tiempo_s

        self.plot.setXRange(self.t_inicio_visible, t_fin_visible, padding=0)

        self.lbl_ventana_tiempo.setText(
            f"Ventana: {self.ventana_tiempo_s:.2f} s | "
            f"{self.t_inicio_visible:.2f} a {t_fin_visible:.2f} s"
        )
        self.actualizar_mediciones_visibles()

    def ver_todo_el_ensayo(self):
        self.ventana_tiempo_s = None
        self.actualizar_vista_tiempo()

    def zoom_in_tiempo(self):
        if self.t_s is None or len(self.t_s) < 2:
            return

        t_min = float(self.t_s[0])
        t_max = float(self.t_s[-1])
        duracion = t_max - t_min

        if self.ventana_tiempo_s is None:
            self.ventana_tiempo_s = duracion / 2.0
            self.t_inicio_visible = t_min
        else:
            self.ventana_tiempo_s /= 2.0

        # No dejar que la ventana sea demasiado chica
        self.ventana_tiempo_s = max(self.ventana_tiempo_s, 0.02)

        self.actualizar_vista_tiempo()

    def zoom_out_tiempo(self):
        if self.t_s is None or len(self.t_s) < 2:
            return

        t_min = float(self.t_s[0])
        t_max = float(self.t_s[-1])
        duracion = t_max - t_min

        if self.ventana_tiempo_s is None:
            return

        self.ventana_tiempo_s *= 2.0

        if self.ventana_tiempo_s >= duracion:
            self.ventana_tiempo_s = None

        self.actualizar_vista_tiempo()

    def mover_tiempo_izquierda(self):
        if self.ventana_tiempo_s is None:
            return

        paso = self.ventana_tiempo_s * 0.5
        self.t_inicio_visible -= paso
        self.actualizar_vista_tiempo()

    def mover_tiempo_derecha(self):
        if self.ventana_tiempo_s is None:
            return

        paso = self.ventana_tiempo_s * 0.5
        self.t_inicio_visible += paso
        self.actualizar_vista_tiempo()

    def set_ventana_tiempo(self, ventana_s):
        if self.t_s is None or len(self.t_s) < 2:
            return

        t_min = float(self.t_s[0])
        t_max = float(self.t_s[-1])
        duracion = t_max - t_min

        if ventana_s >= duracion:
            self.ventana_tiempo_s = None
            self.t_inicio_visible = t_min
        else:
            self.ventana_tiempo_s = ventana_s
            self.t_inicio_visible = max(
                t_min,
                min(self.t_inicio_visible, t_max - self.ventana_tiempo_s)
            )

        self.actualizar_vista_tiempo()

    def actualizar_info_cursores(self):
        if self.cursor_a is None or self.cursor_b is None:
            return

        t_a = float(self.cursor_a.value())
        t_b = float(self.cursor_b.value())

        dt = abs(t_b - t_a)

        if dt > 0:
            frecuencia = 1.0 / dt
            texto_f = f"{frecuencia:.2f} Hz"
        else:
            texto_f = "---"

        if self.lbl_cursores is not None:
            self.lbl_cursores.setText(
                f"A: {t_a:.6f} s | B: {t_b:.6f} s\n"
                f"Δt: {dt:.6f} s | f: {texto_f}"
            )

    def cursores_al_inicio(self):
        if self.t_s is None or len(self.t_s) < 2:
            return

        t_min = float(self.t_s[0])
        t_max = float(self.t_s[-1])
        duracion = t_max - t_min

        separacion = min(0.02, duracion / 4.0)

        self.cursor_a.setValue(t_min)
        self.cursor_b.setValue(t_min + separacion)

        self.actualizar_info_cursores()

    def cursores_en_vista_actual(self):
        x_range = self.plot.viewRange()[0]
        t_ini = float(x_range[0])
        t_fin = float(x_range[1])
        ancho = t_fin - t_ini

        self.cursor_a.setValue(t_ini + ancho * 0.25)
        self.cursor_b.setValue(t_ini + ancho * 0.75)

        self.actualizar_info_cursores()

    def toggle_cursores(self, state):
        self.cursores_visibles = state == QtCore.Qt.Checked

        if self.cursor_a is not None:
            self.cursor_a.setVisible(self.cursores_visibles)

        if self.cursor_b is not None:
            self.cursor_b.setVisible(self.cursores_visibles)

        if self.lbl_cursores is not None:
            self.lbl_cursores.setVisible(self.cursores_visibles)

    def actualizar_mediciones_visibles(self):
        if self.data_plot is None or self.t_plot is None:
            return

        if self.lbl_mediciones is None:
            return

        x_range = self.plot.viewRange()[0]
        t_ini = float(x_range[0])
        t_fin = float(x_range[1])

        mask = (self.t_plot >= t_ini) & (self.t_plot <= t_fin)

        if not np.any(mask):
            self.lbl_mediciones.setText("No hay datos en la ventana visible.")
            return

        lineas = []

        for ch in range(CH_PHY):
            if not self.channel_enabled[ch]:
                continue

            y = self.data_plot[mask, ch]

            if y.size == 0:
                continue

            mediciones = calcular_mediciones_basicas(y)

            texto = formatear_mediciones(
                f"CH{ch + 1} {self.channel_names[ch]}",
                mediciones
            )

            lineas.append(texto)

        if len(lineas) == 0:
            self.lbl_mediciones.setText("No hay canales activos.")
        else:
            self.lbl_mediciones.setText("\n\n".join(lineas))