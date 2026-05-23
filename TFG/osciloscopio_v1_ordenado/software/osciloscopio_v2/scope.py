# scope.py

import numpy as np
import pyqtgraph as pg
from pyqtgraph.Qt import QtWidgets, QtCore
from grabador_ensayo import GrabadorEnsayo

FS_HZ = 32000
CH_PHY = 8
MAX_POINTS = FS_HZ * 2
MAX_DISPLAY_POINTS = 2000


class ScopeV2(QtWidgets.QMainWindow):
    def __init__(self, fuente_live=None):
        super().__init__()

        self.fuente_live = fuente_live
        self.canal_actual = 0
        self.run_activo = True

        self.grabador = GrabadorEnsayo(
        carpeta_base="ensayos_guardados",
        fs_hz=FS_HZ,
        ch_phy=CH_PHY
        )

        self.buffer = np.zeros((MAX_POINTS, CH_PHY), dtype=np.float32)
        self.wr = 0
        self.filled = False

        self.channel_coupling = ["DC"] * CH_PHY
        self.channel_volts_per_div = [1.0] * CH_PHY
        self.channel_rms_labels = []
        self.channel_boxes = []

        self.channel_names = [f"CH{i + 1}" for i in range(CH_PHY)]

        self.setWindowTitle("Osciloscopio V2 - LIVE")

        central = QtWidgets.QWidget()
        self.setCentralWidget(central)

        layout_principal = QtWidgets.QHBoxLayout(central)

        # =====================================================
        # ZONA IZQUIERDA: GRÁFICA TEMPORAL
        # =====================================================

        zona_grafica = QtWidgets.QVBoxLayout()

        self.titulo = QtWidgets.QLabel("Osciloscopio LIVE | CH1")
        self.titulo.setAlignment(QtCore.Qt.AlignCenter)
        self.titulo.setStyleSheet("""
            QLabel {
                font-size: 28px;
                font-weight: bold;
                color: #eeeeee;
            }
        """)

        self.subtitulo = QtWidgets.QLabel("Señal en el tiempo")
        self.subtitulo.setAlignment(QtCore.Qt.AlignCenter)
        self.subtitulo.setStyleSheet("""
            QLabel {
                font-size: 16px;
                color: #aaaaaa;
            }
        """)

        self.plot_scope = pg.PlotWidget()
        self.plot_scope.setBackground("k")

        self.plot_scope.setLabel("left", "Amplitud", units="V", color="#bbbbbb")
        self.plot_scope.setLabel("bottom", "Tiempo", units="ms", color="#bbbbbb")

        self.plot_scope.showGrid(x=True, y=True, alpha=0.25)

        self.plot_scope.getAxis("left").setPen(pg.mkPen("#888888"))
        self.plot_scope.getAxis("bottom").setPen(pg.mkPen("#888888"))
        self.plot_scope.getAxis("left").setTextPen(pg.mkPen("#bbbbbb"))
        self.plot_scope.getAxis("bottom").setTextPen(pg.mkPen("#bbbbbb"))

        self.channel_colors = [
            (255, 220, 0),     # CH1 amarillo
            (0, 255, 0),       # CH2 verde
            (0, 200, 255),     # CH3 celeste
            (255, 80, 80),     # CH4 rojo
            (255, 0, 255),     # CH5 magenta
            (255, 140, 0),     # CH6 naranja
            (180, 120, 255),   # CH7 violeta
            (180, 180, 180),   # CH8 blanco/gris
        ]

        self.curvas = []

        for ch in range(CH_PHY):
            curva = self.plot_scope.plot(
                pen=pg.mkPen(self.channel_colors[ch], width=1)
            )
            self.curvas.append(curva)

        zona_grafica.addWidget(self.titulo)
        zona_grafica.addWidget(self.subtitulo)
        zona_grafica.addWidget(self.plot_scope)

        layout_principal.addLayout(zona_grafica, stretch=5)

        # =====================================================
        # PANEL DERECHO
        # =====================================================

        panel = QtWidgets.QFrame()
        panel.setFixedWidth(390)
        panel.setStyleSheet("""
            QFrame {
                background-color: #222222;
                border-left: 1px solid #555555;
            }
        """)

        layout_panel = QtWidgets.QVBoxLayout(panel)
        layout_panel.setSpacing(14)

        # Botón RUN
        self.btn_run = QtWidgets.QPushButton("STOP")
        self.btn_run.setMinimumHeight(48)
        self.btn_run.setStyleSheet("""
            QPushButton {
                font-size: 16px;
                font-weight: bold;
                color: white;
                background-color: #087a2f;
                border: 1px solid #00aa44;
                border-radius: 6px;
            }
            QPushButton:hover {
                background-color: #0a963a;
            }
        """)
        self.btn_run.clicked.connect(self.toggle_run)

        layout_panel.addWidget(self.btn_run)

                # Botón GRABAR ENSAYO
        self.btn_grabar = QtWidgets.QPushButton("GRABAR ENSAYO")
        self.btn_grabar.setMinimumHeight(42)
        self.btn_grabar.setStyleSheet("""
            QPushButton {
                font-size: 14px;
                font-weight: bold;
                color: white;
                background-color: #087a2f;
                border: 1px solid #00aa44;
                border-radius: 6px;
            }
            QPushButton:hover {
                background-color: #0a963a;
            }
        """)
        self.btn_grabar.clicked.connect(self.iniciar_grabacion)

        layout_panel.addWidget(self.btn_grabar)


        # Botón DETENER ENSAYO
        self.btn_detener_grabacion = QtWidgets.QPushButton("DETENER ENSAYO")
        self.btn_detener_grabacion.setMinimumHeight(42)
        self.btn_detener_grabacion.setEnabled(False)
        self.btn_detener_grabacion.setStyleSheet("""
            QPushButton {
                font-size: 14px;
                font-weight: bold;
                color: #dddddd;
                background-color: #444444;
                border: 1px solid #777777;
                border-radius: 6px;
            }
            QPushButton:disabled {
                color: #999999;
                background-color: #333333;
                border: 1px solid #555555;
            }
            QPushButton:hover {
                background-color: #555555;
            }
        """)
        self.btn_detener_grabacion.clicked.connect(self.detener_grabacion)

        layout_panel.addWidget(self.btn_detener_grabacion)


        self.lbl_estado_ensayo = QtWidgets.QLabel("Ensayo: detenido")
        self.lbl_estado_ensayo.setStyleSheet("""
            QLabel {
                font-size: 13px;
                font-weight: bold;
                color: #dddddd;
                background-color: #1a1a1a;
                border: 1px solid #555555;
                padding: 4px;
            }
        """)
        layout_panel.addWidget(self.lbl_estado_ensayo)

        # =====================================================
        # CANALES COMPLETOS: CH1 a CH8
        # =====================================================

        grupo_canales = QtWidgets.QGroupBox("CANALES")
        grupo_canales.setStyleSheet("""
            QGroupBox {
                font-size: 13px;
                font-weight: bold;
                border: 1px solid #999999;
                border-radius: 6px;
                margin-top: 10px;
                padding-top: 15px;
            }
        """)

        layout_canales = QtWidgets.QGridLayout(grupo_canales)

        self.botones_canales = []

        for ch in range(CH_PHY):
            caja = self.crear_caja_canal(ch)

            fila = ch % 6
            columna = ch // 6

            layout_canales.addWidget(caja, fila, columna)

        layout_panel.addWidget(grupo_canales)
        
        # Grupo escala
        grupo_escala = QtWidgets.QGroupBox("ESCALA")
        grupo_escala.setStyleSheet("""
            QGroupBox {
                font-size: 13px;
                font-weight: bold;
                border: 1px solid #999999;
                border-radius: 6px;
                margin-top: 10px;
                padding-top: 15px;
            }
        """)

        layout_escala = QtWidgets.QVBoxLayout(grupo_escala)

        self.combo_tiempo = QtWidgets.QComboBox()
        self.combo_tiempo.addItem("10 ms", 10)
        self.combo_tiempo.addItem("20 ms", 20)
        self.combo_tiempo.addItem("50 ms", 50)
        self.combo_tiempo.addItem("100 ms", 100)

        self.combo_tiempo.currentIndexChanged.connect(self.cambiar_escala_tiempo)

        layout_escala.addWidget(QtWidgets.QLabel("Ventana de tiempo"))
        layout_escala.addWidget(self.combo_tiempo)

        layout_panel.addWidget(grupo_escala)

        # Grupo mediciones
        grupo_mediciones = QtWidgets.QGroupBox("MEDICIONES")
        grupo_mediciones.setStyleSheet("""
            QGroupBox {
                font-size: 13px;
                font-weight: bold;
                border: 1px solid #999999;
                border-radius: 6px;
                margin-top: 10px;
                padding-top: 15px;
            }
        """)

        layout_med = QtWidgets.QVBoxLayout(grupo_mediciones)

        self.lbl_vmax = self.crear_label_medicion("Vmax: --- V")
        self.lbl_vmin = self.crear_label_medicion("Vmin: --- V")
        self.lbl_vpp = self.crear_label_medicion("Vpp: --- V")
        self.lbl_rms = self.crear_label_medicion("RMS: --- V")
        self.lbl_media = self.crear_label_medicion("Media: --- V")

        for lbl in [
            self.lbl_vmax,
            self.lbl_vmin,
            self.lbl_vpp,
            self.lbl_rms,
            self.lbl_media,
        ]:
            layout_med.addWidget(lbl)

        layout_panel.addWidget(grupo_mediciones)
        layout_panel.addStretch()

        layout_principal.addWidget(panel)

        self.setStyleSheet("""
            QMainWindow {
                background-color: #111111;
            }

            QWidget {
                background-color: #111111;
                color: #dddddd;
            }

            QLabel {
                color: #dddddd;
            }

            QGroupBox {
                color: #dddddd;
                font-weight: bold;
                border: 1px solid #555555;
                border-radius: 6px;
                margin-top: 10px;
                padding-top: 15px;
            }

            QGroupBox::title {
                subcontrol-origin: margin;
                left: 10px;
                padding: 0 4px;
            }

            QComboBox {
                background-color: #222222;
                color: #eeeeee;
                border: 1px solid #666666;
                padding: 3px;
            }

            QPushButton {
                background-color: #333333;
                color: #eeeeee;
                border: 1px solid #666666;
                border-radius: 6px;
            }

            QRadioButton {
                color: #eeeeee;
                background-color: transparent;
            }
        """)
        self.tiempo_ms = 10
        self.seleccionar_canal(0)

        if self.fuente_live is not None:
            self.fuente_live.nuevo_bloque.connect(self.recibir_bloque)

    def crear_caja_canal(self, ch):
        caja = QtWidgets.QFrame()
        caja.setStyleSheet("""
            QFrame {
                background-color: #2a2a2a;
                border: 1px solid #555555;
                border-radius: 6px;
            }
        """)

        layout = QtWidgets.QVBoxLayout(caja)
        layout.setSpacing(4)

        titulo = QtWidgets.QLabel(f"CH{ch + 1}")
        titulo.setStyleSheet(f"""
            QLabel {{
                font-size: 15px;
                font-weight: bold;
                color: rgb{self.channel_colors[ch]};
                border: none;
            }}
        """)

        layout.addWidget(titulo)

        # -------------------------
        # AC / DC / OFF
        # -------------------------
        fila_coupling = QtWidgets.QHBoxLayout()

        rb_ac = QtWidgets.QRadioButton("AC")
        rb_dc = QtWidgets.QRadioButton("DC")
        rb_off = QtWidgets.QRadioButton("OFF")

        rb_dc.setChecked(True)

        rb_ac.toggled.connect(lambda checked, canal=ch: self.set_coupling(canal, "AC", checked))
        rb_dc.toggled.connect(lambda checked, canal=ch: self.set_coupling(canal, "DC", checked))
        rb_off.toggled.connect(lambda checked, canal=ch: self.set_coupling(canal, "OFF", checked))

        fila_coupling.addWidget(rb_ac)
        fila_coupling.addWidget(rb_dc)
        fila_coupling.addWidget(rb_off)

        layout.addLayout(fila_coupling)

        # -------------------------
        # RMS
        # -------------------------
        lbl_rms = QtWidgets.QLabel("RMS: --- V")
        lbl_rms.setAlignment(QtCore.Qt.AlignCenter)
        lbl_rms.setStyleSheet("""
            QLabel {
                font-size: 13px;
                font-weight: bold;
                color: #eeeeee;
                background-color: #1a1a1a;
                border: 1px solid #555555;
                padding: 3px;
            }
        """)

        self.channel_rms_labels.append(lbl_rms)
        layout.addWidget(lbl_rms)

        # -------------------------
        # V/div
        # -------------------------
        combo_vdiv = QtWidgets.QComboBox()
        combo_vdiv.addItem("0.1 V/div", 0.1)
        combo_vdiv.addItem("0.2 V/div", 0.2)
        combo_vdiv.addItem("0.5 V/div", 0.5)
        combo_vdiv.addItem("1 V/div", 1.0)
        combo_vdiv.addItem("2 V/div", 2.0)
        combo_vdiv.addItem("5 V/div", 5.0)
        combo_vdiv.addItem("10 V/div", 10.0)

        combo_vdiv.setCurrentIndex(3)
        combo_vdiv.currentIndexChanged.connect(
            lambda index, canal=ch, combo=combo_vdiv: self.set_vdiv(canal, combo.currentData())
        )

        layout.addWidget(combo_vdiv)

        caja.mousePressEvent = lambda event, canal=ch: self.seleccionar_canal(canal)

        self.channel_boxes.append(caja)

        return caja
    
    def set_coupling(self, canal, modo, checked):
        if checked:
            self.channel_coupling[canal] = modo
            self.refresh_plot()


    def set_vdiv(self, canal, valor):
        self.channel_volts_per_div[canal] = valor
        self.refresh_plot()

    # =====================================================
    # ESTILOS
    # =====================================================

    def estilo_boton_canal(self, activo):
        if activo:
            return """
                QPushButton {
                    font-size: 16px;
                    font-weight: bold;
                    color: white;
                    background-color: #087a2f;
                    border: 1px solid #055c23;
                    border-radius: 6px;
                }
            """
        else:
            return """
                QPushButton {
                    font-size: 16px;
                    font-weight: bold;
                    color: black;
                    background-color: #eeeeee;
                    border: 1px solid #999999;
                    border-radius: 6px;
                }
                QPushButton:hover {
                    background-color: #dddddd;
                }
            """

    def crear_label_medicion(self, texto):
        lbl = QtWidgets.QLabel(texto)
        lbl.setStyleSheet("""
            QLabel {
                font-size: 14px;
                font-weight: bold;
                color: #eeeeee;
                background-color: #1a1a1a;
                border: 1px solid #555555;
                padding: 3px;
            }
        """)
        return lbl

    # =====================================================
    # CONTROLES
    # =====================================================

    def toggle_run(self):
        self.run_activo = not self.run_activo

        if self.run_activo:
            self.btn_run.setText("STOP")
            self.btn_run.setStyleSheet("""
                QPushButton {
                    font-size: 16px;
                    font-weight: bold;
                    color: white;
                    background-color: #087a2f;
                    border: 1px solid #00aa44;
                    border-radius: 6px;
                }
                QPushButton:hover {
                    background-color: #0a963a;
                }
            """)
        else:
            self.btn_run.setText("RUN")
            self.btn_run.setStyleSheet("""
                QPushButton {
                    font-size: 16px;
                    font-weight: bold;
                    color: white;
                    background-color: #444444;
                    border: 1px solid #777777;
                    border-radius: 6px;
                }
                QPushButton:hover {
                    background-color: #555555;
                }
            """)

    def iniciar_grabacion(self):
        nombre, ok = QtWidgets.QInputDialog.getText(
            self,
            "Nuevo ensayo",
            "Nombre del ensayo:"
        )

        if not ok:
            return

        ruta = self.grabador.iniciar(nombre)

        self.btn_grabar.setEnabled(False)
        self.btn_detener_grabacion.setEnabled(True)
        self.lbl_estado_ensayo.setText(f"Ensayo: grabando\n{ruta}")


    def detener_grabacion(self):
        ruta = self.grabador.detener()

        self.btn_grabar.setEnabled(True)
        self.btn_detener_grabacion.setEnabled(False)

        if ruta is not None:
            self.lbl_estado_ensayo.setText(f"Ensayo guardado:\n{ruta}")
        else:
            self.lbl_estado_ensayo.setText("Ensayo: detenido")

    def seleccionar_canal(self, canal):
        self.canal_actual = canal
        self.titulo.setText(f"Osciloscopio LIVE | CH{canal + 1}")

        for i, caja in enumerate(self.channel_boxes):
            if i == canal:
                caja.setStyleSheet("""
                    QFrame {
                        background-color: #1f3b28;
                        border: 2px solid #00aa44;
                        border-radius: 6px;
                    }
                """)
            else:
                caja.setStyleSheet("""
                    QFrame {
                        background-color: #2a2a2a;
                        border: 1px solid #555555;
                        border-radius: 6px;
                    }
                """)

    def cambiar_escala_tiempo(self):
        self.tiempo_ms = self.combo_tiempo.currentData()

    # =====================================================
    # RECEPCIÓN DE DATOS
    # =====================================================

    def recibir_bloque(self, bloque):
        if bloque is None:
            return

        if bloque.shape[0] == 0:
            return

        if bloque.shape[1] < CH_PHY:
            return

        # La grabación debe seguir aunque la pantalla esté en STOP
        self.grabador.guardar_bloque(bloque)

        # Si está en STOP, no actualizamos la gráfica
        if not self.run_activo:
            return

        data = bloque.astype(np.float32)

        n = data.shape[0]

        if n >= MAX_POINTS:
            self.buffer[:, :] = data[-MAX_POINTS:, :]
            self.wr = 0
            self.filled = True
        else:
            end = self.wr + n

            if end <= MAX_POINTS:
                self.buffer[self.wr:end, :] = data

                if end == MAX_POINTS:
                    self.filled = True
            else:
                first = MAX_POINTS - self.wr
                self.buffer[self.wr:, :] = data[:first, :]
                self.buffer[:end % MAX_POINTS, :] = data[first:]
                self.filled = True

            self.wr = end % MAX_POINTS

        self.refresh_plot()
        
    def get_y_all_from_buffer(self):
        if self.filled:
            y_all = np.vstack((self.buffer[self.wr:, :], self.buffer[:self.wr, :]))
        else:
            y_all = self.buffer[:self.wr, :]

        return y_all
    
    def refresh_plot(self):
        y_all = self.get_y_all_from_buffer()

        if y_all.shape[0] == 0:
            return

        n_muestras_mostrar = int((self.tiempo_ms / 1000.0) * FS_HZ)
        n_muestras_mostrar = max(2, min(n_muestras_mostrar, y_all.shape[0]))

        y_visible = y_all[-n_muestras_mostrar:, :]

        x_ms = (np.arange(y_visible.shape[0]) / FS_HZ) * 1000.0

        step = max(1, y_visible.shape[0] // MAX_DISPLAY_POINTS)

        x_plot = x_ms[::step]
        y_plot = y_visible[::step, :]

        for ch in range(CH_PHY):
            y = y_plot[:, ch]

            coupling = self.channel_coupling[ch]

            if coupling == "OFF":
                self.curvas[ch].setData([], [])
                continue

            if coupling == "AC":
                y = y - np.mean(y)

            y_display = y / self.channel_volts_per_div[ch]

            self.curvas[ch].setData(x_plot, y_display)

        for ch in range(CH_PHY):
            if ch < len(self.channel_rms_labels):
                y_ch = y_visible[:, ch]

                if self.channel_coupling[ch] == "OFF":
                    self.channel_rms_labels[ch].setText("RMS: --- V")
                else:
                    if self.channel_coupling[ch] == "AC":
                        y_ch = y_ch - np.mean(y_ch)

                    rms = np.sqrt(np.mean(y_ch ** 2))
                    self.channel_rms_labels[ch].setText(f"RMS: {rms:.3f} V")

        self.plot_scope.setXRange(0, self.tiempo_ms)

        # Por ahora las mediciones del panel derecho quedan para el canal seleccionado.
        self.calcular_mediciones(y_visible[:, self.canal_actual])
    
    def calcular_mediciones(self, y):
        if len(y) == 0:
            return

        vmax = np.max(y)
        vmin = np.min(y)
        vpp = vmax - vmin
        rms = np.sqrt(np.mean(y ** 2))
        media = np.mean(y)

        self.lbl_vmax.setText(f"Vmax: {vmax:.3f} V")
        self.lbl_vmin.setText(f"Vmin: {vmin:.3f} V")
        self.lbl_vpp.setText(f"Vpp: {vpp:.3f} V")
        self.lbl_rms.setText(f"RMS: {rms:.3f} V")
        self.lbl_media.setText(f"Media: {media:.3f} V")