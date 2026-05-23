# fft_live.py

import numpy as np
import pyqtgraph as pg
from pyqtgraph.Qt import QtWidgets, QtCore


FS_HZ = 32000


class FFTLiveV2(QtWidgets.QMainWindow):
    def __init__(self, fuente_live=None):
        super().__init__()

        self.fuente_live = fuente_live
        self.canal_actual = 0
        self.run_activo = True
        self.f_max = 500

        self.setWindowTitle("Osciloscopio FFT")

        central = QtWidgets.QWidget()
        self.setCentralWidget(central)

        layout_principal = QtWidgets.QHBoxLayout(central)

        # =====================================================
        # ZONA IZQUIERDA: GRÁFICA
        # =====================================================

        zona_grafica = QtWidgets.QVBoxLayout()

        self.titulo = QtWidgets.QLabel("FFT - Análisis en frecuencia")
        self.titulo.setAlignment(QtCore.Qt.AlignCenter)
        self.titulo.setStyleSheet("""
            QLabel {
                font-size: 28px;
                font-weight: bold;
                color: #111111;
            }
        """)

        self.subtitulo = QtWidgets.QLabel("Espectro FFT")
        self.subtitulo.setAlignment(QtCore.Qt.AlignCenter)
        self.subtitulo.setStyleSheet("""
            QLabel {
                font-size: 16px;
                color: #777777;
            }
        """)

        self.plot_fft = pg.PlotWidget()
        self.plot_fft.setBackground("w")
        self.plot_fft.setLabel("left", "Magnitud")
        self.plot_fft.setLabel("bottom", "Frecuencia", units="Hz")
        self.plot_fft.showGrid(x=True, y=True)
        self.plot_fft.setXRange(0, self.f_max)

        self.curva_fft = self.plot_fft.plot(pen=pg.mkPen(width=2))

        zona_grafica.addWidget(self.titulo)
        zona_grafica.addWidget(self.subtitulo)
        zona_grafica.addWidget(self.plot_fft)

        layout_principal.addLayout(zona_grafica, stretch=5)

        # =====================================================
        # PANEL DERECHO
        # =====================================================

        panel = QtWidgets.QFrame()
        panel.setFixedWidth(310)
        panel.setStyleSheet("""
            QFrame {
                background-color: #f7f7f7;
                border-left: 1px solid #cccccc;
            }
        """)

        layout_panel = QtWidgets.QVBoxLayout(panel)
        layout_panel.setSpacing(14)

        # Botón RUN
        self.btn_run = QtWidgets.QPushButton("RUN")
        self.btn_run.setMinimumHeight(48)
        self.btn_run.setStyleSheet("""
            QPushButton {
                font-size: 16px;
                font-weight: bold;
                background-color: #eeeeee;
                border: 1px solid #999999;
                border-radius: 6px;
            }
            QPushButton:hover {
                background-color: #dddddd;
            }
        """)
        self.btn_run.clicked.connect(self.toggle_run)

        layout_panel.addWidget(self.btn_run)

        # Grupo canales
        grupo_canales = QtWidgets.QGroupBox("CANAL")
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

        for ch in range(8):
            btn = QtWidgets.QPushButton(f"CH{ch + 1}")
            btn.setMinimumHeight(38)
            btn.setStyleSheet(self.estilo_boton_canal(False))
            btn.clicked.connect(lambda checked=False, canal=ch: self.seleccionar_canal(canal))

            self.botones_canales.append(btn)

            fila = ch // 2
            columna = ch % 2
            layout_canales.addWidget(btn, fila, columna)

        layout_panel.addWidget(grupo_canales)

        # Grupo configuración
        grupo_config = QtWidgets.QGroupBox("CONFIGURACIÓN")
        grupo_config.setStyleSheet("""
            QGroupBox {
                font-size: 13px;
                font-weight: bold;
                border: 1px solid #999999;
                border-radius: 6px;
                margin-top: 10px;
                padding-top: 15px;
            }
        """)

        layout_config = QtWidgets.QVBoxLayout(grupo_config)

        label_rango = QtWidgets.QLabel("Rango de frecuencia")
        label_rango.setStyleSheet("""
            QLabel {
                font-size: 15px;
                font-weight: bold;
                background-color: white;
                border: 1px solid #dddddd;
                padding: 3px;
            }
        """)

        self.combo_rango = QtWidgets.QComboBox()
        self.combo_rango.addItem("0 - 500 Hz", 500)
        self.combo_rango.addItem("0 - 1 kHz", 1000)
        self.combo_rango.addItem("0 - 2 kHz", 2000)
        self.combo_rango.addItem("0 - 5 kHz", 5000)
        self.combo_rango.addItem("0 - 10 kHz", 10000)
        self.combo_rango.addItem("0 - 16 kHz", 16000)
        self.combo_rango.currentIndexChanged.connect(self.cambiar_rango)

        layout_config.addWidget(label_rango)
        layout_config.addWidget(self.combo_rango)

        layout_panel.addWidget(grupo_config)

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

        self.lbl_fundamental = self.crear_label_medicion("Fundamental: --- Hz")
        self.lbl_vpico = self.crear_label_medicion("Vpico fund.: --- V")
        self.lbl_rms_fund = self.crear_label_medicion("RMS fund.: --- V")
        self.lbl_rms_total = self.crear_label_medicion("RMS total: --- V")
        self.lbl_h3 = self.crear_label_medicion("H3: --- Hz | --- V")
        self.lbl_h5 = self.crear_label_medicion("H5: --- Hz | --- V")
        self.lbl_h7 = self.crear_label_medicion("H7: --- Hz | --- V")
        self.lbl_h9 = self.crear_label_medicion("H9: --- Hz | --- V")
        self.lbl_thd = self.crear_label_medicion("THD: --- %")

        for lbl in [
            self.lbl_fundamental,
            self.lbl_vpico,
            self.lbl_rms_fund,
            self.lbl_rms_total,
            self.lbl_h3,
            self.lbl_h5,
            self.lbl_h7,
            self.lbl_h9,
            self.lbl_thd,
        ]:
            layout_med.addWidget(lbl)

        layout_panel.addWidget(grupo_mediciones)
        layout_panel.addStretch()

        layout_principal.addWidget(panel)

        self.setStyleSheet("""
            QMainWindow {
                background-color: white;
            }
            QWidget {
                background-color: white;
            }
        """)

        self.seleccionar_canal(0)

        if self.fuente_live is not None:
            self.fuente_live.nuevo_bloque.connect(self.recibir_bloque)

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
                background-color: white;
                border: 1px solid #dddddd;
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
            self.btn_run.setText("RUN")
        else:
            self.btn_run.setText("STOP")

    def seleccionar_canal(self, canal):
        self.canal_actual = canal

        for i, btn in enumerate(self.botones_canales):
            btn.setStyleSheet(self.estilo_boton_canal(i == canal))

        self.titulo.setText(f"FFT - Análisis en frecuencia | CH{canal + 1}")

    def cambiar_rango(self):
        self.f_max = self.combo_rango.currentData()
        self.plot_fft.setXRange(0, self.f_max)

    # =====================================================
    # PROCESAMIENTO FFT
    # =====================================================

    def recibir_bloque(self, bloque):
        if not self.run_activo:
            return

        if bloque is None:
            return

        if bloque.shape[0] == 0:
            return

        if bloque.shape[1] <= self.canal_actual:
            return

        y = bloque[:, self.canal_actual]

        y = y - np.mean(y)

        ventana = np.hanning(len(y))
        y_win = y * ventana

        fft = np.fft.rfft(y_win)
        freqs = np.fft.rfftfreq(len(y_win), d=1.0 / FS_HZ)

        magnitud = np.abs(fft)

        idx = freqs <= self.f_max

        self.curva_fft.setData(freqs[idx], magnitud[idx])

        self.calcular_mediciones(freqs, magnitud, y)

    def calcular_mediciones(self, freqs, magnitud, y):
        idx_validos = np.where((freqs > 1) & (freqs <= self.f_max))[0]

        if len(idx_validos) == 0:
            return

        idx_pico = idx_validos[np.argmax(magnitud[idx_validos])]
        f_fund = freqs[idx_pico]

        # =========================
        # Normalización de magnitud FFT
        # =========================
        # Como usamos ventana Hann, corregimos por la ganancia coherente.
        # Para Hann, la ganancia coherente es aproximadamente 0.5.
        n = len(y)
        ganancia_ventana = 0.5

        mag_cruda = magnitud[idx_pico]

        # Estimación de amplitud pico de la fundamental
        vpico_fund = (2.0 * mag_cruda) / (n * ganancia_ventana)

        # RMS de la fundamental
        rms_fund = vpico_fund / np.sqrt(2)

        # RMS total en el tiempo
        rms_total = np.sqrt(np.mean(y ** 2))

        self.lbl_fundamental.setText(f"Fundamental: {f_fund:.1f} Hz")
        self.lbl_vpico.setText(f"Vpico fund.: {vpico_fund:.3f} V")
        self.lbl_rms_fund.setText(f"RMS fund.: {rms_fund:.3f} V")
        self.lbl_rms_total.setText(f"RMS total: {rms_total:.3f} V")

        self.actualizar_armonico(self.lbl_h3, freqs, magnitud, f_fund, 3, n, ganancia_ventana)
        self.actualizar_armonico(self.lbl_h5, freqs, magnitud, f_fund, 5, n, ganancia_ventana)
        self.actualizar_armonico(self.lbl_h7, freqs, magnitud, f_fund, 7, n, ganancia_ventana)
        self.actualizar_armonico(self.lbl_h9, freqs, magnitud, f_fund, 9, n, ganancia_ventana)

        self.lbl_thd.setText("THD: --- %")

    def actualizar_armonico(self, label, freqs, magnitud, f_fund, n_armonico, n_muestras, ganancia_ventana):
        f_obj = f_fund * n_armonico

        if f_obj > self.f_max:
            label.setText(f"H{n_armonico}: --- Hz | --- V")
            return

        idx = np.argmin(np.abs(freqs - f_obj))

        mag_cruda = magnitud[idx]

        vpico = (2.0 * mag_cruda) / (n_muestras * ganancia_ventana)
        rms = vpico / np.sqrt(2)

        label.setText(f"H{n_armonico}: {freqs[idx]:.1f} Hz | {rms:.3f} V")