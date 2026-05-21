from pyqtgraph.Qt import QtWidgets, QtCore
import pyqtgraph as pg


class FFTScope(QtWidgets.QMainWindow):
    def __init__(self):
        super().__init__()

        self.setWindowTitle("Osciloscopio FFT")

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
        self.btn_run.setMinimumHeight(50)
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

        self.btn_calcular = QtWidgets.QPushButton("CALCULAR FFT")
        self.btn_calcular.setMinimumHeight(45)

        config_layout.addWidget(lbl_escala)
        config_layout.addWidget(self.cmb_rango)
        config_layout.addWidget(self.btn_calcular)

        panel_layout.addWidget(grupo_config)

        grupo_mediciones = QtWidgets.QGroupBox("MEDICIONES")
        mediciones_layout = QtWidgets.QVBoxLayout(grupo_mediciones)

        self.lbl_fundamental = QtWidgets.QLabel("Fundamental: --- Hz")
        self.lbl_magnitud = QtWidgets.QLabel("Magnitud: ---")
        self.lbl_thd = QtWidgets.QLabel("THD: --- %")

        mediciones_layout.addWidget(self.lbl_fundamental)
        mediciones_layout.addWidget(self.lbl_magnitud)
        mediciones_layout.addWidget(self.lbl_thd)

        panel_layout.addWidget(grupo_mediciones)

        panel_layout.addStretch()

        main_layout.addLayout(left_layout)
        main_layout.addWidget(panel)

    def seleccionar_canal(self, canal):
        self.canal_seleccionado = canal

        for i, btn in enumerate(self.btn_canales):
            btn.setChecked(i == canal)

        print(f"Canal seleccionado para FFT: CH{canal + 1}")

if __name__ == "__main__":
    import sys

    app = QtWidgets.QApplication(sys.argv)

    win = FFTScope()
    win.showMaximized()

    sys.exit(app.exec())