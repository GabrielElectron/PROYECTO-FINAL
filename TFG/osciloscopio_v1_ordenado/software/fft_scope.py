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
                font-size: 28px;
                font-weight: bold;
            }
        """)

        central = QtWidgets.QWidget()
        self.setCentralWidget(central)

        layout = QtWidgets.QVBoxLayout(central)
        layout.setContentsMargins(20, 20, 20, 20)
        layout.setSpacing(15)

        titulo = QtWidgets.QLabel("FFT - Análisis en frecuencia")
        titulo.setAlignment(QtCore.Qt.AlignCenter)

        self.plot_fft = pg.PlotWidget()
        self.plot_fft.setBackground("w")
        self.plot_fft.showGrid(x=True, y=True)
        self.plot_fft.setLabel("bottom", "Frecuencia", units="Hz")
        self.plot_fft.setLabel("left", "Magnitud")
        self.plot_fft.setTitle("Espectro FFT")

        self.curva_fft = self.plot_fft.plot([], [], pen=pg.mkPen(width=2))

        layout.addWidget(titulo)
        layout.addWidget(self.plot_fft)