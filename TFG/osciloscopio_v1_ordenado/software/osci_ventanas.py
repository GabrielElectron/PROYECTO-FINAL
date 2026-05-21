import sys

from pyqtgraph.Qt import QtWidgets, QtCore

from grafica_8ch import Scope8CH


class FFTWindow(QtWidgets.QMainWindow):
    def __init__(self):
        super().__init__()

        self.setWindowTitle("FFT")
        self.setStyleSheet("""
            QMainWindow {
                background-color: white;
            }

            QLabel {
                color: black;
                font-size: 34px;
                font-weight: bold;
            }
        """)

        central = QtWidgets.QWidget()
        self.setCentralWidget(central)

        layout = QtWidgets.QVBoxLayout(central)
        layout.setAlignment(QtCore.Qt.AlignCenter)

        titulo = QtWidgets.QLabel("FFT")
        titulo.setAlignment(QtCore.Qt.AlignCenter)

        layout.addWidget(titulo)


class VentanaInicio(QtWidgets.QMainWindow):
    def __init__(self):
        super().__init__()

        self.osc_window = None
        self.fft_window = None

        self.setWindowTitle("Inicio")
        self.setStyleSheet("""
            QMainWindow {
                background-color: white;
            }

            QPushButton {
                background-color: #f2f2f2;
                color: black;
                border: 2px solid #999999;
                border-radius: 12px;
                font-size: 24px;
                font-weight: bold;
                padding: 20px;
            }

            QPushButton:hover {
                background-color: #e0e0e0;
            }

            QLabel {
                color: black;
                font-size: 34px;
                font-weight: bold;
            }
        """)

        central = QtWidgets.QWidget()
        self.setCentralWidget(central)

        layout = QtWidgets.QVBoxLayout(central)
        layout.setAlignment(QtCore.Qt.AlignCenter)
        layout.setSpacing(30)

        titulo = QtWidgets.QLabel("Osciloscopio")
        titulo.setAlignment(QtCore.Qt.AlignCenter)

        self.btn_abrir_osciloscopio = QtWidgets.QPushButton("ABRIR OSCILOSCOPIO")
        self.btn_abrir_osciloscopio.setMinimumSize(350, 90)
        self.btn_abrir_osciloscopio.clicked.connect(self.abrir_osciloscopio)

        self.btn_abrir_fft = QtWidgets.QPushButton("ABRIR FFT")
        self.btn_abrir_fft.setMinimumSize(350, 90)
        self.btn_abrir_fft.clicked.connect(self.abrir_fft)

        layout.addWidget(titulo)
        layout.addWidget(self.btn_abrir_osciloscopio)
        layout.addWidget(self.btn_abrir_fft)

    def abrir_osciloscopio(self):
        self.osc_window = Scope8CH()
        self.osc_window.showMaximized()

    def abrir_fft(self):
        self.fft_window = FFTWindow()
        self.fft_window.showMaximized()


def main():
    app = QtWidgets.QApplication(sys.argv)

    win = VentanaInicio()
    win.showMaximized()

    sys.exit(app.exec())


if __name__ == "__main__":
    main()