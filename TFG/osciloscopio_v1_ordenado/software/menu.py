# menu.py

import sys
from pyqtgraph.Qt import QtWidgets, QtCore

from osci_ventanas import VentanaInicio
from ensayos import VentanaEnsayos

class MenuPrincipal(QtWidgets.QMainWindow):
    def __init__(self):
        super().__init__()

        self.setWindowTitle("Menú principal")
        self.ventana_mediciones = None
        self.ventana_ensayos = None

        central = QtWidgets.QWidget()
        self.setCentralWidget(central)

        main_layout = QtWidgets.QVBoxLayout(central)
        main_layout.setAlignment(QtCore.Qt.AlignCenter)

        titulo = QtWidgets.QLabel("PROYECTO OSCILOSCOPIO")
        titulo.setAlignment(QtCore.Qt.AlignCenter)
        titulo.setStyleSheet("""
            QLabel {
                font-size: 32px;
                font-weight: bold;
                color: black;
            }
        """)

        self.btn_mediciones = QtWidgets.QPushButton("📈\nMEDICIONES")
        self.btn_mediciones.setMinimumSize(320, 180)
        self.btn_mediciones.setStyleSheet("""
            QPushButton {
                font-size: 26px;
                font-weight: bold;
                background-color: #0b7a2a;
                color: white;
                border-radius: 15px;
                border: 2px solid #064d1b;
            }

            QPushButton:hover {
                background-color: #0f9b38;
            }

            QPushButton:pressed {
                background-color: #07591f;
            }
        """)

        self.btn_mediciones.clicked.connect(self.abrir_mediciones)

        self.btn_ensayos = QtWidgets.QPushButton("💾\nENSAYOS")
        self.btn_ensayos.setMinimumSize(320, 180)
        self.btn_ensayos.setStyleSheet("""
            QPushButton {
                font-size: 26px;
                font-weight: bold;
                background-color: #0b7a2a;
                color: white;
                border-radius: 15px;
                border: 2px solid #064d1b;
            }

            QPushButton:hover {
                background-color: #0f9b38;
            }

            QPushButton:pressed {
                background-color: #07591f;
            }
        """)

        self.btn_ensayos.clicked.connect(self.abrir_ensayos)

        main_layout.addWidget(titulo)
        main_layout.addSpacing(50)

        botones_layout = QtWidgets.QHBoxLayout()
        botones_layout.setAlignment(QtCore.Qt.AlignCenter)
        botones_layout.setSpacing(40)

        botones_layout.addWidget(self.btn_mediciones)
        botones_layout.addWidget(self.btn_ensayos)

        main_layout.addLayout(botones_layout)

        self.setStyleSheet("""
            QMainWindow {
                background-color: white;
            }

            QWidget {
                background-color: white;
            }
        """)

    def abrir_mediciones(self):
        self.ventana_mediciones = VentanaInicio()
        self.ventana_mediciones.showMaximized()

    def abrir_ensayos(self):
        self.ventana_ensayos = VentanaEnsayos()
        self.ventana_ensayos.showMaximized()

    def abrir_ensayos(self):
        self.ventana_ensayos = VentanaEnsayos()
        self.ventana_ensayos.showMaximized()


def main():
    app = QtWidgets.QApplication(sys.argv)

    win = MenuPrincipal()
    win.showMaximized()

    sys.exit(app.exec())


if __name__ == "__main__":
    main()