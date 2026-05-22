from pyqtgraph.Qt import QtWidgets, QtCore


class MenuPrincipalV2(QtWidgets.QMainWindow):
    def __init__(self):
        super().__init__()

        self.setWindowTitle("Osciloscopio V2 - Menú principal")

        central = QtWidgets.QWidget()
        self.setCentralWidget(central)

        layout = QtWidgets.QVBoxLayout(central)
        layout.setAlignment(QtCore.Qt.AlignCenter)
        layout.setSpacing(20)

        titulo = QtWidgets.QLabel("Osciloscopio V2")
        titulo.setAlignment(QtCore.Qt.AlignCenter)
        titulo.setStyleSheet("""
            QLabel {
                font-size: 36px;
                font-weight: bold;
                color: #222222;
            }
        """)

        subtitulo = QtWidgets.QLabel("Versión modular para live, replay, grabación y FFT")
        subtitulo.setAlignment(QtCore.Qt.AlignCenter)
        subtitulo.setStyleSheet("""
            QLabel {
                font-size: 18px;
                color: #555555;
            }
        """)

        self.btn_live = QtWidgets.QPushButton("Abrir osciloscopio LIVE")
        self.btn_replay = QtWidgets.QPushButton("Abrir ensayo grabado")
        self.btn_fft_live = QtWidgets.QPushButton("Abrir FFT LIVE")
        self.btn_fft_replay = QtWidgets.QPushButton("Abrir FFT de ensayo")

        botones = [
            self.btn_live,
            self.btn_replay,
            self.btn_fft_live,
            self.btn_fft_replay,
        ]

        for btn in botones:
            btn.setMinimumSize(320, 55)
            btn.setStyleSheet("""
                QPushButton {
                    font-size: 18px;
                    padding: 10px;
                    background-color: #f2f2f2;
                    border: 1px solid #bbbbbb;
                    border-radius: 8px;
                }

                QPushButton:hover {
                    background-color: #e0e0e0;
                }
            """)
            layout.addWidget(btn, alignment=QtCore.Qt.AlignCenter)

        layout.insertWidget(0, titulo)
        layout.insertWidget(1, subtitulo)

        self.setStyleSheet("""
            QMainWindow {
                background-color: white;
            }
            QWidget {
                background-color: white;
            }
        """)