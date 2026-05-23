from pyqtgraph.Qt import QtWidgets, QtCore

from fuente_live import FuenteLiveSerial
from scope import ScopeV2
from fft_live import FFTLiveV2
from scope_replay import ScopeReplayV2


class MenuPrincipalV2(QtWidgets.QMainWindow):
    def __init__(self):
        super().__init__()

        self.fuente_live = FuenteLiveSerial(puerto="COM3", baudrate=921600)

        self.scope_live = None
        self.fft_live = None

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

        # Conexión de botones
        self.btn_live.clicked.connect(self.abrir_scope_live)
        self.btn_fft_live.clicked.connect(self.abrir_fft_live)
        self.btn_replay.clicked.connect(self.abrir_replay)

    def abrir_scope_live(self):
        if not self.fuente_live.activo:
            self.fuente_live.iniciar()

        self.scope_live = ScopeV2(fuente_live=self.fuente_live)
        self.scope_live.showMaximized()

    def abrir_fft_live(self):
        if not self.fuente_live.activo:
            self.fuente_live.iniciar()

        self.fft_live = FFTLiveV2(fuente_live=self.fuente_live)
        self.fft_live.showMaximized()

    def abrir_replay(self):
        ruta, _ = QtWidgets.QFileDialog.getOpenFileName(
            self,
            "Abrir ensayo grabado",
            "ensayos_guardados",
            "Archivos CSV (*.csv)"
        )

        if ruta == "":
            return

        self.scope_replay = ScopeReplayV2(ruta)
        self.scope_replay.showMaximized()