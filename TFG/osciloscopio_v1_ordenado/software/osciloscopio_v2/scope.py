from pyqtgraph.Qt import QtWidgets


class ScopeV2(QtWidgets.QMainWindow):
    def __init__(self, fuente_live=None):
        super().__init__()

        self.fuente_live = fuente_live

        self.setWindowTitle("Osciloscopio V2 - LIVE")

        central = QtWidgets.QWidget()
        self.setCentralWidget(central)

        layout = QtWidgets.QVBoxLayout()
        central.setLayout(layout)

        self.label = QtWidgets.QLabel("Osciloscopio LIVE esperando datos...")
        self.label.setStyleSheet("font-size: 26px; font-weight: bold;")

        layout.addStretch()
        layout.addWidget(self.label)
        layout.addStretch()

        if self.fuente_live is not None:
            self.fuente_live.nuevo_bloque.connect(self.recibir_bloque)

    def recibir_bloque(self, bloque):
        self.label.setText(f"Osciloscopio recibió bloque: {bloque.shape}")