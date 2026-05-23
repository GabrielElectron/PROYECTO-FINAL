# fuente_live.py

import numpy as np
from pyqtgraph.Qt import QtCore


class FuenteLiveSerial(QtCore.QObject):
    nuevo_bloque = QtCore.Signal(object)

    def __init__(self, puerto="COM3", baudrate=921600, parent=None):
        super().__init__(parent)

        self.puerto = puerto
        self.baudrate = baudrate
        self.activo = False

        self.fs_hz = 32000
        self.n_muestras = 2048

        self.timer = QtCore.QTimer()
        self.timer.timeout.connect(self.leer_serial)

        self.contador = 0
        self.indice_muestra = 0

    def iniciar(self):
        if self.activo:
            return

        self.activo = True
        self.timer.start(50)

        print("Fuente LIVE iniciada")
        print(f"Puerto: {self.puerto}")
        print(f"Baudrate: {self.baudrate}")

    def detener(self):
        self.timer.stop()
        self.activo = False
        print("Fuente LIVE detenida")

    def leer_serial(self):
        """
        Por ahora genera datos falsos para probar la arquitectura.

        Bloque:
        - 512 muestras
        - 8 canales
        - Canal 1: seno de 120 Hz
        - Canal 2: seno de 50 Hz
        - Canales restantes: cero
        """

        n = np.arange(self.n_muestras) + self.indice_muestra
        t = n / self.fs_hz

        bloque = np.zeros((self.n_muestras, 8), dtype=float)

        # Canal 1: 120 Hz
        bloque[:, 0] = 1.0 * np.sin(2 * np.pi * 120 * t)

        # Canal 2: 50 Hz
        bloque[:, 1] = 0.7 * np.sin(2 * np.pi * 50 * t)

        # Un poco de ruido suave para que sea más realista
        bloque += 0.02 * np.random.randn(self.n_muestras, 8)

        self.indice_muestra += self.n_muestras
        self.contador += 1

        print(f"Bloque emitido #{self.contador}: {bloque.shape}")

        self.nuevo_bloque.emit(bloque)