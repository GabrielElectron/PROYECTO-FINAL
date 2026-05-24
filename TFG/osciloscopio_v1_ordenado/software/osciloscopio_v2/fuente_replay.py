# fuente_replay.py

import numpy as np
import csv
import os


class FuenteReplayCSV:
    def __init__(self, ruta_archivo, fs_hz=32000, ch_phy=8):
        self.ruta_archivo = ruta_archivo
        self.fs_hz = fs_hz
        self.ch_phy = ch_phy

        self.t_s = None
        self.data = None

    def cargar(self):
        if not os.path.exists(self.ruta_archivo):
            raise FileNotFoundError(f"No existe el archivo: {self.ruta_archivo}")

        tiempos = []
        canales = []

        with open(self.ruta_archivo, "r", encoding="utf-8") as f:
            reader = csv.reader(f)

            encabezado = next(reader, None)

            for fila in reader:
                if len(fila) < 2 + self.ch_phy:
                    continue

                try:
                    t = float(fila[1])
                    valores = [float(fila[2 + ch]) for ch in range(self.ch_phy)]
                except ValueError:
                    continue

                tiempos.append(t)
                canales.append(valores)

        self.t_s = np.array(tiempos, dtype=np.float64)
        self.data = np.array(canales, dtype=np.float32)

        if self.data.size == 0:
            raise ValueError("El archivo CSV no tiene datos válidos para reproducir.")

        return self.data

    def obtener_datos(self):
        if self.data is None:
            return self.cargar()

        return self.data

    def obtener_tiempos(self):
        if self.t_s is None:
            self.cargar()

        return self.t_s