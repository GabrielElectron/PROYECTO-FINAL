# grabador_ensayo.py

import os
import csv
from datetime import datetime


class GrabadorEnsayo:
    def __init__(self, carpeta_base="ensayos_guardados", fs_hz=32000, ch_phy=8):
        self.carpeta_base = carpeta_base
        self.fs_hz = fs_hz
        self.ch_phy = ch_phy

        self.grabando = False
        self.archivo = None
        self.writer = None
        self.ruta_archivo = None
        self.contador_muestras = 0

    def iniciar(self, nombre_ensayo=None):
        if self.grabando:
            return self.ruta_archivo

        os.makedirs(self.carpeta_base, exist_ok=True)

        fecha = datetime.now().strftime("%Y%m%d_%H%M%S")

        if nombre_ensayo is None or nombre_ensayo.strip() == "":
            nombre_ensayo = f"ensayo_{fecha}"

        nombre_ensayo = nombre_ensayo.replace(" ", "_")

        self.ruta_archivo = os.path.join(
            self.carpeta_base,
            f"{nombre_ensayo}.csv"
        )

        self.archivo = open(self.ruta_archivo, "w", newline="", encoding="utf-8")
        self.writer = csv.writer(self.archivo)

        encabezado = ["n", "t_s"]
        for ch in range(self.ch_phy):
            encabezado.append(f"CH{ch + 1}_V")

        self.writer.writerow(encabezado)

        self.contador_muestras = 0
        self.grabando = True

        print(f"Grabación iniciada: {self.ruta_archivo}")

        return self.ruta_archivo

    def detener(self):
        if not self.grabando:
            return None

        self.grabando = False

        if self.archivo is not None:
            self.archivo.flush()
            self.archivo.close()

        ruta = self.ruta_archivo

        self.archivo = None
        self.writer = None
        self.ruta_archivo = None

        print(f"Grabación detenida: {ruta}")

        return ruta

    def guardar_bloque(self, bloque):
        if not self.grabando:
            return

        if bloque is None:
            return

        if self.writer is None:
            return

        n_muestras = bloque.shape[0]

        for i in range(n_muestras):
            t_s = self.contador_muestras / self.fs_hz

            fila = [
                self.contador_muestras,
                t_s,
            ]

            for ch in range(self.ch_phy):
                fila.append(float(bloque[i, ch]))

            self.writer.writerow(fila)

            self.contador_muestras += 1