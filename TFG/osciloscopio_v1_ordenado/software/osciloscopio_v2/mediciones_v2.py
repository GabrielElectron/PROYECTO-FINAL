# mediciones_v2.py

import numpy as np


def calcular_mediciones_basicas(y):
    """
    Calcula mediciones básicas de una señal.
    """

    if y is None:
        return None

    y = np.asarray(y)

    if y.size == 0:
        return None

    y_rms = float(np.sqrt(np.mean(y ** 2)))
    y_max = float(np.max(y))
    y_min = float(np.min(y))
    y_pp = float(y_max - y_min)
    y_media = float(np.mean(y))

    return {
        "rms": y_rms,
        "max": y_max,
        "min": y_min,
        "pp": y_pp,
        "media": y_media,
    }


def formatear_mediciones(nombre_canal, mediciones, unidad=""):
    """
    Devuelve un texto listo para mostrar en la interfaz.
    """

    if mediciones is None:
        return f"{nombre_canal}\nSin datos"

    sufijo = f" {unidad}" if unidad else ""

    return (
        f"{nombre_canal}\n"
        f"RMS: {mediciones['rms']:.4f}{sufijo} | Max: {mediciones['max']:.4f}{sufijo}\n"
        f"Min: {mediciones['min']:.4f}{sufijo} | Vpp: {mediciones['pp']:.4f}{sufijo}\n"
        f"Med: {mediciones['media']:.4f}{sufijo}"
    )