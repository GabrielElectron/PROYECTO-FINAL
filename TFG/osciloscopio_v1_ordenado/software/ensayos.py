# ensayos.py

import sys
import os
import csv
import numpy as np
import pyqtgraph as pg

from datetime import datetime

from pyqtgraph.Qt import QtWidgets, QtCore


class VentanaEnsayos(QtWidgets.QMainWindow):
    def __init__(self):
        super().__init__()

        self.setWindowTitle("Ensayos")

        self.grabando = False
        self.archivo_actual = None
        self.writer_csv = None
        

        central = QtWidgets.QWidget()
        self.setCentralWidget(central)

        main_layout = QtWidgets.QVBoxLayout(central)
        main_layout.setAlignment(QtCore.Qt.AlignCenter)

        titulo = QtWidgets.QLabel("REGISTRO DE ENSAYOS")
        titulo.setAlignment(QtCore.Qt.AlignCenter)
        titulo.setStyleSheet("""
            QLabel {
                font-size: 34px;
                font-weight: bold;
                color: black;
            }
        """)

        self.lbl_estado = QtWidgets.QLabel("Estado: detenido")
        self.lbl_estado.setAlignment(QtCore.Qt.AlignCenter)
        self.lbl_estado.setStyleSheet("""
            QLabel {
                font-size: 18px;
                color: #333333;
            }
        """)

        self.btn_grabar = QtWidgets.QPushButton("🔴\nGRABAR ENSAYO")
        self.btn_abrir = QtWidgets.QPushButton("📂\nABRIR ENSAYO")
        self.btn_detener = QtWidgets.QPushButton("⏹\nDETENER")

        botones = [self.btn_grabar, self.btn_abrir, self.btn_detener]

        for btn in botones:
            btn.setMinimumSize(260, 150)
            btn.setStyleSheet("""
                QPushButton {
                    font-size: 22px;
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

        self.btn_detener.setEnabled(False)

        botones_layout = QtWidgets.QHBoxLayout()
        botones_layout.setAlignment(QtCore.Qt.AlignCenter)
        botones_layout.setSpacing(35)

        botones_layout.addWidget(self.btn_grabar)
        botones_layout.addWidget(self.btn_abrir)
        botones_layout.addWidget(self.btn_detener)

        main_layout.addWidget(titulo)
        main_layout.addSpacing(30)
        main_layout.addWidget(self.lbl_estado)
        main_layout.addSpacing(50)
        main_layout.addLayout(botones_layout)

        self.btn_grabar.clicked.connect(self.iniciar_grabacion)
        self.btn_detener.clicked.connect(self.detener_grabacion)
        self.btn_abrir.clicked.connect(self.abrir_ensayo)

        self.setStyleSheet("""
            QMainWindow {
                background-color: white;
            }

            QWidget {
                background-color: white;
            }
        """)

    def iniciar_grabacion(self):
        if self.grabando:
            return
        
        carpeta = "ensayos_guardados"

        if not os.path.exists(carpeta):
            os.makedirs(carpeta)

        fecha = datetime.now().strftime("%Y-%m-%d_%H-%M-%S")
        nombre_archivo = f"ensayo_{fecha}.csv"
        ruta = os.path.join(carpeta, nombre_archivo)

        self.archivo_actual = open(ruta, mode="w", newline="", encoding="utf-8")
        self.writer_csv = csv.writer(self.archivo_actual)

        # Encabezado del archivo
        self.writer_csv.writerow([
            "tiempo_s",
            "ch1", "ch2", "ch3", "ch4",
            "ch5", "ch6", "ch7", "ch8"
        ])

        self.grabando = True

        self.lbl_estado.setText(f"Estado: grabando\nArchivo: {ruta}")
        self.btn_grabar.setEnabled(False)
        self.btn_detener.setEnabled(True)

        print(f"Grabación iniciada: {ruta}")

    def detener_grabacion(self):
        self.grabando = False

        if self.archivo_actual is not None:
            self.archivo_actual.close()
            self.archivo_actual = None
            self.writer_csv = None

        self.lbl_estado.setText("Estado: detenido")
        self.btn_grabar.setEnabled(True)
        self.btn_detener.setEnabled(False)

        print("Grabación detenida")

    def abrir_ensayo(self):
        ruta, _ = QtWidgets.QFileDialog.getOpenFileName(
            self,
            "Abrir ensayo",
            "ensayos_guardados",
            "Archivos CSV (*.csv)"
        )

        if ruta:
            nombre = os.path.basename(ruta)
            self.lbl_estado.setText(f"Ensayo seleccionado:\n{nombre}")
            print(f"Archivo seleccionado: {ruta}")

    def closeEvent(self, event):
        if self.grabando:
            self.detener_grabacion()

        event.accept()


class VentanaGraficaEnsayo(QtWidgets.QMainWindow):
    def __init__(self, ruta_csv):
        super().__init__()

        self.setWindowTitle("Visualizador de ensayo")

        central = QtWidgets.QWidget()
        self.setCentralWidget(central)

        layout = QtWidgets.QVBoxLayout(central)

        titulo = QtWidgets.QLabel(f"Ensayo: {os.path.basename(ruta_csv)}")
        titulo.setAlignment(QtCore.Qt.AlignCenter)
        titulo.setStyleSheet("""
            QLabel {
                font-size: 20px;
                font-weight: bold;
                color: black;
                padding: 8px;
            }
        """)

        self.plot = pg.PlotWidget()
        self.plot.setBackground("w")
        self.plot.showGrid(x=True, y=True, alpha=0.3)
        self.plot.setLabel("bottom", "Tiempo", units="s")
        self.plot.setLabel("left", "Tensión", units="V")
        self.plot.addLegend()

        layout.addWidget(titulo)
        layout.addWidget(self.plot)

        self.cargar_csv(ruta_csv)

    def cargar_csv(self, ruta_csv):
        try:
            datos = np.genfromtxt(
                ruta_csv,
                delimiter=",",
                names=True,
                dtype=float
            )

            tiempo = datos["tiempo_s"]

            colores = [
                "y", "c", "m", "g",
                (255, 165, 0), "b", "r", (180, 180, 180)
            ]

            for i in range(1, 9):
                nombre_ch = f"ch{i}"

                if nombre_ch in datos.dtype.names:
                    self.plot.plot(
                        tiempo,
                        datos[nombre_ch],
                        pen=pg.mkPen(colores[i - 1], width=1),
                        name=f"CH{i}"
                    )

            self.plot.enableAutoRange()

        except Exception as e:
            QtWidgets.QMessageBox.critical(
                self,
                "Error",
                f"No se pudo abrir el ensayo:\n{e}"
            )

def main():
    app = QtWidgets.QApplication(sys.argv)

    win = VentanaEnsayos()
    win.showMaximized()

    sys.exit(app.exec())


if __name__ == "__main__":
    main()