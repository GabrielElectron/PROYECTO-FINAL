import sys
from pyqtgraph.Qt import QtWidgets

from menu_principal import MenuPrincipalV2


def main():
    app = QtWidgets.QApplication(sys.argv)

    ventana = MenuPrincipalV2()
    ventana.showMaximized()

    sys.exit(app.exec_())


if __name__ == "__main__":
    main()