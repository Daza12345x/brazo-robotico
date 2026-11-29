"""Entrada de la GUI. Requiere: pip install -r requirements-gui.txt"""
import sys


def main():
    from PySide6.QtWidgets import QApplication
    from gui.ventana import VentanaBrazo
    app = QApplication(sys.argv)
    v = VentanaBrazo()
    v.resize(1100, 750)
    v.show()
    sys.exit(app.exec())


if __name__ == '__main__':
    main()
