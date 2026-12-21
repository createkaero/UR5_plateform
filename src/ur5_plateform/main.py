"""Point d'entrée : python main.py"""

from .ui.main_window import MainWindow
from PyQt6.QtWidgets import QApplication
import sys


def main() -> None:
    app = QApplication(sys.argv)

    window = MainWindow()
    window.showMaximized()

    sys.exit(app.exec())


if __name__ == "__main__":
    main()
