"""Page Connexion."""

from PyQt6.QtCore import Qt
from PyQt6.QtCore import pyqtSignal
from PyQt6.QtWidgets import QFormLayout
from PyQt6.QtWidgets import QGroupBox
from PyQt6.QtWidgets import QLabel
from PyQt6.QtWidgets import QLineEdit
from PyQt6.QtWidgets import QPushButton
from PyQt6.QtWidgets import QVBoxLayout
from PyQt6.QtWidgets import QWidget

# --- PAGE CONNEXION ---


class ConnectionPage(QWidget):
    connect_requested = pyqtSignal(str)

    def __init__(self, parent=None):
        super().__init__(parent)

        layout = QVBoxLayout(self)
        layout.addStretch()
        box = QGroupBox("Connexion au robot")
        box.setMaximumWidth(500)
        form = QFormLayout(box)
        self.ip_input = QLineEdit("192.168.88.24")
        form.addRow("IP du robot :", self.ip_input)

        self.connect_btn = QPushButton("Se connecter")
        self.connect_btn.clicked.connect(
            lambda: self.connect_requested.emit(self.ip_input.text().strip())
        )

        form.addRow(self.connect_btn)
        self.info_label = QLabel("")
        self.info_label.setWordWrap(True)
        form.addRow(self.info_label)

        layout.addWidget(box, alignment=Qt.AlignmentFlag.AlignHCenter)
        layout.addStretch()

    def set_status(self, message):
        self.info_label.setText(message)

    def set_connecting(self, connecting):
        self.connect_btn.setEnabled(not connecting)
