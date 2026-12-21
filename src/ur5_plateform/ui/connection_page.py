"""Page Connexion."""

from ..qt_signal import Signal
from PyQt6.QtCore import Qt
from PyQt6.QtWidgets import QFormLayout
from PyQt6.QtWidgets import QGroupBox
from PyQt6.QtWidgets import QLabel
from PyQt6.QtWidgets import QLineEdit
from PyQt6.QtWidgets import QPushButton
from PyQt6.QtWidgets import QVBoxLayout
from PyQt6.QtWidgets import QWidget

# --- PAGE CONNEXION ---


class ConnectionPage(QWidget):
    connect_requested = Signal(str)

    ip_input: QLineEdit
    connect_btn: QPushButton
    info_label: QLabel

    def __init__(self, parent: QWidget | None = None) -> None:
        # Stubs PyQt6 6.12 : parent annoté typing.Self au lieu de QWidget | None
        super().__init__(parent)  # pyrefly: ignore[bad-argument-type]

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

    def set_status(self, message: str) -> None:
        self.info_label.setText(message)

    def set_connecting(self, connecting: bool) -> None:
        self.connect_btn.setEnabled(not connecting)
