"""Bandeau d'état de la connexion."""

from ..qt_signal import Signal
from PyQt6.QtWidgets import QFrame
from PyQt6.QtWidgets import QHBoxLayout
from PyQt6.QtWidgets import QLabel
from PyQt6.QtWidgets import QPushButton
from PyQt6.QtWidgets import QWidget

# --- HEADER ---


class HeaderBar(QFrame):
    reconnect_requested = Signal()

    title_label: QLabel
    status_label: QLabel
    reconnect_btn: QPushButton

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.setStyleSheet("background-color:#263238;")

        layout = QHBoxLayout(self)
        layout.setContentsMargins(12, 8, 12, 8)

        self.title_label = QLabel("")
        self.title_label.setStyleSheet("color:white;font-weight:bold;font-size:16px;")

        layout.addWidget(self.title_label)
        layout.addStretch()

        self.status_label = QLabel("● Disconnected")
        self.status_label.setStyleSheet("color:#ef5350;font-weight:bold;")

        layout.addWidget(self.status_label)

        self.reconnect_btn = QPushButton("Reconnecter")
        self.reconnect_btn.setVisible(False)
        self.reconnect_btn.clicked.connect(self.reconnect_requested.emit)

        layout.addWidget(self.reconnect_btn)

    def set_title(self, title: str) -> None:
        self.title_label.setText(title)

    def set_connected(self, connected: bool, robot_ip: str = "") -> None:
        if connected:
            self.status_label.setText(f"● Connected ({robot_ip})")
            self.status_label.setStyleSheet("color:#66bb6a;font-weight:bold;")
            self.reconnect_btn.setVisible(False)

        else:
            self.status_label.setText("● Disconnected")
            self.status_label.setStyleSheet("color:#ef5350;font-weight:bold;")

    def set_connection_lost(self, robot_ip: str = "") -> None:
        self.status_label.setText("● Connexion lost")
        self.status_label.setStyleSheet("color:#ffa726;font-weight:bold;")
        self.reconnect_btn.setVisible(True)
