"""Page Teach TCP."""

from PyQt6.QtCore import Qt
from PyQt6.QtCore import pyqtSignal
from PyQt6.QtWidgets import QDoubleSpinBox
from PyQt6.QtWidgets import QFileDialog
from PyQt6.QtWidgets import QFormLayout
from PyQt6.QtWidgets import QGroupBox
from PyQt6.QtWidgets import QLineEdit
from PyQt6.QtWidgets import QListWidget
from PyQt6.QtWidgets import QMessageBox
from PyQt6.QtWidgets import QPushButton
from PyQt6.QtWidgets import QVBoxLayout
from PyQt6.QtWidgets import QWidget
import ast
import csv

# --- PAGE TEACH TCP ---


class TeachTCPPage(QWidget):
    tcp_added = pyqtSignal(str, list)
    capture_requested = pyqtSignal()

    def __init__(self, parent=None):
        super().__init__(parent)

        root = QVBoxLayout(self)

        box = QGroupBox("Nouveau TCP")
        box.setMinimumWidth(650)

        form = QFormLayout(box)

        self.name_input = QLineEdit()
        form.addRow("Nom :", self.name_input)

        self.spin_boxes = {}

        for axis in ["X", "Y", "Z", "RX", "RY", "RZ"]:
            spin = QDoubleSpinBox()
            spin.setDecimals(3)
            spin.setRange(-3.5, 3.5)
            spin.setSingleStep(0.001)
            form.addRow(f"{axis} :", spin)
            self.spin_boxes[axis] = spin

        button = QPushButton("Ajouter à la liste des TCP")
        button.clicked.connect(self._on_add_clicked)
        form.addRow(button)

        button = QPushButton("Enregistrer sous la lise des TCP")
        button.clicked.connect(self._on_enregistrer_clicked)
        form.addRow(button)

        button = QPushButton("Load TCP depuis un fichier CSV")
        button.clicked.connect(self._on_load_clicked)
        form.addRow(button)

        root.addWidget(box, alignment=Qt.AlignmentFlag.AlignHCenter)

        list_box = QGroupBox("TCP enregistrés")
        list_box.setMinimumWidth(650)
        list_layout = QVBoxLayout(list_box)

        self.tcp_list_widget = QListWidget()
        self.tcp_list_widget.setMinimumWidth(600)
        list_layout.addWidget(
            self.tcp_list_widget, alignment=Qt.AlignmentFlag.AlignHCenter
        )
        root.addWidget(list_box, alignment=Qt.AlignmentFlag.AlignHCenter)

    def _on_add_clicked(self):
        name = self.name_input.text().strip()
        if not name:
            QMessageBox.warning(
                self, "Nom manquant", "Donne un nom à ce TCP avant de l'ajouter."
            )
            return
        pose = [
            self.spin_boxes[axis].value() for axis in ["X", "Y", "Z", "RX", "RY", "RZ"]
        ]
        self.tcp_added.emit(name, pose)
        self.tcp_list_widget.addItem(f"{name} : {[f'{v:.4f}' for v in pose]}")
        self.name_input.clear()

    def _on_enregistrer_clicked(self):
        path, _ = QFileDialog.getSaveFileName(
            self, "Enregistrer sous", "tcp_list.csv", "CSV (*.csv)"
        )
        if not path:
            return
        try:
            with open(path, "w", newline="", encoding="utf-8") as f:
                writer = csv.writer(f)
                writer.writerow(["name", "X", "Y", "Z", "RX", "RY", "RZ"])
                for i in range(self.tcp_list_widget.count()):
                    name, pose_str = self.tcp_list_widget.item(i).text().split(" : ", 1)
                    pose = [float(v) for v in ast.literal_eval(pose_str)]
                    writer.writerow([name, *pose])

            QMessageBox.information(
                self, "Enregistrement réussi", f"Liste des TCP enregistrée dans {path}"
            )
        except Exception as e:  # noqa: BLE001 - slot Qt : une exception qui en sort ferme l'application
            QMessageBox.critical(
                self,
                "Erreur d'enregistrement",
                f"Impossible d'enregistrer le fichier : {e}",
            )

    def _on_load_clicked(self):
        path, _ = QFileDialog.getOpenFileName(
            self, "Charger un fichier CSV", "", "CSV (*.csv)"
        )
        if not path:
            return

        try:
            with open(path, "r", newline="", encoding="utf-8") as f:
                rows = list(csv.reader(f))

            # Ignore an optional header row.
            if rows and rows[0] and rows[0][0].strip().lower() == "name":
                rows = rows[1:]

            self.tcp_list_widget.clear()
            for row in rows:
                if len(row) != 7:
                    raise ValueError("Chaque ligne doit contenir un nom et 6 valeurs.")
                name = row[0]
                pose = [float(v) for v in row[1:]]
                self.tcp_added.emit(name, pose)
                self.tcp_list_widget.addItem(f"{name} : {[f'{v:.4f}' for v in pose]}")

            QMessageBox.information(
                self, "Chargement réussi", f"Liste des TCP chargée depuis {path}"
            )
        except Exception as e:  # noqa: BLE001 - slot Qt : une exception qui en sort ferme l'application
            QMessageBox.critical(
                self, "Erreur de chargement", f"Impossible de charger le fichier : {e}"
            )
