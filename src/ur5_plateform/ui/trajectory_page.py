"""Page Trajectory."""

from ..config import ACCELERATION
from ..qt_signal import Signal
from PyQt6.QtCore import Qt
from PyQt6.QtGui import QColor
from PyQt6.QtWidgets import QComboBox
from PyQt6.QtWidgets import QFileDialog
from PyQt6.QtWidgets import QFormLayout
from PyQt6.QtWidgets import QGroupBox
from PyQt6.QtWidgets import QLabel
from PyQt6.QtWidgets import QMessageBox
from PyQt6.QtWidgets import QPushButton
from PyQt6.QtWidgets import QTableWidget
from PyQt6.QtWidgets import QTableWidgetItem
from PyQt6.QtWidgets import QVBoxLayout
from PyQt6.QtWidgets import QWidget
from collections.abc import Iterable
import csv
import numpy as np


class SuiviTrajectoire(QWidget):
    action_requested = Signal(tuple)

    bouton_parcourir: QPushButton
    bouton_demarrer: QPushButton
    bouton_ajouter: QPushButton
    bouton_enregistrer: QPushButton
    label_fichier: QLabel
    rate_combo: QComboBox
    tableau_points: QTableWidget
    speed: float  # rad/s
    # Dernier état robot reçu ; None avant les premières données
    current_pose: list[float] | None
    current_joints: list[float] | None
    points_charges: list[list[float]]  # chargés d'un CSV ou ajoutés
    index: int  # prochain point à atteindre dans points_charges

    def __init__(self, parent: QWidget | None = None) -> None:
        # Stubs PyQt6 6.12 : parent annoté typing.Self au lieu de QWidget | None
        super().__init__(parent)  # pyrefly: ignore[bad-argument-type]
        self.current_pose = None
        self.current_joints = None
        self.points_charges = []
        self.index = 0
        root = QVBoxLayout(self)
        box = QGroupBox("Suivi de trajectoire cartésienne")
        box.setMinimumWidth(650)
        form = QFormLayout(box)

        self.bouton_parcourir = QPushButton("Ouvrir un fichier CSV")
        self.bouton_parcourir.setStyleSheet("padding: 8px; font-size: 12px;")
        self.bouton_parcourir.clicked.connect(self.ouvrir_explorateur)
        form.addWidget(self.bouton_parcourir)

        self.bouton_demarrer = QPushButton("Allez au point suivant")
        self.bouton_demarrer.setStyleSheet("padding: 8px; font-size: 12px;")
        self.bouton_demarrer.setEnabled(False)  # Désactivé par défaut
        self.bouton_demarrer.clicked.connect(self.lancer_robot)
        form.addWidget(self.bouton_demarrer)

        self.bouton_ajouter = QPushButton("Ajouter le point actuel")
        self.bouton_ajouter.setStyleSheet("padding: 8px; font-size: 12px;")
        self.bouton_ajouter.setEnabled(False)
        self.bouton_ajouter.clicked.connect(self.ajouter_point)
        form.addWidget(self.bouton_ajouter)

        self.bouton_enregistrer = QPushButton(
            "Enregistrer les points dans un fichier CSV"
        )
        self.bouton_enregistrer.setStyleSheet("padding: 8px; font-size: 12px;")
        self.bouton_enregistrer.clicked.connect(self.enregistrer_points_dans_csv)
        form.addWidget(self.bouton_enregistrer)

        # Label Fichier Sélectionné
        self.label_fichier = QLabel("Aucun fichier chargé")
        self.label_fichier.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self.label_fichier.setStyleSheet("color: gray; font-style: italic;")
        form.addWidget(self.label_fichier)

        # Sélecteur de fréquence
        rate_label = QLabel("vitesse de déplacement :")
        self.rate_combo = QComboBox()
        self.rate_combo.addItems(
            ["5 deg/s", "10 deg/s", "15 deg/s", "20 deg/s", "40 deg/s", "60 deg/s"]
        )
        self.rate_combo.setCurrentIndex(1)
        form.addWidget(rate_label)
        form.addWidget(self.rate_combo)
        button = QPushButton("Appliquer")
        button.clicked.connect(self._on_apply_rate)
        form.addWidget(button)

        # Tableau de visualisation des points
        self.tableau_points = QTableWidget()
        self.tableau_points.setColumnCount(6)
        self.tableau_points.setHorizontalHeaderLabels(
            ["X (m)", "Y (m)", "Z (m)", "Rx (rad)", "Ry (rad)", "Rz (rad)"]
        )
        header = self.tableau_points.horizontalHeader()
        assert header is not None  # toujours présent sur un QTableWidget
        header.setStretchLastSection(True)
        form.addWidget(self.tableau_points)

        root.addWidget(box, alignment=Qt.AlignmentFlag.AlignHCenter)
        self._on_apply_rate()

    def enregistrer_points_dans_csv(self) -> None:
        if not self.points_charges:
            QMessageBox.warning(
                self,
                "Aucun point à enregistrer",
                "Aucun point n'a été chargé ou ajouté pour l'enregistrement.",
            )
            return

        chemin_fichier, _ = QFileDialog.getSaveFileName(
            self,
            "Enregistrer les points dans un fichier CSV",
            "",
            "Fichiers CSV (*.csv);;Tous les fichiers (*)",
        )

        if not chemin_fichier:
            return

        try:
            with open(
                chemin_fichier, mode="w", newline="", encoding="utf-8"
            ) as fichier:
                writer = csv.writer(fichier)
                writer.writerow(["X", "Y", "Z", "Rx", "Ry", "Rz"])  # En-tête
                for point in self.points_charges:
                    writer.writerow(point)

            QMessageBox.information(
                self,
                "Enregistrement réussi",
                f"Les points ont été enregistrés dans le fichier : {chemin_fichier}",
            )
        except Exception as e:  # noqa: BLE001 - slot Qt : une exception qui en sort ferme l'application
            QMessageBox.critical(
                self,
                "Erreur d'enregistrement",
                f"Impossible d'enregistrer le fichier CSV :\n{e!s}",
            )

    def _on_apply_rate(self) -> None:
        vitesse_str = self.rate_combo.currentText()
        vitesse_deg_s = int(vitesse_str.split()[0])
        vitesse_rad_s = np.radians(vitesse_deg_s)
        self.speed = vitesse_rad_s

    def update_state(self, pose: Iterable[float], joints: Iterable[float]) -> None:
        self.current_pose = list(pose)
        self.current_joints = list(joints)

    def ajouter_point(self) -> None:

        if self.current_pose is None:
            QMessageBox.warning(
                self,
                "Erreur",
                "La pose actuelle du robot n'est pas disponible.",
            )
            return

        # Ajouter le point actuel à la liste
        self.points_charges.append(self.current_pose)

        # Mettre à jour le tableau Qt
        self.tableau_points.setRowCount(len(self.points_charges))
        for ligne_idx, point in enumerate(self.points_charges):
            for col_idx, valeur in enumerate(point):
                item = QTableWidgetItem(f"{valeur:.4f}")
                item.setTextAlignment(Qt.AlignmentFlag.AlignCenter)
                self.tableau_points.setItem(ligne_idx, col_idx, item)

    def ouvrir_explorateur(self) -> None:
        # Utilisation du QFileDialog natif de Qt
        chemin_fichier, _ = QFileDialog.getOpenFileName(
            self,
            "Sélectionnez le fichier de trajectoire CSV",
            "",
            "Fichiers CSV (*.csv);;Tous les fichiers (*)",
        )

        if not chemin_fichier:
            return

        nom_fichier = chemin_fichier.split("/")[-1]
        self.label_fichier.setText(f"Fichier : {nom_fichier}")
        self.points_charges = []  # Reset
        self.index = 0  # nouvelle trajectoire : reprend au premier point
        try:
            with open(chemin_fichier, mode="r", encoding="utf-8") as fichier:
                lecteur_csv = csv.reader(fichier)
                next(lecteur_csv, None)  # Ignorer l'en-tête (X, Y, Z...)

                for ligne in lecteur_csv:
                    if len(ligne) == 6:
                        self.points_charges.append([float(valeur) for valeur in ligne])

            if not self.points_charges:
                QMessageBox.warning(
                    self,
                    "Attention",
                    "Le fichier CSV ne contient aucune donnée valide.",
                )
                self.bouton_demarrer.setEnabled(False)
                return

            # Remplissage du tableau Qt (QTableWidget)
            self.tableau_points.setRowCount(len(self.points_charges))
            for ligne_idx, point in enumerate(self.points_charges):
                for col_idx, valeur in enumerate(point):
                    item = QTableWidgetItem(f"{valeur:.4f}")
                    item.setTextAlignment(Qt.AlignmentFlag.AlignCenter)
                    self.tableau_points.setItem(ligne_idx, col_idx, item)

        except Exception as e:  # noqa: BLE001 - slot Qt : une exception qui en sort ferme l'application
            QMessageBox.critical(
                self,
                "Erreur de lecture",
                f"Impossible de lire le fichier CSV :\n{e!s}",
            )
            self.bouton_demarrer.setEnabled(False)

    def lancer_robot(self) -> None:
        if not self.points_charges:
            QMessageBox.warning(
                self,
                "Aucun point",
                "Chargez un fichier CSV ou ajoutez des points avant de démarrer.",
            )
            return

        self.tableau_points.setRowCount(len(self.points_charges))
        point = self.points_charges[self.index]
        speed = self.speed
        if len(point) != 6:
            QMessageBox.critical(
                self,
                "Erreur de lecture",
                f"le point à la ligne {self.index + 1} ne contient pas 6 valeurs.",
            )
            return  # pose incomplète : rien n'est envoyé au robot

        # Colorer la ligne actuelle en orange
        self.colorer_ligne(self.index, "#FFE100F6")

        pose = [f"{valeur:.4f}" for valeur in point]
        pose = [float(x) for x in pose]
        self.action_requested.emit(("IKmoveJ", pose, speed, ACCELERATION))
        self.index = self.index + 1
        if self.index >= len(self.points_charges):
            QMessageBox.information(
                self, "Fin de trajectoire", "Tous les points ont été exécutés."
            )
            self.index = 0  # Reset pour la prochaine exécution
            for colonne in range(self.tableau_points.columnCount()):
                for ligne in range(self.tableau_points.rowCount()):
                    item = self.tableau_points.item(ligne, colonne)
                    if item is not None:
                        item.setBackground(QColor("white"))

    def colorer_ligne(self, ligne: int, couleur: str) -> None:
        for colonne in range(self.tableau_points.columnCount()):
            item = self.tableau_points.item(ligne, colonne)
            old_item = self.tableau_points.item(self.index - 1, colonne)
            if old_item is not None:
                old_item.setBackground(QColor("white"))
            if item is not None:
                item.setBackground(QColor(couleur))
