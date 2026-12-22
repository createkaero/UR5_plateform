"""Page Processing."""

from .. import config
from ..analyses import analyse_aero
from ..analyses import analyse_inertie
from ..analyses import analyse_loadcell
from ..qt_signal import Signal
from PyQt6.QtCore import QObject
from PyQt6.QtCore import QThread
from PyQt6.QtGui import QCloseEvent
from PyQt6.QtWidgets import QFileDialog
from PyQt6.QtWidgets import QFormLayout
from PyQt6.QtWidgets import QGroupBox
from PyQt6.QtWidgets import QHBoxLayout
from PyQt6.QtWidgets import QLabel
from PyQt6.QtWidgets import QLineEdit
from PyQt6.QtWidgets import QMessageBox
from PyQt6.QtWidgets import QPushButton
from PyQt6.QtWidgets import QTextEdit
from PyQt6.QtWidgets import QVBoxLayout
from PyQt6.QtWidgets import QWidget
from collections.abc import Callable
from pathlib import Path
import traceback

# (chemin_csv, dossier_sortie, V_VENT, RHO, S_REF, C_REF, B_REF) ; retour ignoré
FonctionAnalyse = Callable[[str, str, float, float, float, float, float], object]


class AnalyseThread(QThread):
    """Exécute une fonction de traitement dans un thread séparé."""

    termine = Signal(str)  # message de succès
    erreur = Signal(str)  # message d'erreur (traceback)

    fonction: FonctionAnalyse
    chemin_csv: str
    nom: str

    def __init__(
        self,
        fonction: FonctionAnalyse,
        chemin_csv: str,
        nom: str,
        parent: QObject | None = None,
    ) -> None:
        super().__init__(parent)
        self.fonction = fonction
        self.chemin_csv = chemin_csv
        self.nom = nom

    def run(self) -> None:
        try:
            dossier = str(Path(self.chemin_csv).parent)
            self.fonction(
                self.chemin_csv,
                dossier,
                config.V_VENT,
                config.RHO,
                config.S_REF,
                config.C_REF,
                config.B_REF,
            )
            self.termine.emit(
                f"{self.nom} terminée. Graphiques enregistrés dans : {dossier}"
            )
        except Exception:  # noqa: BLE001 - toute erreur d'analyse est affichée avec sa trace
            self.erreur.emit(traceback.format_exc())


class PageAnalyse(QWidget):
    thread_actif: AnalyseThread | None
    champ_fichier: QLineEdit
    bouton_parcourir: QPushButton
    champs_param: dict[str, QLineEdit]
    bouton_confirmer: QPushButton
    bouton_inertie: QPushButton
    bouton_aero: QPushButton
    bouton_loadcell: QPushButton
    journal: QTextEdit

    def __init__(self) -> None:
        super().__init__()
        self.setWindowTitle("Analyse de données")
        self.resize(600, 500)
        self.thread_actif = None

        # --- Sélection du fichier ---
        self.champ_fichier = QLineEdit()
        self.champ_fichier.setReadOnly(True)
        self.champ_fichier.setPlaceholderText("Aucun fichier CSV sélectionné")

        self.bouton_parcourir = QPushButton("Parcourir…")
        self.bouton_parcourir.clicked.connect(self.choisir_fichier)

        ligne_fichier = QHBoxLayout()
        ligne_fichier.addWidget(QLabel("Fichier CSV :"))
        ligne_fichier.addWidget(self.champ_fichier, stretch=1)
        ligne_fichier.addWidget(self.bouton_parcourir)

        # --- Paramètres (variables globales) ---
        self.champs_param = {
            "V_VENT": QLineEdit(str(config.V_VENT)),
            "RHO": QLineEdit(str(config.RHO)),
            "S_REF": QLineEdit(str(config.S_REF)),
            "C_REF": QLineEdit(str(config.C_REF)),
            "B_REF": QLineEdit(str(config.B_REF)),
        }
        libelles = {
            "V_VENT": "Vitesse du vent V_VENT (m/s)",
            "RHO": "Masse volumique RHO (kg/m³)",
            "S_REF": "Surface alaire S_REF (m²)",
            "C_REF": "Corde moyenne C_REF (m)",
            "B_REF": "Envergure B_REF (m)",
        }
        form = QFormLayout()
        for nom, champ in self.champs_param.items():
            form.addRow(libelles[nom], champ)

        self.bouton_confirmer = QPushButton("Confirmer")
        self.bouton_confirmer.clicked.connect(self.confirmer_parametres)

        boite_param = QGroupBox("Paramètres soufflerie et avion")
        layout_param = QVBoxLayout(boite_param)
        layout_param.addLayout(form)
        layout_param.addWidget(self.bouton_confirmer)

        # --- Boutons d'analyse ---
        self.bouton_inertie = QPushButton("Analyse d'inertie")
        self.bouton_inertie.clicked.connect(
            lambda: self.lancer_analyse(analyse_inertie, "Analyse d'inertie")
        )

        self.bouton_aero = QPushButton("Mesures aérodynamiques")
        self.bouton_aero.clicked.connect(
            lambda: self.lancer_analyse(analyse_aero, "Analyse aérodynamique")
        )

        self.bouton_loadcell = QPushButton("Mesures loadcell")
        self.bouton_loadcell.clicked.connect(
            lambda: self.lancer_analyse(analyse_loadcell, "Analyse mesure loadcell")
        )

        ligne_boutons = QHBoxLayout()
        ligne_boutons.addWidget(self.bouton_inertie)
        ligne_boutons.addWidget(self.bouton_aero)
        ligne_boutons.addWidget(self.bouton_loadcell)

        # --- Journal ---
        self.journal = QTextEdit()
        self.journal.setReadOnly(True)

        # --- Layout principal ---
        layout = QVBoxLayout(self)
        layout.addLayout(ligne_fichier)
        layout.addWidget(boite_param)
        layout.addLayout(ligne_boutons)
        layout.addWidget(QLabel("Journal :"))
        layout.addWidget(self.journal)

        self.maj_etat_boutons()

    # ------------------------------------------------------------------
    def confirmer_parametres(self) -> None:
        """Valide les champs puis met à jour les variables globales du fichier."""

        valeurs: dict[str, float] = {}
        for nom, champ in self.champs_param.items():
            texte = champ.text().strip().replace(",", ".")  # accepte la virgule
            try:
                valeur = float(texte)
            except ValueError:
                QMessageBox.warning(
                    self,
                    "Valeur invalide",
                    f"« {champ.text()} » n'est pas un nombre valide pour {nom}.",
                )
                return
            if valeur <= 0:
                QMessageBox.warning(
                    self, "Valeur invalide", f"{nom} doit être strictement positif."
                )
                return
            valeurs[nom] = valeur

        # Tout est valide : on applique aux globales
        config.V_VENT = valeurs["V_VENT"]
        config.RHO = valeurs["RHO"]
        config.S_REF = valeurs["S_REF"]
        config.C_REF = valeurs["C_REF"]
        config.B_REF = valeurs["B_REF"]

        self.journal.append(
            "Paramètres mis à jour : "
            + ", ".join(f"{k} = {v}" for k, v in valeurs.items())
        )

    def choisir_fichier(self) -> None:
        chemin, _ = QFileDialog.getOpenFileName(
            self,
            "Choisir un fichier CSV",
            "",
            "Fichiers CSV (*.csv);;Tous les fichiers (*)",
        )
        if chemin:
            self.champ_fichier.setText(chemin)
            self.journal.append(f"Fichier sélectionné : {chemin}")
            self.maj_etat_boutons()

    def maj_etat_boutons(self) -> None:
        """Active les boutons seulement si un fichier est choisi et qu'aucun calcul n'est en cours."""
        libre = self.thread_actif is None
        pret = bool(self.champ_fichier.text()) and libre
        self.bouton_inertie.setEnabled(pret)
        self.bouton_aero.setEnabled(pret)
        self.bouton_loadcell.setEnabled(pret)
        self.bouton_parcourir.setEnabled(libre)
        self.bouton_confirmer.setEnabled(libre)  # pas de changement pendant un calcul

    def lancer_analyse(self, fonction: FonctionAnalyse, nom: str) -> None:
        chemin = self.champ_fichier.text()
        if not chemin or not Path(chemin).is_file():
            QMessageBox.warning(
                self, "Fichier manquant", "Choisis d'abord un fichier CSV valide."
            )
            return

        self.journal.append(f"{nom} en cours…")
        self.thread_actif = AnalyseThread(fonction, chemin, nom, self)
        self.thread_actif.termine.connect(self.sur_succes)
        self.thread_actif.erreur.connect(self.sur_erreur)
        self.thread_actif.finished.connect(self.sur_fin_thread)
        self.thread_actif.start()
        self.maj_etat_boutons()

    def sur_succes(self, message: str) -> None:
        self.journal.append(message)

    def sur_erreur(self, trace: str) -> None:
        self.journal.append(f"Erreur :\n{trace}")
        QMessageBox.critical(self, "Erreur", "Le traitement a échoué. Voir le journal.")

    def sur_fin_thread(self) -> None:
        if self.thread_actif is not None:
            self.thread_actif.deleteLater()
        self.thread_actif = None
        self.maj_etat_boutons()

    # Stubs PyQt6 : l'événement est annoté QCloseEvent | None (jamais None en pratique)
    def closeEvent(self, event: QCloseEvent | None) -> None:
        # Évite de fermer la fenêtre pendant qu'un thread tourne
        if self.thread_actif is not None and self.thread_actif.isRunning():
            self.thread_actif.wait()
        assert event is not None  # Qt passe toujours l'événement
        event.accept()
