"""Fenêtre principale : relie les pages et les threads."""

from .. import config
from ..compensation import CalibrationResult
from ..compensation import CalibrationSettings
from ..compensation import CompensationConfig
from ..config import DECCELERATION
from ..config import JOINT_LIMITS_RAD
from ..loadcell import LoadcellWorker
from ..loadcell_processing import CsvRecorder
from ..loadcell_processing import WrenchState
from ..loadcell_processing import drain
from ..robot_state import IDLE_STATE
from ..robot_state import RobotState
from ..robot_workers import ActionWorker
from ..robot_workers import ConnectWorker
from ..robot_workers import RTDEReceiveWorker
from ..sequences import AeroMesure
from ..sequences import InertiaMesure
from ..sequences import LoadcellTare
from ..sequences import RobotSequence
from .analyse_page import PageAnalyse
from .calibration_dialog import CalibrationParametersDialog
from .connection_page import ConnectionPage
from .header import HeaderBar
from .jog_page import JogPage
from .loadcell_page import LoadcellPage
from .teach_tcp_page import TeachTCPPage
from .trajectory_page import SuiviTrajectoire
from PyQt6.QtCore import QTimer
from PyQt6.QtGui import QCloseEvent
from PyQt6.QtWidgets import QInputDialog
from PyQt6.QtWidgets import QMainWindow
from PyQt6.QtWidgets import QMessageBox
from PyQt6.QtWidgets import QStatusBar
from PyQt6.QtWidgets import QTabWidget
from PyQt6.QtWidgets import QVBoxLayout
from PyQt6.QtWidgets import QWidget
from collections.abc import Generator
from collections.abc import Sequence
from contextlib import contextmanager
from scipy.spatial.transform import Rotation as R
from typing import Any
import dataclasses
import numpy as np
import threading

# Onglets des pages : plats, l'onglet actif souligné. Limité aux onglets de la
# fenêtre (#pages, enfant direct) : la page Jog a ses propres onglets.
PAGE_TABS_STYLE = """
QTabWidget#pages::pane { border: none; border-top: 1px solid #d0d0d0; }
QTabWidget#pages::tab-bar { left: 8px; }
QTabWidget#pages > QTabBar::tab {
    background: transparent; border: none;
    padding: 8px 18px; margin-right: 2px;
    color: #555; font-size: 13px;
}
QTabWidget#pages > QTabBar::tab:hover { color: #111; background: #eceff1; }
QTabWidget#pages > QTabBar::tab:selected {
    color: #1565c0; border-bottom: 3px solid #1e88e5; font-weight: bold;
}
QTabWidget#pages > QTabBar::tab:disabled { color: #b0b0b0; }
"""


class RobotBusy(Exception):
    """rtde_lock pris trop longtemps par un autre thread (commande en cours)."""


class RobotNotConnected(RobotBusy):
    """Plus d'interface de contrôle (déconnecté) : la commande est refusée."""


# --- FENÊTRE PRINCIPALE ---


class MainWindow(QMainWindow):
    # Graphe loadcell redessiné un tick sur deux (80 ms, 12.5 Hz comme la
    # version d'origine) : un rafraîchissement du graphe maximisé coûte ~25 ms
    # sur le PC du labo. Valeurs affichées et état du robot restent à 25 Hz.
    PLOT_EVERY_N_TICKS = 2
    # Onglets, dans l'ordre d'affichage
    PAGES = ("Connexion", "Jog", "Loadcell", "Teach TCP", "Trajectory", "Processing")

    _ui_ticks: int
    # RTDEControlInterface (ur_rtde, sans stubs), None hors connexion
    rtde_c: Any | None
    robot_ip: str
    connect_worker: ConnectWorker | None
    receive_worker: RTDEReceiveWorker | None
    action_worker: ActionWorker | None
    # (nom, pose TCP) : liste venue de TeachTCPPage, ndarray pour le centre de masse
    tcp_list: list[tuple[str, Sequence[float] | np.ndarray]]
    connection_lost: bool
    _sequences_watched: set[RobotSequence]
    health_timer: QTimer
    rtde_lock: threading.Lock
    loadcell_worker: LoadcellWorker | None
    recording: bool
    compensation: CompensationConfig
    calibration_a_vide_faite: bool
    header: HeaderBar
    tabs: QTabWidget
    connection_page: ConnectionPage
    jog_page: JogPage
    loadcell_page: LoadcellPage
    teach_page: TeachTCPPage
    suivi_trajectoire: SuiviTrajectoire
    Analyse: PageAnalyse
    status_bar: QStatusBar
    ui_timer: QTimer
    # Séquences : créées à la première demande
    calib: LoadcellTare
    vitesse_cible: float
    acceleration_cible: float
    inertia: InertiaMesure
    type: int  # axe de la mesure aéro : 1 tangage, 2 roulis, 3 lacet
    aero: AeroMesure

    def __init__(self) -> None:
        super().__init__()
        self._ui_ticks = 0
        self.setWindowTitle("Contrôle UR5")

        # --- VARIABLES ROBOT ---
        self.rtde_c = None
        self.robot_ip = ""
        self.connect_worker = None
        self.receive_worker = None
        self.action_worker = None
        self.tcp_list = []
        self.connection_lost = False
        # Séquences dont le signal failed est déjà branché, voir _start_sequence
        self._sequences_watched = set()

        # Vérification légère de l'état de connexion
        self.health_timer = QTimer(self)
        self.health_timer.setInterval(200)
        self.health_timer.timeout.connect(self._check_connection_health)

        self.rtde_lock = threading.Lock()

        # --- VARIABLES LOAD CELL ---
        self.loadcell_worker = None
        self.recording = False  # le fichier lui-même appartient au thread loadcell
        # Calibration, décalages et activation de la compensation de la loadcell.
        # Immuable : remplacée en bloc (_update_compensation) et transmise au worker.
        self.compensation = CompensationConfig()
        self.calibration_a_vide_faite = False

        # --- LAYOUT ---
        central = QWidget()
        self.setCentralWidget(central)
        root = QVBoxLayout(central)
        root.setContentsMargins(0, 0, 0, 0)
        root.setSpacing(0)

        # --- HEADER ---
        self.header = HeaderBar()
        self.header.reconnect_requested.connect(self._on_reconnect_requested)
        root.addWidget(self.header)

        # --- PAGES (un onglet chacune) ---

        self.connection_page = ConnectionPage()
        self.jog_page = JogPage()
        self.loadcell_page = LoadcellPage()
        self.teach_page = TeachTCPPage()
        self.suivi_trajectoire = SuiviTrajectoire()
        self.Analyse = PageAnalyse()

        self.tabs = QTabWidget()
        self.tabs.setObjectName("pages")
        self.tabs.setStyleSheet(PAGE_TABS_STYLE)
        for name, page in zip(
            self.PAGES,
            [
                self.connection_page,
                self.jog_page,
                self.loadcell_page,
                self.teach_page,
                self.suivi_trajectoire,
                self.Analyse,
            ],
        ):
            self.tabs.addTab(page, name)
        self.tabs.currentChanged.connect(
            lambda index: self.header.set_title(self.tabs.tabText(index))
        )
        root.addWidget(self.tabs)
        self.status_bar = QStatusBar()
        self.setStatusBar(self.status_bar)

        # --- RAFRAÎCHISSEMENT DE L'AFFICHAGE ---
        # Un seul timer pour tout l'affichage (robot et loadcell) : son coût
        # dépend de ce qui est affiché, pas du débit des données.
        self.ui_timer = QTimer(self)
        self.ui_timer.setInterval(40)  # 25 Hz
        self.ui_timer.timeout.connect(self._on_ui_tick)
        self.ui_timer.start()

        # --- SIGNALS ---

        self.connection_page.connect_requested.connect(self._on_connect_requested)
        self.jog_page.action_requested.connect(self._on_action_requested)
        self.jog_page.freehand_toggled.connect(self._on_freehand_toggled)
        self.jog_page.tcp_selected.connect(self._on_tcp_selected)
        self.jog_page.capture_requested.connect(self._on_capture_requested)
        self.teach_page.tcp_added.connect(self._on_tcp_added)
        self.loadcell_page.connect_requested.connect(
            self._on_loadcell_connect_requested
        )
        self.loadcell_page.record_toggled.connect(self._on_loadcell_record_toggled)
        self.loadcell_page.refresh_requested.connect(
            self._on_loadcell_refresh_requested
        )
        self.loadcell_page.tare_requested.connect(self._on_inertia_requested)
        self.loadcell_page.tangage_requested.connect(self._on_tangage_requested)
        self.loadcell_page.roulis_requested.connect(self._on_roulis_requested)
        self.loadcell_page.Yaw_requested.connect(self._on_Yaw_requested)
        self.loadcell_page.calibration_request.connect(self._on_calibration_requested)
        self.loadcell_page.calibration_parameters_requested.connect(
            self._on_calibration_parameters_requested
        )
        self.suivi_trajectoire.action_requested.connect(self._on_action_requested)

        self._go_to_page("Connexion")

    # --- NAVIGATION ---

    def _go_to_page(self, name: str) -> None:
        self.tabs.setCurrentIndex(self.PAGES.index(name))
        self.header.set_title(name)  # currentChanged n'est pas émis si déjà affichée

    # --- CONNEXION ROBOT ---

    def _on_connect_requested(self, ip: str) -> None:
        self.robot_ip = ip
        self.connection_page.set_connecting(True)
        self.connection_page.set_status(f"Connexion à {ip}...")

        if self.connect_worker and self.connect_worker.isRunning():
            self.connect_worker.stop()

        if self.receive_worker and self.receive_worker.isRunning():
            self.receive_worker.stop()

        self.connect_worker = ConnectWorker(ip, self.rtde_lock)
        self.connect_worker.connected_ok.connect(self._on_connected_ok)
        self.connect_worker.connection_failed.connect(self._on_connection_failed)
        self.connect_worker.connection_lost.connect(self._on_connection_lost)
        self.connect_worker.start()

    def _on_connected_ok(self, rtde_c: Any) -> None:
        self.rtde_c = rtde_c
        self.header.set_connected(True, self.robot_ip)
        self.connection_page.set_connecting(False)
        self.connection_page.set_status("Connecté.")
        self.connection_lost = False
        self._set_robot_ui_locked(False)
        # le mode freehand ne peut pas être resté actif après une coupure
        self.jog_page.freehand_active = False
        self.jog_page.freehand_btn.setChecked(False)
        self.jog_page.freehand_btn.setText("Activer le mode freehand")
        # --- DÉMARRAGE DU THREAD DE LECTURE RTDE ---

        if self.receive_worker and self.receive_worker.isRunning():
            self.receive_worker.stop()
        self.receive_worker = RTDEReceiveWorker(self.robot_ip)
        self.receive_worker.connection_lost.connect(self._on_connection_lost)
        self.receive_worker.connection_failed.connect(self._on_connection_failed)
        self.receive_worker.start()
        self.health_timer.start()
        self._go_to_page("Jog")

    def _robot_state(self) -> RobotState:
        """Dernier état publié par le thread de réception (zéros avant les données)."""
        worker = self.receive_worker
        latest = worker.latest if worker is not None else None
        return latest if latest is not None else IDLE_STATE

    def _on_ui_tick(self) -> None:
        # Pas IDLE_STATE : avant le premier paquet, les pages gardent une pose
        # inconnue (None) plutôt qu'une pose nulle qu'elles prendraient pour réelle.
        worker = self.receive_worker
        state = worker.latest if worker is not None else None
        if state is not None:
            if self.tabs.currentWidget() == self.jog_page:
                self.jog_page.update_state(state.pose, state.joints)
            if self.tabs.currentWidget() == self.suivi_trajectoire:
                self.suivi_trajectoire.update_state(state.pose, state.joints)
        # Tous les échantillons reçus depuis le dernier tick (~40 à 1 kHz)
        self._ui_ticks += 1
        worker = self.loadcell_worker
        batch = drain(worker.display_queue) if worker is not None else None
        if batch is not None:
            self.loadcell_page.update_samples(
                *batch,
                draw=self.tabs.currentWidget() == self.loadcell_page,
                plot=self._ui_ticks % self.PLOT_EVERY_N_TICKS == 0,
            )

    def _on_connection_failed(self, message: str) -> None:
        self.connection_page.set_connecting(False)
        self.connection_page.set_status("Échec de connexion.")
        if self.connection_lost:
            self.header.set_connection_lost(self.robot_ip)
        else:
            self.header.set_connected(False)
        QMessageBox.critical(self, "Connexion", message)

    def _on_connection_lost(self, message: str = "") -> None:
        self._handle_connection_lost(message)

    # --- LOAD CELL ---

    def _on_loadcell_connect_requested(self, host: str, port: int) -> None:
        if not host or not port:
            QMessageBox.warning(self, "Loadcell", "Host et port requis.")
            return

        self._stop_recording_ui()  # le fichier se ferme avec l'ancien worker
        if self.loadcell_worker and self.loadcell_worker.isRunning():
            self.loadcell_worker.stop_polling()
        self.loadcell_page.set_connecting(True)
        self.loadcell_page.clear_history()
        self.loadcell_worker = LoadcellWorker(
            host, port, robot_state=self._robot_state, compensation=self.compensation
        )
        self.loadcell_worker.connected_ok.connect(self._on_loadcell_connected_ok)
        self.loadcell_worker.connection_failed.connect(
            self._on_loadcell_connection_failed
        )

        self.loadcell_worker.start()

    def _latest_wrench_state(self) -> WrenchState | None:
        """Dernier WrenchState publié par le thread loadcell, None sans données.

        Aussi la source wrench_state de la calibration, appelée depuis son
        thread : simples lectures d'attributs.
        """
        worker = self.loadcell_worker
        return worker.latest if worker is not None else None

    def _update_compensation(self, **changes: Any) -> None:
        """Remplace la configuration de compensation en bloc, ici et dans le worker."""
        self.compensation = dataclasses.replace(self.compensation, **changes)
        if self.loadcell_worker is not None:
            self.loadcell_worker.compensation = self.compensation

    def _on_loadcell_connected_ok(self) -> None:
        self.loadcell_page.set_connected(True)
        self.status_bar.showMessage("Loadcell connectée")

    def _on_loadcell_connection_failed(self, message: str) -> None:
        self._stop_recording_ui()  # le worker a déjà fermé le fichier
        self.loadcell_page.set_connecting(False)
        self.loadcell_page.set_connected(False)
        self.status_bar.showMessage("Loadcell déconnectée")
        QMessageBox.warning(self, "Loadcell", message)

    def _on_loadcell_calibrated(self) -> None:
        payload = self.compensation.payload
        assert payload is not None  # appelée juste après la passe avec l'objet
        r_2 = payload.r
        self._update_compensation(
            cog=np.asarray(r_2, float).copy()
        )  # repère loadcell, en m
        QMessageBox.warning(self, "LoadCell", "Calibration à terminée avec succès!!!")
        self.loadcell_page.calibration_done(True)
        R_lc_to_tcp = self.compensation.R_lc_to_tcp
        centre_masse_objet = R_lc_to_tcp @ r_2
        centre_masse_objet[2] += 0.037  # 37 mm en mètres
        centre_masse_objet = np.concatenate([centre_masse_objet, [0, 0, 0]])
        centre_masse_objet_mm = centre_masse_objet * 1000
        QMessageBox.warning(
            self,
            "LoadCell",
            f"Le centre de masse calculé est : X = {centre_masse_objet_mm[0]} Y = {centre_masse_objet_mm[1]} Z = {centre_masse_objet_mm[2]},",
        )
        self._on_tcp_added("centre masse objet", centre_masse_objet)
        self._on_tcp_selected(centre_masse_objet)
        # Ancienne « tare » : sa seule fonction était d'activer la compensation
        self._update_compensation(active=True)
        self.status_bar.showMessage("Compensation de la loadcell activée")

    def _on_loadcell_refresh_requested(
        self, STEP: float, START: int, STOP: int
    ) -> None:

        config.AERO_STEP = STEP
        config.AERO_START = START
        config.AERO_STOP = STOP

    def rotation_entre_tcp(
        self, tcp1: Sequence[float] | np.ndarray, tcp2: Sequence[float] | np.ndarray
    ) -> np.ndarray:

        R1 = R.from_rotvec(tcp1)
        R2 = R.from_rotvec(tcp2)

        R_relative = R2.inv() * R1

        return R_relative.as_matrix()

    # --- SÉQUENCES ---

    def _latest_robot_state(self) -> RobotState | None:
        """Source robot_state des séquences : dernier RobotState, None sans données.

        Appelée depuis le thread de la séquence : simples lectures d'attributs.
        """
        worker = self.receive_worker
        return worker.latest if worker is not None else None

    def _start_sequence(
        self, seq: AeroMesure | InertiaMesure | LoadcellTare, *, loadcell: bool = False
    ) -> bool:
        """Vérifie les préconditions puis démarre la séquence (False si refusée).

        Les séquences lisent l'état robot / loadcell elles-mêmes via les
        sources données à leur construction : rien ne s'exécute sur le
        thread GUI pour elles pendant qu'elles tournent.
        """
        if self.receive_worker is None or (loadcell and self.loadcell_worker is None):
            # Sans données, la séquence ferait bouger le robot pour rien
            QMessageBox.warning(
                self, "Séquence", "Robot ou loadcell non connecté : séquence annulée."
            )
            return False
        if self.jog_page.freehand_active:
            # isSteady() est toujours faux en mode freehand : la séquence ne
            # verrait jamais la fin d'un mouvement
            QMessageBox.warning(
                self,
                "Séquence",
                "Désactivez le mode freehand avant de lancer une séquence.",
            )
            return False
        if seq not in self._sequences_watched:  # la calibration redémarre le même objet
            seq.failed.connect(self._on_sequence_failed)
            self._sequences_watched.add(seq)
        seq.start()
        return True

    def _on_sequence_failed(self, message: str) -> None:
        QMessageBox.warning(self, "Séquence", message)

    def _on_calibration_requested(self) -> None:
        calib = getattr(self, "calib", None)
        if calib is not None and calib.isRunning():
            return
        QMessageBox.warning(
            self, "LoadCell", "Démarrage de la calibration. Le robot va bouger!"
        )
        self.calibration_a_vide_faite = False
        self.calib = LoadcellTare(
            self.rtde_c,
            self.rtde_lock,
            robot_state=self._latest_robot_state,
            wrench_state=self._latest_wrench_state,
            parent=self,
        )
        self.calib.Calibration_Data.connect(self._on_calibration_data)
        self._start_sequence(self.calib, loadcell=True)

    def _on_calibration_parameters_requested(self) -> None:
        R_bt = R.from_rotvec(self._robot_state().pose[3:6]).as_matrix()
        dlg = CalibrationParametersDialog(
            self.compensation.settings,
            self.compensation.cog,
            R_base_from_lc=R_bt @ self.compensation.R_lc_to_tcp,
            parent=self,
        )
        dlg.settings_applied.connect(self._set_calib_settings)
        dlg.exec()

    def _set_calib_settings(self, settings: CalibrationSettings) -> None:
        self._update_compensation(settings=settings)

    def _on_inertia_requested(self) -> None:
        QMessageBox.warning(
            self, "LoadCell", "Démarrage de la séquence de mesure d'inertie"
        )
        vitesse, ok = QInputDialog.getDouble(
            self,
            "Vitesse cible",
            "Entrez la vitesse cible (rad/s) :",
            1,  # Valeur par défaut
            0.1,  # Valeur minimale
            3.0,  # Valeur maximale
            2,  # Nombre de décimales
        )
        if not ok:
            return
        acceleration, ok = QInputDialog.getDouble(
            self,
            "Accélération cible",
            "Entrez l'accélération' cible (rad/s2) :",
            1,  # Valeur par défaut
            0.1,  # Valeur minimale
            3.0,  # Valeur maximale
            2,  # Nombre de décimales
        )
        if not ok:
            return
        self.vitesse_cible = vitesse
        self.acceleration_cible = acceleration

        QMessageBox.warning(self, "LoadCell", "Le robot va bouger à haut vitesse!!!")

        self.inertia = InertiaMesure(
            self.rtde_c,
            self.rtde_lock,
            self.vitesse_cible,
            self.acceleration_cible,
            robot_state=self._latest_robot_state,
            parent=self,
        )
        self.inertia.inertia_done.connect(self._on_inertia_done)
        self._start_sequence(self.inertia)

    def _on_inertia_done(self) -> None:
        QMessageBox.warning(self, "LoadCell", "Fin de la séquence de mesure d'inertie")

    def _on_tangage_requested(self) -> None:
        QMessageBox.warning(
            self,
            "LoadCell",
            "Démarrage de la séquence de mesure aérodynamique entre +-20 deg de tangage selon le step spécifié",
        )
        QMessageBox.warning(self, "LoadCell", "Le robot va bouger!!!!")
        self.type = 1
        self.aero = AeroMesure(
            self.type,
            self.rtde_c,
            self.rtde_lock,
            robot_state=self._latest_robot_state,
            parent=self,
        )
        self.aero.Mesure_aero_done.connect(self._Mesure_Aero_Done)
        self._start_sequence(self.aero)

    def _on_roulis_requested(self) -> None:
        QMessageBox.warning(
            self,
            "LoadCell",
            "Démarrage de la séquence de mesure aérodynamique entre +-20 deg de roulis selon le step spécifié",
        )
        QMessageBox.warning(self, "LoadCell", "Le robot va bouger!!!!")
        self.type = 2
        self.aero = AeroMesure(
            self.type,
            self.rtde_c,
            self.rtde_lock,
            robot_state=self._latest_robot_state,
            parent=self,
        )
        self.aero.Mesure_aero_done.connect(self._Mesure_Aero_Done)
        self._start_sequence(self.aero)

    def _on_Yaw_requested(self) -> None:
        QMessageBox.warning(
            self,
            "LoadCell",
            "Démarrage de la séquence de mesure aérodynamique entre +-20 deg de lacet selon le step spécifié",
        )
        QMessageBox.warning(self, "LoadCell", "Le robot va bouger!!!!")
        self.type = 3
        self.aero = AeroMesure(
            self.type,
            self.rtde_c,
            self.rtde_lock,
            robot_state=self._latest_robot_state,
            parent=self,
        )
        self.aero.Mesure_aero_done.connect(self._Mesure_Aero_Done)
        self._start_sequence(self.aero)

    def _Mesure_Aero_Done(self) -> None:
        QMessageBox.warning(
            self,
            "LoadCell",
            "Fin de la mesure",
        )

    def _on_calibration_data(self, result: CalibrationResult) -> None:
        if not self.calibration_a_vide_faite:
            # Nouvelle calibration : la compensation précédente mélangerait
            # l'ancien objet et la nouvelle passe à vide ; elle reprend à la fin.
            self._update_compensation(
                R_lc_to_tcp=result.R_lc_to_tcp,
                empty=result.model,
                payload=None,
                active=False,
            )
            self.calibration_a_vide_faite = True
            QMessageBox.warning(
                self,
                "LoadCell",
                "Calibration à vide terminée. Ajoutez l'objet, puis OK.",
            )
            QMessageBox.warning(self, "LoadCell", "Attention, le robot va bouger")
            self.calib.wait()
            self.calib.second_pass = True
            self._start_sequence(self.calib, loadcell=True)
        else:
            self._update_compensation(payload=result.model)
            self._on_loadcell_calibrated()

    def _on_loadcell_record_toggled(self, enabled: bool, path: str) -> None:
        """Le fichier est ouvert ici (erreur affichée tout de suite), puis écrit
        et fermé par le thread loadcell."""
        worker = self.loadcell_worker
        if enabled:
            try:
                recorder = CsvRecorder.open(path)
            except OSError as e:
                QMessageBox.warning(
                    self, "Enregistrement CSV", f"Impossible d'ouvrir le fichier : {e}"
                )
                self._reset_record_button()
                return
            if worker is None or not worker.start_recording(recorder):
                recorder.close()
                QMessageBox.warning(
                    self, "Enregistrement CSV", "Loadcell non connectée."
                )
                self._reset_record_button()
                return
            self.recording = True

        else:
            if self.recording and worker is not None:
                worker.stop_recording()
            self.recording = False

    def _stop_recording_ui(self) -> None:
        """Arrête l'enregistrement en cours en remettant la page dans son état."""
        if self.recording:
            self._reset_record_button()

    def _reset_record_button(self) -> None:
        # setChecked n'émet pas clicked : la page doit aussi remettre son texte
        self.loadcell_page.record_btn.setChecked(False)
        self.loadcell_page._on_record_toggled(False)

    # --- ACCÈS À rtde_c DEPUIS LE THREAD GUI ---

    # Attente maximale du verrou pour une action de l'utilisateur. Les autres
    # threads ne le gardent que le temps d'un appel (mouvements asynchrones,
    # attentes hors verrou) : au-delà, quelque chose est bloqué.
    RTDE_LOCK_TIMEOUT_S = 1.0

    @contextmanager
    def _rtde_locked(self, timeout_s: float | None = None) -> Generator[Any]:
        """rtde_c sous rtde_lock (RTDEControlInterface n'est pas thread-safe),
        sans jamais figer l'interface plus de timeout_s (RTDE_LOCK_TIMEOUT_S par
        défaut). Lève RobotBusy, ou RobotNotConnected sans interface."""
        if timeout_s is None:
            timeout_s = self.RTDE_LOCK_TIMEOUT_S
        if not self.rtde_lock.acquire(timeout=timeout_s):
            raise RobotBusy("Robot occupé par une autre commande : réessayez.")
        try:
            # Relu sous le verrou : la déconnexion le remet à None
            rtde_c = self.rtde_c
            if rtde_c is None:
                raise RobotNotConnected("Robot non connecté.")
            yield rtde_c
        finally:
            self.rtde_lock.release()

    # --- SURVEILLANCE CONNEXION ---

    def _check_connection_health(self) -> bool:
        if self.rtde_c is None:
            return True
        try:
            # Sans attendre : si le verrou est pris, on vérifiera au prochain tick
            with self._rtde_locked(timeout_s=0) as rtde_c:
                connected, program_running = self._read_connection_health(rtde_c)
        except RobotBusy:
            return True

        if not connected or not program_running:
            self.jog_page._active_velocity = None
            self._handle_connection_lost()
            return False

        return True

    @staticmethod
    def _read_connection_health(rtde_c: Any) -> tuple[bool, bool]:
        # Dans le doute, la connexion est supposée bonne (comportement
        # d'origine) : seule une réponse explicite la déclare perdue.
        try:
            connected = rtde_c.isConnected()
        except Exception:  # noqa: BLE001 - voir ci-dessus
            connected = True
        try:
            program_running = bool(rtde_c.getRobotStatus() & 0b0010)
        except Exception:  # noqa: BLE001 - voir ci-dessus
            try:
                program_running = rtde_c.isProgramRunning()
            except Exception:  # noqa: BLE001 - voir ci-dessus
                program_running = True
        return connected, program_running

    # --- SÉCURITÉ JOINTS ---

    def _check_velocity_safety(self, joints: Sequence[float]) -> None:
        # N'est appelée nulle part : son appel était déjà commenté avant le
        # refactor du threading. À rebrancher sur le timer d'affichage si on
        # veut couper la vitesse près des butées articulaires.
        if (
            self.jog_page.control_mode != "velocity"
            or self.jog_page._active_velocity is None
        ):
            return

        for angle, (lo, hi) in zip(joints, JOINT_LIMITS_RAD):
            span = hi - lo
            ratio = (angle - lo) / span if span > 0 else 0.5
            if ratio < 0.02 or ratio > 0.98:
                self.jog_page._active_velocity = None
                if self.rtde_c:
                    rtde_c = self.rtde_c
                    self.action_worker = ActionWorker(
                        rtde_c.speedStop, rtde_c, self.rtde_lock
                    )
                    self.action_worker.start()

                self.status_bar.showMessage(
                    "Vitesse coupée automatiquement : limite de joint approchée"
                )
                break

    def _handle_connection_lost(self, reason: str = "") -> None:
        if self.connection_lost:  # évite les appels multiples (receive, health, action)
            return
        self.connection_lost = True
        self.health_timer.stop()

        # 1) Arrêter les séquences en cours (aéro, inertie, calibration)
        for name in ("aero", "inertia", "calib"):
            t = getattr(self, name, None)
            if t is not None and t.isRunning():
                t.requestInterruption()
                t.wait(2000)

        # 2) Arrêter l'enregistrement CSV en cours
        self._stop_recording_ui()

        # 3) Arrêter les workers RTDE et fermer l'interface de contrôle
        if self.connect_worker and self.connect_worker.isRunning():
            self.connect_worker.stop()
        if self.receive_worker and self.receive_worker.isRunning():
            self.receive_worker.stop()
        if self.rtde_c is not None:
            try:
                with self._rtde_locked(timeout_s=2.0) as rtde_c:
                    rtde_c.disconnect()
            except Exception as e:  # noqa: BLE001 - RobotBusy compris : on abandonne l'interface
                print(f"Déconnexion impossible : {e}")
            self.rtde_c = None  # _on_action_requested ignore alors toute commande

        # 4) Verrouiller l'UI et forcer le retour à la page Connexion
        self._set_robot_ui_locked(True)
        self.header.set_connection_lost(self.robot_ip)
        self.connection_page.set_connecting(False)
        self.connection_page.set_status(
            "Connexion perdue. Relance External Control sur le pendant, "
            "puis clique sur « Se connecter »."
        )
        self.status_bar.showMessage("Connexion perdue — reconnexion requise")
        self._go_to_page("Connexion")
        QMessageBox.warning(
            self,
            "Connexion perdue",
            "La connexion avec le robot est perdue.\n"
            "Tu dois te reconnecter pour continuer.",
        )

    def _set_robot_ui_locked(self, locked: bool) -> None:
        for index, name in enumerate(self.PAGES):
            if name != "Connexion":
                self.tabs.setTabEnabled(index, not locked)
        self.jog_page.set_controls_enabled(not locked)
        self.suivi_trajectoire.bouton_demarrer.setEnabled(not locked)
        self.suivi_trajectoire.bouton_ajouter.setEnabled(not locked)
        self.loadcell_page.setEnabled(not locked)

    # --- RECONNEXION ---

    def _on_reconnect_requested(self) -> None:
        if self.robot_ip:
            self._on_connect_requested(self.robot_ip)

    # --- COMMANDES ROBOT ---

    def _on_action_requested(self, action: tuple[Any, ...]) -> None:
        # (kind, cible ou vitesse, vitesse ou accel, accel ou None) selon kind
        rtde_c = self.rtde_c  # exécutée plus tard par ActionWorker, sous rtde_lock
        if rtde_c is None:
            return
        kind = action[0]

        if kind == "moveL":
            _, target, speed, accel = action
            if not self._check_pose_safe(target):
                return
            fn = lambda: rtde_c.moveL(target, speed, accel, True)

        elif kind == "moveJ":
            _, target, speed, accel = action
            if not self._check_joints_safe(target):
                return
            fn = lambda: rtde_c.moveJ(target, speed, accel, True)

        elif kind == "speedL":
            _, velocity, accel, _ = action
            fn = lambda: rtde_c.speedL(velocity, accel, True)

        elif kind == "speedJ":
            _, velocity, accel, _ = action
            fn = lambda: rtde_c.speedJ(velocity, accel, True)

        elif kind == "speedStop":
            fn = lambda: rtde_c.speedStop(DECCELERATION)

        elif kind == "IKmoveJ":
            _, pose, speed, accel = action
            try:
                with self._rtde_locked() as rtde_c:
                    joints = rtde_c.getInverseKinematics(pose)
            except RobotBusy as e:
                self.status_bar.showMessage(str(e))
                return
            if not joints:
                QMessageBox.warning(
                    self,
                    "Mouvement IK",
                    "Aucune solution IK disponible pour cette pose.",
                )
                return
            if not self._check_joints_safe(joints):
                return
            print(f"IK solution: {joints}")
            fn = lambda: rtde_c.moveJ(joints, speed, accel, True)

        else:
            return

        self.jog_page.set_busy(True)
        self.status_bar.showMessage("Déplacement en cours...")
        self.action_worker = ActionWorker(
            fn,
            rtde_c,
            self.rtde_lock,
            wait_async=kind in ("moveL", "moveJ", "IKmoveJ"),
        )
        self.action_worker.finished_ok.connect(self._on_action_finished)
        self.action_worker.failed.connect(self._on_action_failed)
        self.action_worker.start()

    # --- VÉRIFICATIONS SÉCURITÉ ---

    def _check_pose_safe(self, pose: Sequence[float]) -> bool:
        try:
            with self._rtde_locked() as rtde_c:
                safe = rtde_c.isPoseWithinSafetyLimits(pose)
        except Exception as e:  # noqa: BLE001 - toute erreur refuse le mouvement
            print(f"Vérification de pose impossible : {e}")
            safe = False  # dans le doute, on ne bouge pas
        if not safe:
            self.jog_page.set_busy(False)
            self.status_bar.showMessage("Mouvement refusé : pose non sécuritaire")
        return safe

    def _check_joints_safe(self, joints: Sequence[float]) -> bool:
        try:
            with self._rtde_locked() as rtde_c:
                safe = rtde_c.isJointsWithinSafetyLimits(joints)
        except Exception as e:  # noqa: BLE001 - toute erreur refuse le mouvement
            print(f"Vérification des joints impossible : {e}")
            safe = False
        if not safe:
            self.jog_page.set_busy(False)
            self.status_bar.showMessage("Mouvement refusé : joints non sécuritaires")
        return safe

    # --- FIN COMMANDE ROBOT ---

    def _on_action_finished(self) -> None:
        self.jog_page.set_busy(False)
        self.status_bar.showMessage("Connecté")

    def _on_action_failed(self, message: str) -> None:
        self.jog_page.set_busy(False)
        self.status_bar.showMessage("Erreur de déplacement")
        QMessageBox.warning(self, "Déplacement", message)
        self._handle_connection_lost()

    # --- FREEHAND ---

    def _on_freehand_toggled(self, enabled: bool) -> None:
        if self.rtde_c is None:
            return

        try:
            with self._rtde_locked() as rtde_c:
                if enabled:
                    rtde_c.teachMode()
                else:
                    rtde_c.endTeachMode()
            self.status_bar.showMessage(
                "Mode freehand activé" if enabled else "Connecté"
            )

        except Exception as e:  # noqa: BLE001 - slot Qt : une exception qui en sort ferme l'application
            QMessageBox.critical(self, "Mode freehand", str(e))

    # --- TCP ---

    def _on_tcp_selected(self, pose: Sequence[float] | np.ndarray) -> None:
        if self.rtde_c is None:
            return

        try:
            with self._rtde_locked() as rtde_c:
                rtde_c.setTcp(pose)

        except Exception as e:  # noqa: BLE001 - slot Qt : une exception qui en sort ferme l'application
            QMessageBox.warning(self, "TCP", f"Impossible d'appliquer ce TCP : {e}")

    def _on_tcp_added(self, name: str, pose: Sequence[float] | np.ndarray) -> None:
        self.tcp_list.append((name, pose))

        self.jog_page.refresh_tcp_list(self.tcp_list)

    # --- CAPTURE TCP ---

    def _on_capture_requested(self) -> None:
        pose = self.jog_page.current_pose
        if pose is None:
            QMessageBox.information(self, "Capture", "Connecte-toi d'abord au robot.")
            return
        self.jog_page.fill_from_pose(pose)

    # --- FERMETURE ---

    def closeEvent(self, event: QCloseEvent | None) -> None:
        self.health_timer.stop()

        if self.receive_worker and self.receive_worker.isRunning():
            self.receive_worker.stop()

        if self.connect_worker and self.connect_worker.isRunning():
            self.connect_worker.stop()

        if self.rtde_c is not None:
            try:
                if self.jog_page.freehand_active:
                    with self._rtde_locked(timeout_s=2.0) as rtde_c:
                        rtde_c.endTeachMode()
            except Exception as e:  # noqa: BLE001 - fermeture : au mieux, sans bloquer
                print(f"Fin du freehand impossible : {e}")
            try:
                with self._rtde_locked(timeout_s=2.0) as rtde_c:
                    rtde_c.disconnect()
            except Exception as e:  # noqa: BLE001 - fermeture : au mieux, sans bloquer
                print(f"Déconnexion impossible : {e}")

        # Ferme aussi le fichier CSV en cours, sur le thread loadcell
        if self.loadcell_worker and self.loadcell_worker.isRunning():
            self.loadcell_worker.stop_polling()

        assert event is not None  # Qt passe toujours l'événement
        event.accept()
