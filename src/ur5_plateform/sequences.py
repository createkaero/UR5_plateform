"""Séquences automatiques : inertie, aéro et calibration.

Chaque séquence tourne dans son propre QThread et lit l'état du robot (et
de la loadcell pour la calibration) quand elle en a besoin, via des sources
fournies à la construction : rien ne s'exécute sur le thread GUI pour elle.

Attente de fin de mouvement (RobotSequence.wait_until_stopped) : le
mouvement asynchrone doit être terminé (getAsyncOperationProgressEx) puis le
robot au repos selon le contrôleur (isSteady), sans seuil de vitesse.
L'interruption est vérifiée à chaque scrutation (POLL_MS), et une perte des
données robot ou un mouvement trop long arrêtent la séquence avec une erreur
(signal failed) au lieu de la bloquer.
"""

from . import config
from .calibration import estimer_biais_et_gravite
from .compensation import CalibrationResult
from .compensation import GravityModel
from .config import ACCELERATION
from .config import Calibration_point
from .config import DEFAULT_CALIBRATION_JOINT_SPEED_DEG_S
from .config import Inertia_point
from .config import POSITION_MESURE
from .loadcell_processing import RunningMean
from .loadcell_processing import WrenchState
from .qt_signal import Signal
from .robot_state import RobotState
from PyQt6.QtCore import QObject
from PyQt6.QtCore import QThread
from collections.abc import Callable
from collections.abc import Sequence
from scipy.spatial.transform import Rotation as R
from typing import Any
import math
import numpy as np
import threading
import time
import traceback


def points_balayage(
    axe: int, debut_deg: float, fin_deg: float, pas_deg: float
) -> list[list[float]]:
    """axe : 0 = Rx (tangage), 1 = Ry (roulis), 2 = Rz (lacet)."""
    points: list[list[float]] = []
    for angle in np.arange(debut_deg, fin_deg + 1e-6, pas_deg):
        rotation = [0.0, 0.0, 0.0]
        rotation[axe] = math.radians(angle)
        points.append(POSITION_MESURE + rotation)
    return points


def _no_data() -> None:
    """Source par défaut : aucune donnée (la séquence s'arrête faute de données)."""
    return


class SequenceError(Exception):
    """Arrête la séquence ; le message est montré à l'utilisateur."""


class RobotDataLost(SequenceError):
    pass


class MoveTimeout(SequenceError):
    pass


class RobotSequence(QThread):
    """Base des séquences : attentes interruptibles et fin de mouvement fiable."""

    failed = Signal(str)

    POLL_MS = 50
    MOVE_TIMEOUT_S = 120.0  # bien au-delà du plus long mouvement des séquences
    FIRST_DATA_TIMEOUT_S = 10.0
    STALE_AFTER_S = 0.5  # le robot publie toutes les 2 ms

    rtde_c: Any  # RTDEControlInterface (ur_rtde, sans stubs)
    lock: threading.Lock
    robot_state: Callable[[], RobotState | None]
    clock: Callable[[], float]

    def __init__(
        self,
        rtde_c: Any,  # RTDEControlInterface (ur_rtde, sans stubs)
        lock: threading.Lock,
        robot_state: Callable[[], RobotState | None] = _no_data,
        parent: QObject | None = None,
    ) -> None:
        super().__init__(parent)
        self.rtde_c, self.lock = rtde_c, lock
        # Dernier état publié par le thread de réception
        self.robot_state = robot_state
        self.clock = time.monotonic  # même horloge que RobotState.timestamp

    # --- exécution ---

    def run(self) -> None:
        try:
            self.run_sequence()
        except SequenceError as e:
            self.failed.emit(str(e))
        except Exception as e:  # noqa: BLE001 - erreur RTDE ou de calcul : ne pas tuer le thread en silence
            traceback.print_exc()
            self.failed.emit(f"{type(e).__name__}: {e}")

    def run_sequence(self) -> None:
        raise NotImplementedError

    # --- attentes ---

    def interruptible_sleep(self, ms: int) -> bool:
        """Attend ms millisecondes ; False dès qu'une interruption est demandée."""
        remaining = ms
        while remaining > 0:
            if self.isInterruptionRequested():
                return False
            step = min(self.POLL_MS, remaining)
            self.msleep(step)
            remaining -= step
        return not self.isInterruptionRequested()

    def fresh_state(self) -> RobotState:
        """Dernier état robot ; RobotDataLost s'il est trop vieux."""
        state = self.robot_state()
        if state is None or self.clock() - state.timestamp > self.STALE_AFTER_S:
            raise RobotDataLost("Plus de données du robot : séquence arrêtée.")
        return state

    def wait_for_robot_data(self) -> bool:
        """Avant le premier mouvement : attend que l'état du robot arrive."""
        waited_ms = 0
        while True:
            if self.isInterruptionRequested():
                return False
            state = self.robot_state()
            if (
                state is not None
                and self.clock() - state.timestamp <= self.STALE_AFTER_S
            ):
                return True
            if waited_ms >= self.FIRST_DATA_TIMEOUT_S * 1000:
                raise RobotDataLost("Aucune donnée du robot : séquence annulée.")
            self.msleep(self.POLL_MS)
            waited_ms += self.POLL_MS

    def start_move(self, command: Callable[..., object], *args: object) -> int:
        """Envoie un mouvement asynchrone ; retourne le jeton pour wait_until_stopped."""
        with self.lock:
            token = self.rtde_c.getAsyncOperationProgressEx().changeCount()
            accepted = command(*args, True)  # asynchronous=True
        if accepted is False:
            raise SequenceError("Mouvement refusé par le robot : séquence arrêtée.")
        return token

    def wait_until_stopped(self, token: int) -> bool:
        """True quand le mouvement lancé après `token` est fini et le robot au repos.

        False si une interruption est demandée. Le mouvement est fini quand le
        statut asynchrone a changé depuis l'envoi (il a donc démarré, même s'il
        était trop court pour être vu en cours) et qu'aucune opération ne
        tourne. Lève RobotDataLost / MoveTimeout plutôt que d'attendre sans fin.
        """
        waited_ms = 0
        while True:
            if self.isInterruptionRequested():
                return False
            self.fresh_state()
            with self.lock:
                status = self.rtde_c.getAsyncOperationProgressEx()
                done = (
                    status.changeCount() != token
                    and not status.isAsyncOperationRunning()
                )
                if done and self.rtde_c.isSteady():
                    return True
            if waited_ms >= self.MOVE_TIMEOUT_S * 1000:
                raise MoveTimeout("Le mouvement ne se termine pas : séquence arrêtée.")
            self.msleep(self.POLL_MS)
            waited_ms += self.POLL_MS


class InertiaMesure(RobotSequence):
    inertia_done = Signal()

    vitesse_cible: float
    acceleration_cible: float

    def __init__(
        self,
        rtde_c: Any,
        lock: threading.Lock,
        vitesse_cible: float,
        acceleration_cible: float,
        robot_state: Callable[[], RobotState | None] = _no_data,
        parent: QObject | None = None,
    ) -> None:
        super().__init__(rtde_c, lock, robot_state, parent)
        self.vitesse_cible = vitesse_cible
        self.acceleration_cible = acceleration_cible

    def run_sequence(self) -> None:
        if not self.wait_for_robot_data():
            return
        for point in Inertia_point:
            if self.isInterruptionRequested():
                return
            token = self.start_move(
                self.rtde_c.moveL, point, self.vitesse_cible, self.acceleration_cible
            )
            if not self.wait_until_stopped(token):
                return
        self.inertia_done.emit()


class AeroMesure(RobotSequence):
    Mesure_aero_done = Signal()

    DWELL_MS = 3000  # fenêtre de mesure, robot immobile, à chaque angle

    type: int  # 1, 2, 3 -> Rx, Ry, Rz

    def __init__(
        self,
        type: int,
        rtde_c: Any,
        lock: threading.Lock,
        robot_state: Callable[[], RobotState | None] = _no_data,
        parent: QObject | None = None,
    ) -> None:
        super().__init__(rtde_c, lock, robot_state, parent)
        self.type = type

    def run_sequence(self) -> None:
        if not self.wait_for_robot_data():
            return
        axe = self.type - 1  # type 1, 2, 3 -> Rx, Ry, Rz
        for point in points_balayage(
            axe, config.AERO_START, config.AERO_STOP, config.AERO_STEP
        ):
            if self.isInterruptionRequested():
                return
            token = self.start_move(
                self.rtde_c.moveL,
                point,
                math.radians(DEFAULT_CALIBRATION_JOINT_SPEED_DEG_S),
                ACCELERATION,
            )
            if not self.wait_until_stopped(token):
                return
            if not self.interruptible_sleep(self.DWELL_MS):
                return
        self.Mesure_aero_done.emit()


class LoadcellTare(RobotSequence):
    Calibration_Data = Signal(object)  # CalibrationResult

    SETTLE_MS = 300  # vibrations résiduelles après l'arrêt, avant de lire la loadcell
    MEAN_SAMPLES = RunningMean.WINDOW  # lectures moyennées par pose (1 s à 1 kHz)
    LOADCELL_STALE_S = 0.5  # sans nouvel échantillon pendant ce délai : données perdues

    wrench_state: Callable[[], WrenchState | None]
    # Lectures moyennes par pose (tuples) ; ndarray après _run_with_object
    LoadCell_Data: list[tuple[float, ...] | np.ndarray]
    TCP_horientation: list[tuple[float, ...]]  # rotvec du TCP par pose
    second_pass: bool
    # Identifiés par la passe à vide, utilisés par la passe avec l'objet
    R_lc_to_tcp: np.ndarray | None
    empty: GravityModel | None

    def __init__(
        self,
        rtde_c: Any,
        lock: threading.Lock,
        robot_state: Callable[[], RobotState | None] = _no_data,
        wrench_state: Callable[[], WrenchState | None] = _no_data,
        parent: QObject | None = None,
    ) -> None:
        super().__init__(rtde_c, lock, robot_state, parent)
        # Dernier échantillon publié par le thread loadcell
        self.wrench_state = wrench_state
        self.LoadCell_Data = []
        self.TCP_horientation = []
        self.second_pass = False
        self.R_lc_to_tcp = None
        self.empty = None

    def run_sequence(self) -> None:
        if not self.wait_for_robot_data():
            return
        if self.second_pass:
            self._run_with_object()
        else:
            self._run_empty()

    def _measure_poses(self) -> bool:
        """Parcourt Calibration_point ; une lecture moyenne et une orientation par pose.

        Retourne False si la séquence a été interrompue.
        """
        self.LoadCell_Data = []
        self.TCP_horientation = []
        for point in Calibration_point:
            if self.isInterruptionRequested():
                return False
            with self.lock:
                joint_pose = self.rtde_c.getInverseKinematics(point)
            token = self.start_move(
                self.rtde_c.moveJ,
                joint_pose,
                math.radians(DEFAULT_CALIBRATION_JOINT_SPEED_DEG_S),
                ACCELERATION,
            )
            if not self.wait_until_stopped(token):
                return False
            if not self.interruptible_sleep(self.SETTLE_MS):
                return False
            reading = self._mean_reading_at_rest()
            if reading is None:
                return False
            self.LoadCell_Data.append(reading)
            self.TCP_horientation.append(self.fresh_state().pose[3:])
        return True

    def _mean_reading_at_rest(self) -> tuple[float, ...] | None:
        """Moyenne des MEAN_SAMPLES lectures brutes reçues à partir de maintenant.

        Compté en échantillons, pas en temps : toute la fenêtre tombe dans la
        période de repos. Retourne None si la séquence est interrompue.
        """
        start = self.wrench_state()
        if start is None:
            raise SequenceError("Aucune lecture de la loadcell : calibration arrêtée.")
        last_n, last_change = start.n, self.clock()
        while True:
            state = self.wrench_state()
            if state is None:  # loadcell reconnectée : nouveau worker sans échantillon
                raise SequenceError(
                    "Données de la loadcell perdues : calibration arrêtée."
                )
            if state.n >= start.n + self.MEAN_SAMPLES and state.raw_mean is not None:
                return state.raw_mean
            if state.n != last_n:
                last_n, last_change = state.n, self.clock()
            elif self.clock() - last_change > self.LOADCELL_STALE_S:
                raise SequenceError(
                    "Données de la loadcell perdues : calibration arrêtée."
                )
            if not self.interruptible_sleep(self.POLL_MS):
                return None

    def _run_empty(self) -> None:
        if not self._measure_poses():
            return
        R_lc_to_tcp = self.calc_R_LC_TO_TCP(self.LoadCell_Data, self.TCP_horientation)
        empty = GravityModel(
            *estimer_biais_et_gravite(
                self.LoadCell_Data, self.TCP_horientation, R_lc_to_tcp
            )
        )
        self.R_lc_to_tcp, self.empty = R_lc_to_tcp, empty
        self.Calibration_Data.emit(CalibrationResult(R_lc_to_tcp, empty))

    def _run_with_object(self) -> None:
        empty, R_lc_to_tcp = self.empty, self.R_lc_to_tcp
        if empty is None or R_lc_to_tcp is None:
            raise SequenceError("Passe avec l'objet demandée sans passe à vide.")
        if not self._measure_poses():
            return
        # Retire la contribution de la passe à vide de chaque lecture
        self.LoadCell_Data = [
            self.Data_transformation(reading, rotvec, empty, R_lc_to_tcp)
            for reading, rotvec in zip(self.LoadCell_Data, self.TCP_horientation)
        ]
        payload = GravityModel(
            *estimer_biais_et_gravite(
                self.LoadCell_Data, self.TCP_horientation, R_lc_to_tcp
            )
        )
        self.Calibration_Data.emit(CalibrationResult(R_lc_to_tcp, payload))

    @staticmethod
    def Data_transformation(
        reading: Sequence[float] | np.ndarray,
        rotvec: Sequence[float] | np.ndarray,
        e: GravityModel,
        R_lc_to_tcp: np.ndarray,
    ) -> np.ndarray:
        """Lecture moins le modèle de la passe à vide e, dans le repère loadcell."""
        R_bt = R.from_rotvec(rotvec).as_matrix()
        g = R_lc_to_tcp.T @ R_bt.T @ e.w
        F = np.array(reading[:3]) - e.b_f - g
        M = np.array(reading[3:6]) - e.b_t - np.cross(e.r, g)
        return np.concatenate([F, M])

    @staticmethod
    def calc_R_LC_TO_TCP(
        lectures: Sequence[Sequence[float] | np.ndarray] | np.ndarray,
        rotvecs: Sequence[Sequence[float] | np.ndarray] | np.ndarray,
    ) -> np.ndarray:
        F = np.asarray(lectures, float)[:, :3]
        R_bt = R.from_rotvec(np.asarray(rotvecs, float)).as_matrix()
        g_tcp = np.einsum(
            "nji,j->ni", R_bt, [0.0, 0.0, -1.0]
        )  # gravité dans le repère TCP
        Fc, gc = F - F.mean(0), g_tcp - g_tcp.mean(0)  # centrage = élimine le biais
        U, _, Vt = np.linalg.svd(Fc.T @ gc)
        d = np.sign(np.linalg.det(U @ Vt))
        R_tcp_to_lc = U @ np.diag([1, 1, d]) @ Vt
        return R_tcp_to_lc.T
