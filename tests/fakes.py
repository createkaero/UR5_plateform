"""Robot UR5 et loadcell simulés pour tester les séquences sans matériel.

Le temps est simulé : chaque msleep() de la séquence fait avancer l'horloge
par pas de TICK_MS ; à chaque pas le robot bouge et le harness publie le
nouvel état, comme le thread de réception RTDE. Tout s'exécute dans le
thread du test (on appelle run() directement), donc c'est déterministe.

Seul SequenceHarness._publish dépend de la façon dont les séquences
reçoivent les données (sources robot_state / wrench_state). Les tests
n'inspectent que ce qui est observable : commandes envoyées au robot,
signaux émis, données collectées.
"""

from collections import deque
from collections.abc import Callable
from collections.abc import Sequence
from dataclasses import dataclass
from numpy.typing import ArrayLike
from typing import Self
from ur5_plateform.compensation import CompensationConfig
from ur5_plateform.loadcell_processing import CsvRecorder
from ur5_plateform.loadcell_processing import WrenchState
from ur5_plateform.robot_state import RobotState
from ur5_plateform.sequences import LoadcellTare
from ur5_plateform.sequences import RobotSequence
import numpy as np
import threading

LOADCELL_MEAN_WINDOW = 1000  # échantillons moyennés par la calibration (1 s)

IK_OFFSET = 100.0  # joints simulés = pose + IK_OFFSET (IK inversible et reconnaissable)
MOVING_SPEED = [0.05, 0.04, 0.03, 0.2, 0.15, 0.1]  # vitesse TCP pendant un mouvement
MOTION_DISTURBANCE = 50.0  # effort parasite ajouté aux lectures pendant un mouvement
SETTLE_MS = 250  # vibrations résiduelles après l'arrêt (lectures encore faussées)
# isSteady() devient vrai peu après l'arrêt, avant la fin des vibrations : la
# pause de stabilisation de la calibration reste nécessaire.
STEADY_DELAY_MS = 50


@dataclass(frozen=True)
class FakeAsyncStatus:
    """Comme rtde_control.AsyncOperationStatus (sous-ensemble utilisé)."""

    running: bool
    change_count: int

    def isAsyncOperationRunning(self) -> bool:
        return self.running

    def changeCount(self) -> int:
        return self.change_count


class SimulationTimeout(BaseException):
    """La séquence n'a pas terminé dans le temps simulé alloué.

    BaseException : RobotSequence.run() rattrape Exception pour la signaler
    à l'utilisateur ; une séquence bloquée doit au contraire faire échouer
    le test.
    """


@dataclass
class Command:
    t_ms: int
    name: str
    target: list
    speed: float | None = None
    accel: float | None = None
    asynchronous: bool | None = None
    robot_was_moving: bool = False
    robot_was_steady: bool = True


class FakeRobot:
    """Remplace RTDEControlInterface (rtde_c) + l'état reçu par RTDE + la loadcell."""

    move_ms: int
    t_ms: int
    pose: list[float]
    lock: threading.Lock
    commands: list[Command]
    motion_ends: list[int]  # instants de fin de chaque mouvement
    rest_speed_noise: float  # bruit de vitesse au repos (rad/s, m/s)
    # Lecture loadcell au repos pour une pose (6 valeurs)
    wrench_model: Callable[[list[float]], ArrayLike]
    reading_noise: float  # écart-type du bruit de chaque échantillon loadcell
    on_command: Callable[[Command], None] | None  # pour injecter des événements
    # Délai entre l'envoi d'un mouvement asynchrone et son démarrage réel
    # (le statut asynchrone ne change qu'au démarrage)
    async_start_delay_ms: int
    refuse_moves: bool  # moveJ / moveL retournent False
    steady_delay_ms: int
    _target: list[float] | None
    _t_end: int
    _pending: tuple[list[float], int] | None  # (cible, instant de démarrage)
    _change_count: int
    _rng: np.random.Generator

    def __init__(
        self,
        move_ms: int = 2000,
        start_pose: Sequence[float] = (0.2, 0.127, 0.798, 0, 0, 0),
    ) -> None:
        self.move_ms = move_ms
        self.t_ms = 0
        self.pose = list(start_pose)
        self.lock = threading.Lock()
        self.commands = []
        self.motion_ends = []
        self.rest_speed_noise = 0.0
        self.wrench_model = lambda pose: np.zeros(6)
        self.reading_noise = 0.0
        self.on_command = None
        self.async_start_delay_ms = 0
        self.refuse_moves = False
        self.steady_delay_ms = STEADY_DELAY_MS
        self._target = None
        self._t_end = 0
        self._pending = None
        self._change_count = 0
        self._rng = np.random.default_rng(0)

    # --- API rtde_control utilisée par les séquences ---

    def getInverseKinematics(self, pose: Sequence[float]) -> list[float]:
        return [float(v) + IK_OFFSET for v in pose]

    def moveJ(
        self,
        q: Sequence[float],
        speed: float,
        accel: float,
        asynchronous: bool = False,
    ) -> bool:
        return self._start_move(
            "moveJ", [v - IK_OFFSET for v in q], speed, accel, asynchronous
        )

    def moveL(
        self,
        pose: Sequence[float],
        speed: float,
        accel: float,
        asynchronous: bool = False,
    ) -> bool:
        return self._start_move("moveL", list(pose), speed, accel, asynchronous)

    def getAsyncOperationProgressEx(self) -> FakeAsyncStatus:
        return FakeAsyncStatus(self.moving, self._change_count)

    def isSteady(self) -> bool:
        # Mouvement envoyé mais pas encore démarré : le robot est encore au repos
        if self.moving:
            return False
        return (
            not self.motion_ends
            or self.t_ms - self.motion_ends[-1] >= self.steady_delay_ms
        )

    # --- simulation ---

    @property
    def moving(self) -> bool:
        return self._target is not None

    def _start_move(
        self,
        name: str,
        target: Sequence[float],
        speed: float,
        accel: float,
        asynchronous: bool,
    ) -> bool:
        if self.refuse_moves:
            return False
        cmd = Command(
            self.t_ms,
            name,
            [float(v) for v in target],
            speed,
            accel,
            asynchronous,
            robot_was_moving=self.moving or self._pending is not None,
            robot_was_steady=self.isSteady(),
        )
        self.commands.append(cmd)
        if asynchronous and self.async_start_delay_ms:
            self._pending = (cmd.target, self.t_ms + self.async_start_delay_ms)
        else:
            self._begin(cmd.target, self.t_ms)
        if not asynchronous:  # appel bloquant : le mouvement se termine avant le retour
            self.advance(self.move_ms)
        if self.on_command:
            self.on_command(cmd)
        return True

    def _begin(self, target: list[float], t_start: int) -> None:
        self._target = target
        self._t_end = t_start + self.move_ms
        self._change_count += 1  # démarrage de l'opération asynchrone

    def advance(self, ms: int) -> None:
        self.t_ms += ms
        if self._pending is not None and self.t_ms >= self._pending[1]:
            target, t_start = self._pending
            self._pending = None
            self._begin(target, t_start)
        if self._target is not None and self.t_ms >= self._t_end:
            self.pose = self._target
            self.motion_ends.append(self._t_end)
            self._target = None
            self._change_count += 1  # fin de l'opération asynchrone

    def tcp_speed(self) -> list[float]:
        if self.moving:
            return list(MOVING_SPEED)
        if self.rest_speed_noise:
            return list(self._rng.normal(0, self.rest_speed_noise, 6))
        return [0.0] * 6

    def joints(self) -> list[float]:
        return [v + IK_OFFSET for v in self.pose]

    @property
    def settling(self) -> bool:
        return bool(self.motion_ends) and self.t_ms - self.motion_ends[-1] < SETTLE_MS

    def readings(self, count: int) -> np.ndarray:
        """`count` échantillons loadcell (count, 6) à l'instant courant."""
        r = np.asarray(self.wrench_model(self.pose), float)
        if self.moving or self.settling:
            r = r + MOTION_DISTURBANCE
        samples = np.tile(r, (count, 1))
        if self.reading_noise:
            samples += self._rng.normal(0, self.reading_noise, samples.shape)
        return samples


class SequenceHarness:
    """Exécute une séquence (QThread) de façon synchrone sur un FakeRobot."""

    TICK_MS = 10

    seq: RobotSequence
    robot: FakeRobot
    max_sim_ms: int
    data_starts_ms: int
    data_stops_ms: int | None  # simule une perte de connexion RTDE
    interrupt: bool
    interrupt_at_ms: int | None
    _finished_at_ms: int | None
    # Rappel(harness) appelé à chaque pas de TICK_MS, y compris pendant un
    # msleep de la séquence : permet d'injecter des événements au bon instant.
    on_tick: Callable[[Self], None] | None
    sleeps: list[int]
    failures: list[str]  # messages du signal failed
    latest_state: RobotState | None  # dernier RobotState publié
    latest_wrench: WrenchState | None  # dernier WrenchState publié
    # Moyenne glissante, calculée ici indépendamment de RunningMean
    _window: np.ndarray  # (LOADCELL_MEAN_WINDOW, 6)
    _n: int

    def __init__(
        self,
        sequence: RobotSequence,
        robot: FakeRobot,
        max_sim_ms: int = 30 * 60 * 1000,
        data_starts_ms: int = 0,
        data_stops_ms: int | None = None,
    ) -> None:
        self.seq = sequence
        self.robot = robot
        self.max_sim_ms = max_sim_ms
        self.data_starts_ms = data_starts_ms
        self.data_stops_ms = data_stops_ms
        self.interrupt = False
        self.interrupt_at_ms = None
        self._finished_at_ms = None
        self.on_tick = None
        self.sleeps = []
        self.failures = []
        self.latest_state = None
        self.latest_wrench = None
        self._window = np.zeros((LOADCELL_MEAN_WINDOW, 6))
        self._n = 0
        sequence.msleep = self._sleep
        sequence.isInterruptionRequested = lambda: self.interrupt
        sequence.clock = lambda: self.robot.t_ms / 1000.0
        sequence.robot_state = lambda: self.latest_state
        if isinstance(sequence, LoadcellTare):  # seule séquence avec wrench_state
            sequence.wrench_state = lambda: self.latest_wrench
        sequence.failed.connect(self.failures.append)

    def request_interruption(self) -> None:
        """Comme QThread.requestInterruption() appelé par MainWindow."""
        if not self.interrupt:
            self.interrupt = True
            self.interrupt_at_ms = self.robot.t_ms

    @property
    def finished_at_ms(self) -> int:
        """Instant simulé de fin de la séquence (après run())."""
        assert self._finished_at_ms is not None, "run() pas encore appelé"
        return self._finished_at_ms

    @property
    def interruption_latency_ms(self) -> int:
        assert self.interrupt_at_ms is not None, "aucune interruption demandée"
        return self.finished_at_ms - self.interrupt_at_ms

    @property
    def ms_after_data_stopped(self) -> int:
        """Temps entre la perte des données robot et la fin de la séquence."""
        assert self.data_stops_ms is not None, "données jamais coupées"
        return self.finished_at_ms - self.data_stops_ms

    def _publish(self) -> None:
        """Adaptateur : publie l'état comme les threads de réception RTDE et loadcell.

        Quand les données s'arrêtent (perte de connexion), le dernier état
        reste publié et vieillit, comme RTDEReceiveWorker.latest.
        """
        r = self.robot
        if r.t_ms < self.data_starts_ms:
            return
        if self.data_stops_ms is not None and r.t_ms >= self.data_stops_ms:
            return
        self.latest_state = RobotState(
            r.t_ms / 1000.0, tuple(r.pose), tuple(r.joints()), tuple(r.tcp_speed())
        )
        if isinstance(self.seq, LoadcellTare):
            self._publish_loadcell()

    def _publish_loadcell(self) -> None:
        """Loadcell à 1 kHz : TICK_MS échantillons par pas."""
        r = self.robot
        new = r.readings(self.TICK_MS)
        self._window = np.roll(self._window, -len(new), axis=0)
        self._window[-len(new) :] = new
        self._n += len(new)
        raw = tuple(float(v) for v in new[-1])
        full = self._n >= LOADCELL_MEAN_WINDOW
        raw_mean = tuple(float(v) for v in self._window.mean(axis=0)) if full else None
        self.latest_wrench = WrenchState(
            r.t_ms / 1000.0, self._n % 65536, self._n, raw, raw, raw_mean
        )

    def _sleep(self, ms: int) -> None:
        # Une séquence ne doit jamais attendre en gardant le verrou RTDE
        assert not self.robot.lock.locked(), "msleep() appelé avec rtde_lock pris"
        self.sleeps.append(ms)
        remaining = ms
        while remaining > 0:
            step = min(self.TICK_MS, remaining)
            self.robot.advance(step)
            remaining -= step
            self._publish()
            if self.on_tick:
                self.on_tick(self)
        if self.robot.t_ms > self.max_sim_ms:
            raise SimulationTimeout(
                f"toujours en cours après {self.robot.t_ms} ms simulées"
            )

    def run(self) -> None:
        self._publish()  # les données RTDE circulent déjà avant le démarrage
        self.seq.run()
        self._finished_at_ms = self.robot.t_ms


# --- Workers Qt (sans thread) pour brancher MainWindow ---

from PyQt6.QtCore import QObject


class FakeReceiveWorker(QObject):
    """Comme RTDEReceiveWorker vu par MainWindow : un `latest` posé par les tests."""

    latest: RobotState | None = None


class FakeLoadcellWorker(QObject):
    """Comme LoadcellWorker vu par MainWindow : `latest` et `compensation`
    posés à la main, demandes d'enregistrement notées."""

    latest: WrenchState | None
    compensation: CompensationConfig | None
    recording_requests: list[CsvRecorder | None]  # None pour un arrêt
    display_queue: deque[tuple[float, tuple[float, ...]]]  # (t, wrench)

    def __init__(self) -> None:
        super().__init__()
        self.latest = None
        self.compensation = None
        self.recording_requests = []
        self.display_queue = deque()

    def publish(
        self,
        raw: Sequence[float],
        wrench: Sequence[float] | None = None,
        t: float = 0.0,
    ) -> None:
        n = self.latest.n + 1 if self.latest is not None else 1
        self.latest = WrenchState(
            t, n, n, tuple(raw), tuple(wrench if wrench is not None else raw)
        )
        self.display_queue.append((t, self.latest.wrench))

    def start_recording(self, recorder: CsvRecorder) -> bool:
        self.recording_requests.append(recorder)
        return True

    def stop_recording(self) -> None:
        self.recording_requests.append(None)

    def isRunning(self) -> bool:
        return False
