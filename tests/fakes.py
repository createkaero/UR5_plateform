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
from dataclasses import dataclass
from ur5_plateform.loadcell_processing import WrenchState
from ur5_plateform.robot_state import RobotState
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

    def isAsyncOperationRunning(self):
        return self.running

    def changeCount(self):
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
    speed: float = None
    accel: float = None
    asynchronous: bool = None
    robot_was_moving: bool = False
    robot_was_steady: bool = True


class FakeRobot:
    """Remplace RTDEControlInterface (rtde_c) + l'état reçu par RTDE + la loadcell."""

    def __init__(self, move_ms=2000, start_pose=(0.2, 0.127, 0.798, 0, 0, 0)):
        self.move_ms = move_ms
        self.t_ms = 0
        self.pose = list(start_pose)
        self.lock = threading.Lock()
        self.commands = []
        self.motion_ends = []  # instants de fin de chaque mouvement
        self.rest_speed_noise = 0.0  # bruit de vitesse au repos (rad/s, m/s)
        self.wrench_model = lambda pose: np.zeros(6)  # lecture loadcell au repos
        self.reading_noise = 0.0  # écart-type du bruit de chaque échantillon loadcell
        self.on_command = None  # rappel(Command) pour injecter des événements
        # Délai entre l'envoi d'un mouvement asynchrone et son démarrage réel
        # (le statut asynchrone ne change qu'au démarrage)
        self.async_start_delay_ms = 0
        self.refuse_moves = False  # moveJ / moveL retournent False
        self.steady_delay_ms = STEADY_DELAY_MS
        self._target = None
        self._t_end = None
        self._pending = None  # (cible, instant de démarrage)
        self._change_count = 0
        self._rng = np.random.default_rng(0)

    # --- API rtde_control utilisée par les séquences ---

    def getInverseKinematics(self, pose):
        return [float(v) + IK_OFFSET for v in pose]

    def moveJ(self, q, speed, accel, asynchronous=False):
        return self._start_move(
            "moveJ", [v - IK_OFFSET for v in q], speed, accel, asynchronous
        )

    def moveL(self, pose, speed, accel, asynchronous=False):
        return self._start_move("moveL", list(pose), speed, accel, asynchronous)

    def getAsyncOperationProgressEx(self):
        return FakeAsyncStatus(self.moving, self._change_count)

    def isSteady(self):
        # Mouvement envoyé mais pas encore démarré : le robot est encore au repos
        if self.moving:
            return False
        return (
            not self.motion_ends
            or self.t_ms - self.motion_ends[-1] >= self.steady_delay_ms
        )

    # --- simulation ---

    @property
    def moving(self):
        return self._target is not None

    def _start_move(self, name, target, speed, accel, asynchronous):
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

    def _begin(self, target, t_start):
        self._target = target
        self._t_end = t_start + self.move_ms
        self._change_count += 1  # démarrage de l'opération asynchrone

    def advance(self, ms):
        self.t_ms += ms
        if self._pending is not None and self.t_ms >= self._pending[1]:
            target, t_start = self._pending
            self._pending = None
            self._begin(target, t_start)
        if self.moving and self.t_ms >= self._t_end:
            self.pose = self._target
            self.motion_ends.append(self._t_end)
            self._target = None
            self._change_count += 1  # fin de l'opération asynchrone

    def tcp_speed(self):
        if self.moving:
            return list(MOVING_SPEED)
        if self.rest_speed_noise:
            return list(self._rng.normal(0, self.rest_speed_noise, 6))
        return [0.0] * 6

    def joints(self):
        return [v + IK_OFFSET for v in self.pose]

    @property
    def settling(self):
        return bool(self.motion_ends) and self.t_ms - self.motion_ends[-1] < SETTLE_MS

    def readings(self, count):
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

    def __init__(
        self,
        sequence,
        robot,
        max_sim_ms=30 * 60 * 1000,
        data_starts_ms=0,
        data_stops_ms=None,
    ):
        self.seq = sequence
        self.robot = robot
        self.max_sim_ms = max_sim_ms
        self.data_starts_ms = data_starts_ms
        self.data_stops_ms = data_stops_ms  # simule une perte de connexion RTDE
        self.interrupt = False
        self.interrupt_at_ms = None
        self.finished_at_ms = None
        # Rappel(harness) appelé à chaque pas de TICK_MS, y compris pendant un
        # msleep de la séquence : permet d'injecter des événements au bon instant.
        self.on_tick = None
        self.sleeps = []
        self.failures = []  # messages du signal failed
        self.latest_state = None  # dernier RobotState publié
        self.latest_wrench = None  # dernier WrenchState publié
        # Moyenne glissante, calculée ici indépendamment de RunningMean
        self._window = np.zeros((LOADCELL_MEAN_WINDOW, 6))
        self._n = 0
        sequence.msleep = self._sleep
        sequence.isInterruptionRequested = lambda: self.interrupt
        sequence.clock = lambda: self.robot.t_ms / 1000.0
        sequence.robot_state = lambda: self.latest_state
        if hasattr(sequence, "wrench_state"):
            sequence.wrench_state = lambda: self.latest_wrench
        sequence.failed.connect(self.failures.append)

    TICK_MS = 10

    def request_interruption(self):
        """Comme QThread.requestInterruption() appelé par MainWindow."""
        if not self.interrupt:
            self.interrupt = True
            self.interrupt_at_ms = self.robot.t_ms

    @property
    def interruption_latency_ms(self):
        return self.finished_at_ms - self.interrupt_at_ms

    def _publish(self):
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
        if hasattr(self.seq, "wrench_state"):
            self._publish_loadcell()

    def _publish_loadcell(self):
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

    def _sleep(self, ms):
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

    def run(self):
        self._publish()  # les données RTDE circulent déjà avant le démarrage
        self.seq.run()
        self.finished_at_ms = self.robot.t_ms


# --- Workers Qt (sans thread) pour brancher MainWindow ---

from PyQt6.QtCore import QObject


class FakeReceiveWorker(QObject):
    """Comme RTDEReceiveWorker vu par MainWindow : un `latest` posé par les tests."""

    latest = None  # RobotState


class FakeLoadcellWorker(QObject):
    """Comme LoadcellWorker vu par MainWindow : `latest` et `compensation`
    posés à la main, demandes d'enregistrement notées."""

    def __init__(self):
        super().__init__()
        self.latest = None  # WrenchState
        self.compensation = None
        self.recording_requests = []  # CsvRecorder, ou None pour un arrêt
        self.display_queue = deque()

    def publish(self, raw, wrench=None, t=0.0):
        n = self.latest.n + 1 if self.latest is not None else 1
        self.latest = WrenchState(
            t, n, n, tuple(raw), tuple(wrench if wrench is not None else raw)
        )
        self.display_queue.append((t, self.latest.wrench))

    def start_recording(self, recorder):
        self.recording_requests.append(recorder)
        return True

    def stop_recording(self):
        self.recording_requests.append(None)

    def isRunning(self):
        return False
