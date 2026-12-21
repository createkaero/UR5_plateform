"""Robot UR5 et loadcell simulés pour tester les séquences sans matériel.

Le temps est simulé : chaque msleep() de la séquence fait avancer l'horloge,
bouger le robot et livre le nouvel état à la séquence. Tout s'exécute dans
le thread du test (on appelle run() directement), donc c'est déterministe.

Seul SequenceHarness._deliver_state dépend de la façon dont les séquences
reçoivent les données (aujourd'hui : slots on_tcp / on_reading). Les tests
n'inspectent que ce qui est observable : commandes envoyées au robot,
signaux émis, données collectées.
"""

from dataclasses import dataclass
import numpy as np
import threading

IK_OFFSET = 100.0  # joints simulés = pose + IK_OFFSET (IK inversible et reconnaissable)
MOVING_SPEED = [0.05, 0.04, 0.03, 0.2, 0.15, 0.1]  # vitesse TCP pendant un mouvement
MOTION_DISTURBANCE = 50.0  # effort parasite ajouté aux lectures pendant un mouvement
SETTLE_MS = 250  # vibrations résiduelles après l'arrêt (lectures encore faussées)


class SimulationTimeout(Exception):
    """La séquence n'a pas terminé dans le temps simulé alloué."""


@dataclass
class Command:
    t_ms: int
    name: str
    target: list
    speed: float = None
    accel: float = None
    asynchronous: bool = None
    robot_was_moving: bool = False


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
        self.on_command = None  # rappel(Command) pour injecter des événements
        self._target = None
        self._t_end = None
        self._rng = np.random.default_rng(0)

    # --- API rtde_control utilisée par les séquences ---

    def getInverseKinematics(self, pose):
        return [float(v) + IK_OFFSET for v in pose]

    def moveJ(self, q, speed, accel, asynchronous=False):
        self._start_move("moveJ", [v - IK_OFFSET for v in q], speed, accel, asynchronous)
        return True

    def moveL(self, pose, speed, accel, asynchronous=False):
        self._start_move("moveL", list(pose), speed, accel, asynchronous)
        return True

    # --- simulation ---

    @property
    def moving(self):
        return self._target is not None

    def _start_move(self, name, target, speed, accel, asynchronous):
        cmd = Command(
            self.t_ms, name, [float(v) for v in target], speed, accel, asynchronous,
            robot_was_moving=self.moving,
        )
        self.commands.append(cmd)
        self._target = cmd.target
        self._t_end = self.t_ms + self.move_ms
        if not asynchronous:  # appel bloquant : le mouvement se termine avant le retour
            self.advance(self.move_ms)
        if self.on_command:
            self.on_command(cmd)

    def advance(self, ms):
        self.t_ms += ms
        if self.moving and self.t_ms >= self._t_end:
            self.pose = self._target
            self.motion_ends.append(self._t_end)
            self._target = None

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

    def reading(self):
        r = np.asarray(self.wrench_model(self.pose), float)
        if self.moving or self.settling:
            r = r + MOTION_DISTURBANCE
        return tuple(float(v) for v in r)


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
        sequence.msleep = self._sleep
        sequence.isInterruptionRequested = lambda: self.interrupt

    TICK_MS = 10

    def request_interruption(self):
        """Comme QThread.requestInterruption() appelé par MainWindow."""
        if not self.interrupt:
            self.interrupt = True
            self.interrupt_at_ms = self.robot.t_ms

    @property
    def interruption_latency_ms(self):
        return self.finished_at_ms - self.interrupt_at_ms

    def _deliver_state(self):
        """Adaptateur : comment l'état du robot / de la loadcell atteint la séquence."""
        r = self.robot
        if r.t_ms < self.data_starts_ms:
            return
        if self.data_stops_ms is not None and r.t_ms >= self.data_stops_ms:
            return
        self.seq.on_tcp(list(r.pose), r.joints(), r.tcp_speed())
        if hasattr(self.seq, "on_reading"):
            self.seq.on_reading(r.reading())

    def _sleep(self, ms):
        # Une séquence ne doit jamais attendre en gardant le verrou RTDE
        assert not self.robot.lock.locked(), "msleep() appelé avec rtde_lock pris"
        self.sleeps.append(ms)
        remaining = ms
        while remaining > 0:
            step = min(self.TICK_MS, remaining)
            self.robot.advance(step)
            remaining -= step
            if self.on_tick:
                self.on_tick(self)
        if self.robot.t_ms > self.max_sim_ms:
            raise SimulationTimeout(f"toujours en cours après {self.robot.t_ms} ms simulées")
        self._deliver_state()

    def run(self):
        self._deliver_state()  # les données RTDE circulent déjà avant le démarrage
        self.seq.run()
        self.finished_at_ms = self.robot.t_ms


# --- Workers Qt (sans thread) pour brancher MainWindow ---

from PyQt6.QtCore import QObject  # noqa: E402
from PyQt6.QtCore import pyqtSignal  # noqa: E402


class FakeReceiveWorker(QObject):
    """Porte le signal de RTDEReceiveWorker ; émis à la main par les tests."""

    data_updated = pyqtSignal(object, object, object)
    latest = None  # RobotState, posé par les tests


class FakeLoadcellWorker(QObject):
    """Porte le signal de LoadcellWorker ; émis à la main par les tests."""

    reading_updated = pyqtSignal(tuple)
