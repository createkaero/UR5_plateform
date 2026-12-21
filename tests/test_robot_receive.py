"""RTDEReceiveWorker : cadence de publication et détection de perte de connexion.

Le vrai RTDEReceiveInterface est remplacé par un faux dont l'horodatage
contrôleur (getTimestamp) avance comme celui du robot : une nouvelle valeur
par paquet RTDE. Les get*() renvoient toujours le dernier paquet reçu, comme
ur_rtde, si bien qu'une boucle sans cadence republierait le même paquet en
continu.
"""

from PyQt6.QtCore import QObject
from ur5_plateform import robot_workers
import math
import pytest
import time

ROBOT_RATE_HZ = 500


class ScriptedReceive:
    """Rejoue une liste d'horodatages ; déconnecté une fois la liste épuisée."""

    def __init__(self, timestamps):
        self._timestamps = list(timestamps)
        self._i = 0
        self.current = None

    def isConnected(self):
        return self._i < len(self._timestamps)

    def getTimestamp(self):
        self.current = self._timestamps[self._i]
        self._i += 1
        return self.current

    def getActualTCPPose(self):
        return [self.current, 0, 0, 0, 0, 0]

    def getActualQ(self):
        return [0.0] * 6

    def getActualTCPSpeed(self):
        return [0.0] * 6


class RealTimeReceive:
    """Paquets à 500 Hz en temps réel, comme un UR5e."""

    def isConnected(self):
        return True

    def getTimestamp(self):
        return math.floor(time.perf_counter() * ROBOT_RATE_HZ) / ROBOT_RATE_HZ

    def getActualTCPPose(self):
        return [0.0] * 6

    def getActualQ(self):
        return [0.0] * 6

    def getActualTCPSpeed(self):
        return [0.0] * 6


def _patch_interface(monkeypatch, fake):
    monkeypatch.setattr(
        robot_workers.rtde_receive,
        "RTDEReceiveInterface",
        lambda ip, frequency: fake,
    )


def _collect(worker):
    got = {"data": [], "lost": [], "failed": []}
    worker.data_updated.connect(lambda p, q, s: got["data"].append(p[0]))
    worker.connection_lost.connect(got["lost"].append)
    worker.connection_failed.connect(got["failed"].append)
    return got


def test_publishes_once_per_new_robot_packet(qapp, monkeypatch):
    sleeps = []
    monkeypatch.setattr(robot_workers.time, "sleep", sleeps.append)
    _patch_interface(
        monkeypatch, ScriptedReceive([0.000, 0.000, 0.000, 0.002, 0.002, 0.004])
    )
    worker = robot_workers.RTDEReceiveWorker("ip")
    got = _collect(worker)

    worker.run()  # synchrone : se termine quand le faux se déconnecte

    assert got["data"] == [0.000, 0.002, 0.004]
    assert len(sleeps) == 3  # attend (sans bloquer le GIL) entre deux paquets
    assert all(0 < s <= 0.002 for s in sleeps)


def test_latest_holds_the_last_packet(qapp, monkeypatch):
    monkeypatch.setattr(robot_workers.time, "sleep", lambda s: None)
    _patch_interface(monkeypatch, ScriptedReceive([0.000, 0.002, 0.002]))
    worker = robot_workers.RTDEReceiveWorker("ip")
    assert worker.latest is None

    worker.run()

    assert worker.latest.pose == (0.002, 0, 0, 0, 0, 0)
    assert isinstance(worker.latest.joints, tuple)


def test_connection_loss_detected_while_no_new_packet(qapp, monkeypatch):
    monkeypatch.setattr(robot_workers.time, "sleep", lambda s: None)
    _patch_interface(monkeypatch, ScriptedReceive([0.000] * 50))
    worker = robot_workers.RTDEReceiveWorker("ip")
    got = _collect(worker)

    worker.run()

    assert got["data"] == [0.000]
    assert len(got["lost"]) == 1
    assert not worker.running


def test_constructor_failure_reports_connection_failed(qapp, monkeypatch):
    def refuse(ip, frequency):
        raise RuntimeError("refused")

    monkeypatch.setattr(robot_workers.rtde_receive, "RTDEReceiveInterface", refuse)
    worker = robot_workers.RTDEReceiveWorker("ip")
    got = _collect(worker)

    worker.run()

    assert got["failed"] == ["refused"]
    assert got["data"] == []


class _GuiCounter(QObject):
    """Récepteur vivant sur le thread GUI, comme MainWindow."""

    def __init__(self):
        super().__init__()
        self.count = 0

    def on_data(self, pose, joints, speed):
        self.count += 1


def test_gui_thread_load_is_bounded_by_robot_rate(qapp, monkeypatch):
    """Charge réelle : thread de réception + boucle d'événements Qt pendant 1 s.

    Sans cadence, la boucle publiait autant qu'elle pouvait (bien plus que les
    500 paquets/s du robot) et chaque publication devenait un événement à
    traiter sur le thread GUI.
    """
    _patch_interface(monkeypatch, RealTimeReceive())
    counter = _GuiCounter()
    worker = robot_workers.RTDEReceiveWorker("ip")
    worker.data_updated.connect(counter.on_data)

    duration_s = 1.0
    worker.start()
    try:
        t0 = time.perf_counter()
        while time.perf_counter() - t0 < duration_s:
            qapp.processEvents()
    finally:
        worker.stop()
    qapp.processEvents()

    per_second = counter.count / duration_s
    print(f"\nGUI-thread data_updated callbacks: {per_second:.0f}/s")
    assert per_second <= 1.2 * ROBOT_RATE_HZ
    assert per_second >= 0.3 * ROBOT_RATE_HZ  # les données arrivent toujours
