"""RTDEReceiveWorker : cadence de publication et détection de perte de connexion.

Le vrai RTDEReceiveInterface est remplacé par un faux dont l'horodatage
contrôleur (getTimestamp) avance comme celui du robot : une nouvelle valeur
par paquet RTDE. Les get*() renvoient toujours le dernier paquet reçu, comme
ur_rtde, si bien qu'une boucle sans cadence republierait le même paquet en
continu.
"""

from typing import NoReturn
from ur5_plateform import robot_workers
from ur5_plateform.robot_workers import RTDEReceiveWorker
import math
import pytest
import time

ROBOT_RATE_HZ = 500


class ScriptedReceive:
    """Rejoue une liste d'horodatages ; déconnecté une fois la liste épuisée."""

    _timestamps: list[float]
    _i: int
    current: float | None  # horodatage du dernier paquet
    pose_reads: list[float | None]  # horodatage de chaque paquet lu

    def __init__(self, timestamps: list[float]) -> None:
        self._timestamps = list(timestamps)
        self._i = 0
        self.current = None
        self.pose_reads = []

    def isConnected(self) -> bool:
        return self._i < len(self._timestamps)

    def getTimestamp(self) -> float:
        self.current = self._timestamps[self._i]
        self._i += 1
        return self.current

    def getActualTCPPose(self) -> list[float | None]:
        self.pose_reads.append(self.current)
        return [self.current, 0, 0, 0, 0, 0]

    def getActualQ(self) -> list[float]:
        return [0.0] * 6

    def getActualTCPSpeed(self) -> list[float]:
        return [0.0] * 6


class RealTimeReceive:
    """Paquets à 500 Hz en temps réel, comme un UR5e."""

    pose_reads: int

    def __init__(self) -> None:
        self.pose_reads = 0

    def isConnected(self) -> bool:
        return True

    def getTimestamp(self) -> float:
        return math.floor(time.perf_counter() * ROBOT_RATE_HZ) / ROBOT_RATE_HZ

    def getActualTCPPose(self) -> list[float]:
        self.pose_reads += 1
        return [0.0] * 6

    def getActualQ(self) -> list[float]:
        return [0.0] * 6

    def getActualTCPSpeed(self) -> list[float]:
        return [0.0] * 6


def _patch_interface(
    monkeypatch: pytest.MonkeyPatch, fake: RealTimeReceive | ScriptedReceive
) -> None:
    monkeypatch.setattr(
        robot_workers.rtde_receive,
        "RTDEReceiveInterface",
        lambda ip, frequency: fake,
    )


def _collect(worker: RTDEReceiveWorker) -> dict[str, list[str]]:
    got: dict[str, list[str]] = {"lost": [], "failed": []}
    worker.connection_lost.connect(got["lost"].append)
    worker.connection_failed.connect(got["failed"].append)
    return got


def test_reads_and_publishes_once_per_new_robot_packet(qapp, monkeypatch) -> None:
    sleeps = []
    monkeypatch.setattr(robot_workers.time, "sleep", sleeps.append)
    fake = ScriptedReceive([0.000, 0.000, 0.000, 0.002, 0.002, 0.004])
    _patch_interface(monkeypatch, fake)
    worker = robot_workers.RTDEReceiveWorker("ip")

    worker.run()  # synchrone : se termine quand le faux se déconnecte

    assert fake.pose_reads == [0.000, 0.002, 0.004]
    assert len(sleeps) == 3  # attend (sans bloquer le GIL) entre deux paquets
    assert all(0 < s <= 0.002 for s in sleeps)


def test_latest_holds_the_last_packet(qapp, monkeypatch) -> None:
    monkeypatch.setattr(robot_workers.time, "sleep", lambda s: None)
    _patch_interface(monkeypatch, ScriptedReceive([0.000, 0.002, 0.002]))
    worker = robot_workers.RTDEReceiveWorker("ip")
    assert worker.latest is None

    worker.run()

    latest = worker.latest
    assert latest is not None
    assert latest.pose == (0.002, 0, 0, 0, 0, 0)
    assert isinstance(latest.joints, tuple)


def test_no_per_packet_signal(qapp) -> None:
    """Les autres threads lisent `latest` ; aucun signal par paquet vers le GUI."""
    worker = robot_workers.RTDEReceiveWorker("ip")
    assert not hasattr(worker, "data_updated")


def test_connection_loss_detected_while_no_new_packet(qapp, monkeypatch) -> None:
    monkeypatch.setattr(robot_workers.time, "sleep", lambda s: None)
    fake = ScriptedReceive([0.000] * 50)
    _patch_interface(monkeypatch, fake)
    worker = robot_workers.RTDEReceiveWorker("ip")
    got = _collect(worker)

    worker.run()

    assert fake.pose_reads == [0.000]
    assert len(got["lost"]) == 1
    assert not worker.running


def test_constructor_failure_reports_connection_failed(qapp, monkeypatch) -> None:
    def refuse(ip: str, frequency: float) -> NoReturn:
        raise RuntimeError("refused")

    monkeypatch.setattr(robot_workers.rtde_receive, "RTDEReceiveInterface", refuse)
    worker = robot_workers.RTDEReceiveWorker("ip")
    got = _collect(worker)

    worker.run()

    assert got["failed"] == ["refused"]
    assert worker.latest is None


def test_real_time_read_rate_is_bounded_by_robot_rate(qapp, monkeypatch) -> None:
    """Vrai thread pendant 1 s : l'état n'est lu qu'au rythme des paquets robot.

    Sans cadence, la boucle relisait le même paquet autant qu'elle pouvait
    (environ 89 000 fois par seconde, chacune devenant un événement sur le
    thread GUI avant que les autres threads lisent `latest`).
    """
    fake = RealTimeReceive()
    _patch_interface(monkeypatch, fake)
    worker = robot_workers.RTDEReceiveWorker("ip")

    duration_s = 1.0
    worker.start()
    try:
        t0 = time.perf_counter()
        while time.perf_counter() - t0 < duration_s:
            qapp.processEvents()
    finally:
        worker.stop()

    per_second = fake.pose_reads / duration_s
    print(f"\nrobot state reads: {per_second:.0f}/s")
    assert per_second <= 1.2 * ROBOT_RATE_HZ
    assert per_second >= 0.3 * ROBOT_RATE_HZ  # les données arrivent toujours
    assert worker.latest is not None
