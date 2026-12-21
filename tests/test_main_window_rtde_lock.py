"""MainWindow : tout appel à rtde_c depuis le thread GUI passe par rtde_lock.

RTDEControlInterface n'est pas thread-safe : le watchdog (ConnectWorker),
les séquences et les ActionWorker l'utilisent depuis d'autres threads.
Le thread GUI ne doit jamais attendre le verrou indéfiniment non plus.
"""

from collections.abc import Callable
from collections.abc import Iterator
from collections.abc import Sequence
from threading import Event
from threading import Thread
from ur5_plateform.ui.main_window import MainWindow
import pytest
import threading
import time


class LockCheckingRtde:
    """Faux rtde_c : note chaque appel et si rtde_lock était pris à ce moment."""

    lock: threading.Lock
    calls: list[tuple[str, bool]]  # (nom, verrou pris)
    connected: bool
    status: int

    def __init__(self, lock: threading.Lock) -> None:
        self.lock = lock
        self.calls = []
        self.connected = True
        self.status = 0b0011  # bit 1 : programme en cours

    def _call[T](self, name: str, result: T) -> T:
        self.calls.append((name, self.lock.locked()))
        return result

    def isConnected(self) -> bool:
        return self._call("isConnected", self.connected)

    def getRobotStatus(self) -> int:
        return self._call("getRobotStatus", self.status)

    def teachMode(self) -> bool:
        return self._call("teachMode", True)

    def endTeachMode(self) -> bool:
        return self._call("endTeachMode", True)

    def setTcp(self, pose: Sequence[float]) -> bool:
        return self._call("setTcp", True)

    def disconnect(self) -> None:
        return self._call("disconnect", None)

    def getInverseKinematics(self, pose: Sequence[float]) -> list[float]:
        return self._call("getInverseKinematics", [0.0] * 6)

    def isPoseWithinSafetyLimits(self, pose: Sequence[float]) -> bool:
        return self._call("isPoseWithinSafetyLimits", False)

    def isJointsWithinSafetyLimits(self, joints: Sequence[float]) -> bool:
        return self._call("isJointsWithinSafetyLimits", False)


@pytest.fixture
def shown_messages(monkeypatch) -> list[str]:
    """Textes des QMessageBox.warning / critical affichés (aucune fenêtre ne s'ouvre)."""
    from ur5_plateform.ui import main_window

    messages: list[str] = []
    for kind in ("warning", "critical"):
        monkeypatch.setattr(
            main_window.QMessageBox,
            kind,
            lambda parent, title, text, *a, **k: messages.append(text),
        )
    return messages


@pytest.fixture
def win(qapp, monkeypatch, shown_messages) -> Iterator[MainWindow]:
    from ur5_plateform.ui import main_window

    w = main_window.MainWindow()
    w.ui_timer.stop()
    w.health_timer.stop()
    w.rtde_c = LockCheckingRtde(w.rtde_lock)
    monkeypatch.setattr(w, "RTDE_LOCK_TIMEOUT_S", 0.05)
    yield w
    w.rtde_c = None
    w.deleteLater()


def gui_actions(win: MainWindow) -> dict[str, Callable[[], object]]:
    return {
        "health": lambda: win._check_connection_health(),
        "freehand on": lambda: win._on_freehand_toggled(True),
        "freehand off": lambda: win._on_freehand_toggled(False),
        "tcp": lambda: win._on_tcp_selected([0, 0, 0.1, 0, 0, 0]),
        "moveL check": lambda: win._on_action_requested(("moveL", [0.0] * 6, 0.1, 0.1)),
        "moveJ check": lambda: win._on_action_requested(("moveJ", [0.0] * 6, 0.1, 0.1)),
        "IK": lambda: win._on_action_requested(("IKmoveJ", [0.0] * 6, 0.1, 0.1)),
    }


ACTIONS = [
    "health",
    "freehand on",
    "freehand off",
    "tcp",
    "moveL check",
    "moveJ check",
    "IK",
]


@pytest.mark.parametrize("action", ACTIONS)
def test_gui_thread_calls_hold_the_lock(win, action) -> None:
    gui_actions(win)[action]()

    assert win.rtde_c.calls, "aucun appel à rtde_c"
    assert all(held for _, held in win.rtde_c.calls), win.rtde_c.calls
    assert not win.rtde_lock.locked()  # relâché ensuite


def test_connection_loss_disconnects_under_the_lock(win) -> None:
    rtde = win.rtde_c

    win._handle_connection_lost()

    assert rtde.calls == [("disconnect", True)]
    assert win.rtde_c is None
    assert not win.rtde_lock.locked()


def other_thread_holds_lock(win: MainWindow) -> tuple[Event, Thread]:
    """Un autre thread garde le verrou (commande bloquée) jusqu'à release.set()."""
    held, release = threading.Event(), threading.Event()

    def hold() -> None:
        with win.rtde_lock:
            held.set()
            release.wait(5)

    t = threading.Thread(target=hold, daemon=True)
    t.start()
    assert held.wait(2)
    return release, t


def test_health_check_skips_when_lock_is_busy(win, monkeypatch) -> None:
    """Contrôle toutes les 200 ms : il n'attend pas le verrou, il passe son tour."""
    monkeypatch.setattr(win, "RTDE_LOCK_TIMEOUT_S", 1.0)
    release, t = other_thread_holds_lock(win)
    try:
        t0 = time.perf_counter()
        assert win._check_connection_health() is True
        assert time.perf_counter() - t0 < 0.1
        assert win.rtde_c.calls == []
        assert not win.connection_lost
    finally:
        release.set()
        t.join(2)


@pytest.mark.parametrize("action", ["freehand on", "tcp"])
def test_user_action_reports_busy_robot_instead_of_freezing(
    win, action, shown_messages
) -> None:
    release, t = other_thread_holds_lock(win)
    try:
        gui_actions(win)[action]()
    finally:
        release.set()
        t.join(2)

    assert win.rtde_c.calls == []
    assert len(shown_messages) == 1 and "occupé" in shown_messages[0]


def test_ik_move_reports_busy_robot(win) -> None:
    release, t = other_thread_holds_lock(win)
    try:
        gui_actions(win)["IK"]()
    finally:
        release.set()
        t.join(2)

    assert win.rtde_c.calls == []
    assert "occupé" in win.statusBar().currentMessage()


def test_unhealthy_robot_is_still_detected(win) -> None:
    win.rtde_c.connected = False

    assert win._check_connection_health() is False
    assert win.connection_lost
