"""MainWindow : tout appel à rtde_c depuis le thread GUI passe par rtde_lock.

RTDEControlInterface n'est pas thread-safe : le watchdog (ConnectWorker),
les séquences et les ActionWorker l'utilisent depuis d'autres threads.
Le thread GUI ne doit jamais attendre le verrou indéfiniment non plus.
"""

import pytest
import threading
import time


class LockCheckingRtde:
    """Faux rtde_c : note chaque appel et si rtde_lock était pris à ce moment."""

    def __init__(self, lock):
        self.lock = lock
        self.calls = []  # (nom, verrou pris)
        self.connected = True
        self.status = 0b0011  # bit 1 : programme en cours

    def _call(self, name, result=None):
        self.calls.append((name, self.lock.locked()))
        return result

    def isConnected(self):
        return self._call("isConnected", self.connected)

    def getRobotStatus(self):
        return self._call("getRobotStatus", self.status)

    def teachMode(self):
        return self._call("teachMode", True)

    def endTeachMode(self):
        return self._call("endTeachMode", True)

    def setTcp(self, pose):
        return self._call("setTcp", True)

    def disconnect(self):
        return self._call("disconnect")

    def getInverseKinematics(self, pose):
        return self._call("getInverseKinematics", [0.0] * 6)

    def isPoseWithinSafetyLimits(self, pose):
        return self._call("isPoseWithinSafetyLimits", False)

    def isJointsWithinSafetyLimits(self, joints):
        return self._call("isJointsWithinSafetyLimits", False)


@pytest.fixture
def win(qapp, monkeypatch):
    from ur5_plateform.ui import main_window

    messages = []
    for kind in ("warning", "critical"):
        monkeypatch.setattr(
            main_window.QMessageBox,
            kind,
            lambda parent, title, text, *a, **k: messages.append(text),
        )
    w = main_window.MainWindow()
    w.ui_timer.stop()
    w.health_timer.stop()
    w.rtde_c = LockCheckingRtde(w.rtde_lock)
    w.messages = messages
    monkeypatch.setattr(w, "RTDE_LOCK_TIMEOUT_S", 0.05)
    yield w
    w.rtde_c = None
    w.deleteLater()


def gui_actions(win):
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
def test_gui_thread_calls_hold_the_lock(win, action):
    gui_actions(win)[action]()

    assert win.rtde_c.calls, "aucun appel à rtde_c"
    assert all(held for _, held in win.rtde_c.calls), win.rtde_c.calls
    assert not win.rtde_lock.locked()  # relâché ensuite


def test_connection_loss_disconnects_under_the_lock(win):
    rtde = win.rtde_c

    win._handle_connection_lost()

    assert rtde.calls == [("disconnect", True)]
    assert win.rtde_c is None
    assert not win.rtde_lock.locked()


def other_thread_holds_lock(win):
    """Un autre thread garde le verrou (commande bloquée) jusqu'à release.set()."""
    held, release = threading.Event(), threading.Event()

    def hold():
        with win.rtde_lock:
            held.set()
            release.wait(5)

    t = threading.Thread(target=hold, daemon=True)
    t.start()
    assert held.wait(2)
    return release, t


def test_health_check_skips_when_lock_is_busy(win, monkeypatch):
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
def test_user_action_reports_busy_robot_instead_of_freezing(win, action):
    release, t = other_thread_holds_lock(win)
    try:
        gui_actions(win)[action]()
    finally:
        release.set()
        t.join(2)

    assert win.rtde_c.calls == []
    assert len(win.messages) == 1 and "occupé" in win.messages[0]


def test_ik_move_reports_busy_robot(win):
    release, t = other_thread_holds_lock(win)
    try:
        gui_actions(win)["IK"]()
    finally:
        release.set()
        t.join(2)

    assert win.rtde_c.calls == []
    assert "occupé" in win.statusBar().currentMessage()


def test_unhealthy_robot_is_still_detected(win):
    win.rtde_c.connected = False

    assert win._check_connection_health() is False
    assert win.connection_lost
