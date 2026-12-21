"""MainWindow lit l'état robot publié (`latest`) au rythme de son timer d'affichage.

Avant, chaque paquet RTDE arrivait sur le thread GUI par data_updated pour
mettre à jour MainWindow.pose / joints / speed. Maintenant MainWindow ne
s'abonne plus à data_updated : l'affichage, la compensation et le CSV lisent
le dernier RobotState du worker.
"""

from fakes import FakeLoadcellWorker
from fakes import FakeReceiveWorker
from PyQt6.QtCore import pyqtSignal
from types import SimpleNamespace
from ur5_plateform.robot_state import IDLE_STATE
from ur5_plateform.robot_state import RobotState
import dataclasses
import io
import pytest

POSE = (0.4, -0.2, 0.3, 0.1, 3.0, -0.2)
JOINTS = (0.1, -1.2, 1.4, -1.8, -1.6, 0.2)
SPEED = (0.01, 0.0, -0.02, 0.0, 0.1, 0.0)


class ConnectableReceiveWorker(FakeReceiveWorker):
    """Remplace RTDEReceiveWorker dans _on_connected_ok."""

    connection_lost = pyqtSignal(str)
    connection_failed = pyqtSignal(str)

    def __init__(self, robot_ip):
        super().__init__()
        self.started = False

    def start(self):
        self.started = True

    def isRunning(self):
        return self.started


class RecordingPage:
    def __init__(self):
        self.states = []

    def update_state(self, pose, joints):
        self.states.append((pose, joints))


@pytest.fixture
def win(qapp):
    from ur5_plateform.ui import main_window

    w = main_window.MainWindow()
    w.ui_timer.stop()  # les tests appellent _on_ui_tick eux-mêmes
    w.health_timer.stop()
    yield w
    w.deleteLater()


def test_robot_state_is_immutable_and_uses_tuples():
    state = RobotState.now(list(POSE), list(JOINTS), list(SPEED))

    assert (state.pose, state.joints, state.speed) == (POSE, JOINTS, SPEED)
    with pytest.raises(dataclasses.FrozenInstanceError):
        state.pose = JOINTS
    assert 0 <= state.age_s() < 1.0


def test_connecting_starts_the_receive_worker(win, monkeypatch):
    from ur5_plateform.ui import main_window

    monkeypatch.setattr(main_window, "RTDEReceiveWorker", ConnectableReceiveWorker)
    win._on_connected_ok(SimpleNamespace())
    win.health_timer.stop()

    assert win.receive_worker.started
    assert win._robot_state() is IDLE_STATE  # rien de reçu encore


def test_idle_state_before_any_robot_data(win):
    assert win._robot_state() is IDLE_STATE  # pas de worker
    win.receive_worker = FakeReceiveWorker()
    assert win._robot_state() is IDLE_STATE  # worker sans données


def test_ui_tick_shows_latest_state_on_visible_page(win, monkeypatch):
    jog, traj = RecordingPage(), RecordingPage()
    monkeypatch.setattr(win.jog_page, "update_state", jog.update_state)
    monkeypatch.setattr(win.suivi_trajectoire, "update_state", traj.update_state)
    win.receive_worker = FakeReceiveWorker()
    win.receive_worker.latest = RobotState.now(POSE, JOINTS, SPEED)

    win._go_to_page("Jog")
    win._on_ui_tick()
    win._go_to_page("Trajectory")
    win._on_ui_tick()
    win._go_to_page("Loadcell")
    win._on_ui_tick()

    assert jog.states == [(POSE, JOINTS)]
    assert traj.states == [(POSE, JOINTS)]


def test_ui_tick_refreshes_loadcell_display(win, monkeypatch):
    shown = []
    monkeypatch.setattr(win.loadcell_page, "update_reading", shown.append)

    win._on_ui_tick()  # pas de worker
    win.loadcell_worker = FakeLoadcellWorker()
    win._on_ui_tick()  # aucune lecture encore
    win.loadcell_worker.publish((1.0, 2.0, 3.0, 0.1, 0.2, 0.3), wrench=(9.0,) * 6)
    win._on_ui_tick()

    assert shown == [(9.0,) * 6]


def test_loadcell_sample_uses_latest_pose_for_compensation_and_csv(win, monkeypatch):
    """Le thread loadcell lit l'état robot de la fenêtre pour chaque échantillon."""
    from ur5_plateform.compensation import GravityModel
    from ur5_plateform.loadcell import LoadcellWorker
    from ur5_plateform.loadcell_processing import CsvRecorder
    from ur5_plateform.loadcell_processing import compensate
    from ur5_plateform.m8128 import Frame
    from ur5_plateform.ui import main_window

    created = []

    class UnstartedWorker(LoadcellWorker):
        def __init__(self, *args, **kwargs):
            super().__init__(*args, **kwargs)
            created.append(self)

        def start(self):
            pass

    monkeypatch.setattr(main_window, "LoadcellWorker", UnstartedWorker)
    model = GravityModel(b_f=[0.5, 0, 0], w=[0, 0, -4.0], b_t=[0, 0.1, 0], r=[0, 0, 0.02])
    win._update_compensation(empty=model, payload=model, active=True)  # dépend de la pose
    win._on_loadcell_connect_requested("host", 4008)
    (worker,) = created
    win.receive_worker = FakeReceiveWorker()
    win.receive_worker.latest = RobotState.now(POSE, JOINTS, SPEED)
    buf = io.StringIO()
    worker.start_recording(CsvRecorder(buf))
    worker._apply_recorder_requests()
    worker.high_frequency = True
    reading = (1.0, 2.0, 3.0, 0.1, 0.2, 0.3)

    worker._handle_sample(0.0, Frame(1, reading))

    expected = compensate(reading, POSE, win.compensation)
    assert list(worker.latest.wrench) == pytest.approx(list(expected))
    row = buf.getvalue().splitlines()[1].split(",")
    assert [float(v) for v in row[7:13]] == pytest.approx(POSE)
    assert [float(v) for v in row[13:19]] == pytest.approx(SPEED)