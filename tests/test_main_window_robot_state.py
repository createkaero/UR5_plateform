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


def test_main_window_does_not_subscribe_to_robot_data(win, monkeypatch):
    from ur5_plateform.ui import main_window

    monkeypatch.setattr(main_window, "RTDEReceiveWorker", ConnectableReceiveWorker)
    win._on_connected_ok(SimpleNamespace())
    win.health_timer.stop()

    worker = win.receive_worker
    assert worker.started
    assert worker.receivers(worker.data_updated) == 0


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

    win._on_ui_tick()  # aucune lecture encore
    win.loadcell_worker = FakeLoadcellWorker()
    win._on_loadcell_reading((1.0, 2.0, 3.0, 0.1, 0.2, 0.3))
    win._on_ui_tick()

    assert shown == [win._latest_tared]


def test_loadcell_sample_uses_latest_pose_for_compensation_and_csv(win):
    from ur5_plateform.loadcell_processing import CsvRecorder

    win.receive_worker = FakeReceiveWorker()
    win.receive_worker.latest = RobotState.now(POSE, JOINTS, SPEED)
    from ur5_plateform.compensation import GravityModel

    model = GravityModel(b_f=[0.5, 0, 0], w=[0, 0, -4.0], b_t=[0, 0.1, 0], r=[0, 0, 0.02])
    win.wrench_processor.empty = win.wrench_processor.payload = model
    win.wrench_processor.tare = [1] * 6  # compensation active (dépend de la pose)
    buf = io.StringIO()
    win.recorder = CsvRecorder(buf)
    win.recording = True
    win.high_frequency = True
    reading = (1.0, 2.0, 3.0, 0.1, 0.2, 0.3)

    win._on_loadcell_reading(reading)

    expected = win.wrench_processor.compensate(reading, POSE)
    assert list(win._latest_tared) == pytest.approx(list(expected))
    row = buf.getvalue().splitlines()[1].split(",")
    assert [float(v) for v in row[7:13]] == pytest.approx(POSE)
    assert [float(v) for v in row[13:19]] == pytest.approx(SPEED)
