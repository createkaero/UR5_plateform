"""MainWindow lit l'état robot publié (`latest`) au rythme de son timer d'affichage.

Avant, chaque paquet RTDE arrivait sur le thread GUI par data_updated pour
mettre à jour MainWindow.pose / joints / speed. Maintenant MainWindow ne
s'abonne plus à data_updated : l'affichage, la compensation et le CSV lisent
le dernier RobotState du worker.
"""

from collections.abc import Iterator
from collections.abc import Sequence
from fakes import FakeLoadcellWorker
from fakes import FakeReceiveWorker
from types import SimpleNamespace
from typing import Any
from ur5_plateform.config import ROBOT_STATE_STALE_S
from ur5_plateform.qt_signal import Signal
from ur5_plateform.robot_state import IDLE_STATE
from ur5_plateform.robot_state import RobotState
from ur5_plateform.ui.main_window import MainWindow
import dataclasses
import io
import numpy as np
import pytest
import time

POSE = (0.4, -0.2, 0.3, 0.1, 3.0, -0.2)
JOINTS = (0.1, -1.2, 1.4, -1.8, -1.6, 0.2)
SPEED = (0.01, 0.0, -0.02, 0.0, 0.1, 0.0)


class ConnectableReceiveWorker(FakeReceiveWorker):
    """Remplace RTDEReceiveWorker dans _on_connected_ok."""

    connection_lost = Signal(str)
    connection_failed = Signal(str)

    started: bool

    def __init__(self, robot_ip: str) -> None:
        super().__init__()
        self.started = False

    def start(self) -> None:
        self.started = True

    def isRunning(self) -> bool:
        return self.started


class RecordingPage:
    states: list[tuple[Sequence[float], Sequence[float]]]  # (pose, joints)

    def __init__(self) -> None:
        self.states = []

    def update_state(self, pose: Sequence[float], joints: Sequence[float]) -> None:
        self.states.append((pose, joints))


@pytest.fixture
def win(qapp) -> Iterator[MainWindow]:
    from ur5_plateform.ui import main_window

    w = main_window.MainWindow()
    w.ui_timer.stop()  # les tests appellent _on_ui_tick eux-mêmes
    w.health_timer.stop()
    yield w
    w.deleteLater()


def test_robot_state_is_immutable_and_uses_tuples() -> None:
    state = RobotState.now(list(POSE), list(JOINTS), list(SPEED))

    assert (state.pose, state.joints, state.speed) == (POSE, JOINTS, SPEED)
    with pytest.raises(dataclasses.FrozenInstanceError):
        state.pose = JOINTS  # pyrefly: ignore[read-only] - c'est ce qu'on vérifie
    assert 0 <= state.age_s() < 1.0


def test_connecting_starts_the_receive_worker(win, monkeypatch) -> None:
    from ur5_plateform.ui import main_window

    monkeypatch.setattr(main_window, "RTDEReceiveWorker", ConnectableReceiveWorker)
    win._on_connected_ok(SimpleNamespace())
    win.health_timer.stop()

    assert win.receive_worker.started
    assert win._robot_state() is IDLE_STATE  # rien de reçu encore


def test_idle_state_before_any_robot_data(win) -> None:
    assert win._robot_state() is IDLE_STATE  # pas de worker
    win.receive_worker = FakeReceiveWorker()
    assert win._robot_state() is IDLE_STATE  # worker sans données


def test_stale_robot_data_reads_as_zeros(win) -> None:
    """Connexion perdue : le dernier état reste publié mais vieillit ; la
    loadcell doit recevoir des zéros, pas une pose figée qui paraîtrait valable."""
    win.receive_worker = FakeReceiveWorker()
    fresh = RobotState.now(POSE, JOINTS, SPEED)
    win.receive_worker.latest = fresh
    assert win._robot_state() is fresh

    win.receive_worker.latest = dataclasses.replace(
        fresh, timestamp=time.monotonic() - ROBOT_STATE_STALE_S - 0.1
    )
    assert win._robot_state() is IDLE_STATE


def test_loadcell_page_warns_while_robot_data_is_missing(win) -> None:
    page = win.loadcell_page
    win.loadcell_worker = FakeLoadcellWorker()
    assert page.robot_warning_label.isHidden()

    win.loadcell_worker.publish([1.0] * 6)  # loadcell seule, pas de robot
    win._on_ui_tick()
    assert not page.robot_warning_label.isHidden()

    win.receive_worker = FakeReceiveWorker()
    win.receive_worker.latest = RobotState.now(POSE, JOINTS, SPEED)
    win.loadcell_worker.publish([1.0] * 6)
    win._on_ui_tick()
    assert page.robot_warning_label.isHidden()


def test_ui_tick_shows_latest_state_on_visible_page(win, monkeypatch) -> None:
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


def test_pages_get_no_pose_before_robot_data(win, monkeypatch) -> None:
    """Avant le premier paquet, les pages gardent « pose inconnue » (pas des zéros)."""
    from ur5_plateform.ui import main_window

    shown: list[str] = []
    monkeypatch.setattr(
        main_window.QMessageBox,
        "information",
        lambda parent, title, text, *a, **k: shown.append(text),
    )
    win._go_to_page("Jog")
    win._on_ui_tick()  # pas de worker
    win.receive_worker = FakeReceiveWorker()
    win._on_ui_tick()  # worker sans données
    win._go_to_page("Trajectory")
    win._on_ui_tick()

    assert win.jog_page.current_pose is None
    assert win.suivi_trajectoire.current_pose is None
    win._on_capture_requested()
    assert shown == ["Connecte-toi d'abord au robot."]


def test_ui_tick_hands_all_new_samples_to_the_loadcell_page(win, monkeypatch) -> None:
    got = []
    monkeypatch.setattr(
        win.loadcell_page,
        "update_samples",
        lambda t, w, draw, plot: got.append((list(t), w, draw)),
    )

    win._on_ui_tick()  # pas de worker
    win.loadcell_worker = FakeLoadcellWorker()
    win._on_ui_tick()  # aucune lecture encore
    for k in range(3):
        win.loadcell_worker.publish((1.0,) * 6, wrench=(float(k),) * 6, t=k / 1000)
    win._go_to_page("Loadcell")
    win._on_ui_tick()
    win._on_ui_tick()  # rien de nouveau
    win.loadcell_worker.publish((1.0,) * 6, wrench=(9.0,) * 6, t=0.003)
    win._go_to_page("Jog")
    win._on_ui_tick()

    assert len(got) == 2
    (t1, w1, draw1), (t2, _w2, draw2) = got
    assert t1 == [0.0, 0.001, 0.002] and w1[:, 0].tolist() == [0.0, 1.0, 2.0] and draw1
    assert t2 == [0.003] and not draw2  # page cachée : historique seulement


def test_plot_is_redrawn_every_other_tick(win, monkeypatch) -> None:
    """Graphe à 12.5 Hz (80 ms) ; les valeurs affichées restent à 25 Hz."""
    got = []
    monkeypatch.setattr(
        win.loadcell_page,
        "update_samples",
        lambda t, w, draw, plot: got.append((draw, plot)),
    )
    win.loadcell_worker = FakeLoadcellWorker()
    win._go_to_page("Loadcell")
    for k in range(6):
        win.loadcell_worker.publish((1.0,) * 6, t=k / 1000)
        win._on_ui_tick()

    assert all(draw for draw, _ in got)
    plots = [plot for _, plot in got]
    assert plots in ([True, False] * 3, [False, True] * 3)
    assert win.PLOT_EVERY_N_TICKS * win.ui_timer.interval() == 80


def test_connecting_the_loadcell_clears_the_plot(win, monkeypatch) -> None:
    """Le temps capteur repart de 0 à chaque connexion."""
    from ur5_plateform.ui import main_window

    monkeypatch.setattr(main_window.LoadcellWorker, "start", lambda self: None)
    win.loadcell_page.update_samples(np.array([5.0]), np.ones((1, 6)))

    win._on_loadcell_connect_requested("host", 4008)

    assert win.loadcell_page.history.count == 0


def test_loadcell_sample_uses_latest_pose_for_compensation_and_csv(
    win, monkeypatch
) -> None:
    """Le thread loadcell lit l'état robot de la fenêtre pour chaque échantillon."""
    from ur5_plateform.compensation import GravityModel
    from ur5_plateform.loadcell import LoadcellWorker
    from ur5_plateform.loadcell_processing import CsvRecorder
    from ur5_plateform.loadcell_processing import compensate
    from ur5_plateform.m8128 import Frame
    from ur5_plateform.ui import main_window

    created: list[LoadcellWorker] = []

    class UnstartedWorker(LoadcellWorker):
        def __init__(self, *args: Any, **kwargs: Any) -> None:
            super().__init__(*args, **kwargs)
            created.append(self)

        def start(self, *args: object, **kwargs: object) -> None:
            pass

    monkeypatch.setattr(main_window, "LoadcellWorker", UnstartedWorker)
    model = GravityModel(
        b_f=np.array([0.5, 0, 0]),
        w=np.array([0, 0, -4.0]),
        b_t=np.array([0, 0.1, 0]),
        r=np.array([0, 0, 0.02]),
    )
    win._update_compensation(
        empty=model, payload=model, active=True
    )  # dépend de la pose
    win._on_loadcell_connect_requested("host", 4008)
    (worker,) = created
    win.receive_worker = FakeReceiveWorker()
    win.receive_worker.latest = RobotState.now(POSE, JOINTS, SPEED)
    buf = io.StringIO()
    worker.start_recording(CsvRecorder(buf))
    worker._apply_recorder_requests()
    reading = (1.0, 2.0, 3.0, 0.1, 0.2, 0.3)

    worker._handle_sample(0.0, Frame(1, reading), 0)

    expected = compensate(reading, POSE, win.compensation)
    assert worker.latest is not None
    assert list(worker.latest.wrench) == pytest.approx(list(expected))
    row = buf.getvalue().splitlines()[1].split(",")
    assert [float(v) for v in row[7:13]] == pytest.approx(POSE)
    assert [float(v) for v in row[13:19]] == pytest.approx(SPEED)
