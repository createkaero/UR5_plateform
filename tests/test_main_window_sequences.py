"""MainWindow : démarrage des séquences et sources de données.

Les séquences lisent elles-mêmes le dernier état robot (et la dernière
lecture loadcell pour la calibration) ; MainWindow ne leur relaie plus rien
par signal. Il vérifie les préconditions (données, mode freehand) et montre
les erreurs signalées par failed.

Les séquences sont de vrais QThread : failed arrive sur le thread GUI comme
un signal en file d'attente, comme dans l'application.
"""

from PyQt6.QtCore import QCoreApplication
from collections.abc import Iterator
from fakes import FakeLoadcellWorker
from fakes import FakeReceiveWorker
from ur5_plateform.robot_state import RobotState
from ur5_plateform.sequences import RobotSequence
from ur5_plateform.sequences import SequenceError
from ur5_plateform.ui.main_window import MainWindow
import pytest
import threading


class FailingSequence(RobotSequence):
    runs: int

    def __init__(self) -> None:
        super().__init__(rtde_c=None, lock=threading.Lock())  # verrou jamais pris
        self.runs = 0

    def run_sequence(self) -> None:
        self.runs += 1
        raise SequenceError(f"échec {self.runs}")


@pytest.fixture
def shown_warnings(monkeypatch) -> list[str]:
    """Textes des QMessageBox.warning affichés (aucune fenêtre ne s'ouvre)."""
    from ur5_plateform.ui import main_window

    warnings: list[str] = []
    monkeypatch.setattr(
        main_window.QMessageBox,
        "warning",
        lambda parent, title, text, *a, **k: warnings.append(text),
    )
    return warnings


@pytest.fixture
def win(qapp, monkeypatch, shown_warnings) -> Iterator[MainWindow]:
    from ur5_plateform.ui import main_window

    w = main_window.MainWindow()
    w.ui_timer.stop()
    # Faux workers (sans thread) à la place des vrais : même interface vue par MainWindow
    monkeypatch.setattr(w, "receive_worker", FakeReceiveWorker())
    monkeypatch.setattr(w, "loadcell_worker", FakeLoadcellWorker())
    yield w
    w.deleteLater()


def _run_to_end(seq: FailingSequence, qapp: QCoreApplication) -> None:
    assert seq.wait(5000)
    qapp.processEvents()  # livre les signaux en file d'attente


def test_robot_state_source_reads_the_current_worker(win) -> None:
    assert win._latest_robot_state() is None  # connecté, rien reçu

    state = RobotState.now([0.1] * 6, [0.2] * 6, [0.0] * 6)
    win.receive_worker.latest = state
    assert win._latest_robot_state() is state

    win.receive_worker = FakeReceiveWorker()  # reconnexion : nouveau worker
    assert win._latest_robot_state() is None

    win.receive_worker = None
    assert win._latest_robot_state() is None


def test_loadcell_source_reads_the_current_worker(win) -> None:
    assert win._latest_wrench_state() is None
    win.loadcell_worker.publish((1.0, 2.0, 3.0, 0.1, 0.2, 0.3), wrench=(0.0,) * 6)
    assert win._latest_wrench_state() is win.loadcell_worker.latest
    win.loadcell_worker = None
    assert win._latest_wrench_state() is None


def test_sequences_built_by_window_use_its_sources(win, monkeypatch) -> None:
    monkeypatch.setattr(win, "_start_sequence", lambda seq, **k: True)
    monkeypatch.setattr(
        "ur5_plateform.ui.main_window.QInputDialog.getDouble",
        lambda *a, **k: (1.0, True),
    )

    win._on_calibration_requested()
    win._on_inertia_requested()
    win._on_tangage_requested()

    for seq in (win.calib, win.inertia, win.aero):
        assert seq.robot_state == win._latest_robot_state
    assert win.calib.wrench_state == win._latest_wrench_state


@pytest.mark.parametrize(
    "missing, loadcell",
    [("receive_worker", False), ("receive_worker", True), ("loadcell_worker", True)],
)
def test_sequence_not_started_without_its_data_source(
    win, missing, loadcell, shown_warnings
) -> None:
    """Sans données, la séquence ferait bouger le robot pour finir en erreur."""
    setattr(win, missing, None)
    seq = FailingSequence()

    assert win._start_sequence(seq, loadcell=loadcell) is False

    assert not seq.isRunning() and seq.runs == 0
    assert len(shown_warnings) == 1


def test_sequence_not_started_in_freehand_mode(win, shown_warnings) -> None:
    """isSteady() est toujours faux en mode freehand : la séquence ne finirait pas."""
    win.jog_page.freehand_active = True
    seq = FailingSequence()

    assert win._start_sequence(seq) is False

    assert not seq.isRunning() and seq.runs == 0
    assert len(shown_warnings) == 1


def test_failure_is_shown_once_per_run_even_after_restart(
    win, qapp, shown_warnings
) -> None:
    """La calibration relance le même objet : un seul message par échec."""
    seq = FailingSequence()

    assert win._start_sequence(seq)
    _run_to_end(seq, qapp)
    assert win._start_sequence(seq)
    _run_to_end(seq, qapp)

    assert shown_warnings == ["échec 1", "échec 2"]
