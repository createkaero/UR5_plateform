"""MainWindow : les slots d'une séquence ne restent branchés que pendant qu'elle tourne.

Avant, chaque séquence lancée restait connectée aux signaux de données
jusqu'à la fermeture de l'application ; ses slots s'exécutaient sur le
thread GUI à chaque échantillon, et l'interface ralentissait un peu plus à
chaque calibration ou mesure.

Séquences et workers sont de vrais QThread / QObject : la fin d'une séquence
arrive sur le thread GUI comme un signal en file d'attente, comme dans
l'application.
"""

from fakes import FakeLoadcellWorker
from fakes import FakeReceiveWorker
from PyQt6.QtCore import QThread
import pytest
import threading


class GatedSequence(QThread):
    """Séquence dont run() attend qu'on la libère."""

    def __init__(self):
        super().__init__()
        self.gate = threading.Event()
        self.tcp_calls = 0
        self.reading_calls = 0

    def on_tcp(self, pose, joints, speed):
        self.tcp_calls += 1

    def on_reading(self, data):
        self.reading_calls += 1

    def run(self):
        self.gate.wait(5.0)

    def finish(self, qapp):
        self.gate.set()
        assert self.wait(5000)
        qapp.processEvents()  # livre le finished en file d'attente
        self.gate.clear()


@pytest.fixture
def win(qapp, monkeypatch):
    from ur5_plateform.ui import main_window

    warnings = []
    monkeypatch.setattr(
        main_window.QMessageBox,
        "warning",
        lambda parent, title, text, *a, **k: warnings.append(text),
    )
    w = main_window.MainWindow()
    w.test_warnings = warnings
    w.receive_worker = FakeReceiveWorker()
    w.loadcell_worker = FakeLoadcellWorker()
    yield w
    w.deleteLater()


def _pulse(win):
    win.receive_worker.data_updated.emit([0] * 6, [0] * 6, [0] * 6)
    win.loadcell_worker.reading_updated.emit((0.0,) * 6)


def test_robot_slot_connected_only_while_running(win, qapp):
    seq = GatedSequence()
    win._start_sequence(seq)

    _pulse(win)
    assert (seq.tcp_calls, seq.reading_calls) == (1, 0)

    seq.finish(qapp)
    _pulse(win)
    assert seq.tcp_calls == 1
    assert win._sequence_links == {}


def test_loadcell_slot_connected_only_while_running(win, qapp):
    seq = GatedSequence()
    win._start_sequence(seq, loadcell=True)

    _pulse(win)
    assert (seq.tcp_calls, seq.reading_calls) == (1, 1)

    seq.finish(qapp)
    _pulse(win)
    assert (seq.tcp_calls, seq.reading_calls) == (1, 1)


def test_finished_sequences_do_not_accumulate(win, qapp):
    seqs = [GatedSequence() for _ in range(5)]
    for seq in seqs:
        win._start_sequence(seq, loadcell=True)
        seq.finish(qapp)

    _pulse(win)
    assert all(s.tcp_calls == 0 and s.reading_calls == 0 for s in seqs)


def test_calibration_restart_keeps_one_set_of_connections(win, qapp):
    """2e passe : même thread relancé ; la fin de la 1re passe arrive après."""
    seq = GatedSequence()
    win._start_sequence(seq, loadcell=True)

    # Fin de la 1re passe, sans traiter les événements : le finished reste
    # en file d'attente pendant le redémarrage (cas des boîtes de dialogue
    # modales et des tests où elles sont remplacées).
    seq.gate.set()
    assert seq.wait(5000)
    seq.gate.clear()
    win._start_sequence(seq, loadcell=True)
    qapp.processEvents()  # finished de la 1re passe, traité en retard

    _pulse(win)
    assert (seq.tcp_calls, seq.reading_calls) == (1, 1)  # ni perdu ni doublé

    seq.finish(qapp)
    _pulse(win)
    assert (seq.tcp_calls, seq.reading_calls) == (1, 1)


def test_late_finished_while_running_again_is_ignored(win, qapp):
    """Un finished livré alors que le thread a redémarré ne déconnecte rien."""
    seq = GatedSequence()
    win._start_sequence(seq, loadcell=True)
    assert seq.isRunning()

    seq.finished.emit()  # livraison tardive, simulée sur le thread GUI

    _pulse(win)
    assert (seq.tcp_calls, seq.reading_calls) == (1, 1)
    seq.finish(qapp)


@pytest.mark.parametrize(
    "missing, loadcell",
    [("receive_worker", False), ("receive_worker", True), ("loadcell_worker", True)],
)
def test_sequence_not_started_without_its_data_source(win, missing, loadcell):
    """Sans données, la séquence ferait bouger le robot pour finir en erreur."""
    setattr(win, missing, None)
    seq = GatedSequence()

    win._start_sequence(seq, loadcell=loadcell)

    assert not seq.isRunning()
    assert len(win.test_warnings) == 1
    assert win._sequence_links == {}


def test_worker_replaced_during_sequence(win, qapp):
    """Reconnexion robot pendant une séquence : l'ancien worker est détruit."""
    seq = GatedSequence()
    win._start_sequence(seq)
    old = win.receive_worker
    win.receive_worker = FakeReceiveWorker()
    old.deleteLater()
    qapp.sendPostedEvents(None, 0)  # DeferredDelete
    qapp.processEvents()

    seq.finish(qapp)  # la déconnexion de l'ancien signal ne doit pas lever

    assert win._sequence_links == {}
