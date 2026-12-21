"""MainWindow et le thread loadcell : configuration transmise, enregistrement confié.

Le traitement et le fichier CSV appartiennent au thread loadcell ; la
fenêtre ne fait que lui transmettre la configuration de compensation et
les demandes de début / fin d'enregistrement.
"""

from fakes import FakeLoadcellWorker
from ur5_plateform.loadcell import LoadcellWorker
from ur5_plateform.loadcell_processing import CsvRecorder
import pytest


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
    w.ui_timer.stop()
    w.test_warnings = warnings
    yield w
    w.deleteLater()


@pytest.fixture
def unstarted_workers(monkeypatch):
    """LoadcellWorker réels, mais jamais démarrés (pas de réseau)."""
    from ur5_plateform.ui import main_window

    created = []

    class Unstarted(LoadcellWorker):
        def __init__(self, *args, **kwargs):
            super().__init__(*args, **kwargs)
            created.append(self)

        def start(self):
            pass

    monkeypatch.setattr(main_window, "LoadcellWorker", Unstarted)
    return created


def start_recording(win, monkeypatch, path):
    monkeypatch.setattr(
        "ur5_plateform.ui.loadcell_page.QFileDialog.getSaveFileName",
        lambda *a, **k: (str(path), ""),
    )
    win.loadcell_page.record_btn.setEnabled(True)
    win.loadcell_page.record_btn.click()


def test_new_worker_gets_window_sources(win, unstarted_workers):
    win._update_compensation(active=True)

    win._on_loadcell_connect_requested("host", 4008)

    (worker,) = unstarted_workers
    assert worker.robot_state == win._robot_state
    assert worker.compensation is win.compensation


def test_compensation_changes_reach_running_worker(win):
    win.loadcell_worker = FakeLoadcellWorker()

    win._update_compensation(active=True)

    assert win.loadcell_worker.compensation is win.compensation
    assert win.compensation.active


def test_no_high_hz_option_left(win):
    """Le CSV reçoit toujours tous les échantillons : plus de case « High Hz »."""
    assert not hasattr(win.loadcell_page, "frequency_checkbox")
    assert not hasattr(win.loadcell_page, "on_high_frequency_changed")


def test_recording_is_handed_to_the_worker(win, monkeypatch, tmp_path):
    win.loadcell_worker = FakeLoadcellWorker()

    start_recording(win, monkeypatch, tmp_path / "a.csv")

    (recorder,) = win.loadcell_worker.recording_requests
    assert isinstance(recorder, CsvRecorder)
    assert win.recording
    recorder.close()

    win.loadcell_page.record_btn.click()  # arrêt

    assert win.loadcell_worker.recording_requests[-1] is None
    assert not win.recording


def test_recording_refused_without_running_worker(win, monkeypatch, tmp_path):
    worker = LoadcellWorker("host", 0)
    worker.run = lambda: None
    worker.start()
    assert worker.wait(2000)
    worker._apply_recorder_requests()  # rien
    worker._accepting_requests = False  # comme après la fin de run()
    win.loadcell_worker = worker

    start_recording(win, monkeypatch, tmp_path / "a.csv")

    assert not win.recording
    assert not win.loadcell_page.record_btn.isChecked()
    assert win.loadcell_page.record_status_label.text() == "Non enregistré"
    assert win.test_warnings == ["Loadcell non connectée."]


def test_unopenable_file_resets_the_page(win, monkeypatch, tmp_path):
    win.loadcell_worker = FakeLoadcellWorker()

    start_recording(win, monkeypatch, tmp_path / "missing" / "a.csv")

    assert not win.recording
    assert win.loadcell_worker.recording_requests == []
    assert win.loadcell_page.record_status_label.text() == "Non enregistré"
    assert len(win.test_warnings) == 1


def test_loadcell_failure_ends_recording_in_the_ui(win, monkeypatch, tmp_path):
    win.loadcell_worker = FakeLoadcellWorker()
    start_recording(win, monkeypatch, tmp_path / "a.csv")
    win.loadcell_worker.recording_requests[0].close()
    win.test_warnings.clear()

    win._on_loadcell_connection_failed("Connexion fermée par le capteur.")

    assert not win.recording
    assert not win.loadcell_page.record_btn.isChecked()
    assert win.test_warnings == ["Connexion fermée par le capteur."]


def test_reconnecting_ends_recording_with_the_old_worker(
    win, monkeypatch, tmp_path, unstarted_workers
):
    old = FakeLoadcellWorker()
    win.loadcell_worker = old
    start_recording(win, monkeypatch, tmp_path / "a.csv")
    old.recording_requests[0].close()

    win._on_loadcell_connect_requested("host", 4008)

    assert old.recording_requests[-1] is None  # arrêt demandé à l'ancien worker
    assert not win.recording
    assert win.loadcell_worker is unstarted_workers[0]
