"""loadcell.py : session M8128 de LoadcellWorker et filtre Butterworth hors ligne."""

from PyQt6.QtCore import QCoreApplication
from collections.abc import Callable
from collections.abc import Iterator
from fake_m8128 import FakeM8128
from fake_m8128 import values_for
from numpy.testing import assert_allclose
from typing import Any
from typing import TextIO
from ur5_plateform import m8128
from ur5_plateform.config import CUTOFF_HZ
from ur5_plateform.config import FS_LOADCELL
from ur5_plateform.loadcell import LoadcellWorker
from ur5_plateform.loadcell import low_pass_filter
from ur5_plateform.loadcell_processing import CsvRecorder
import csv
import io
import numpy as np
import pytest
import time

VALUES = (1.5, -2.25, 9.75, 0.125, -0.5, 3.0)  # exactement représentables en float32


@pytest.fixture
def box(monkeypatch) -> Iterator[FakeM8128]:
    monkeypatch.setattr(m8128, "DRAIN_QUIET_S", 0.05)
    box = FakeM8128(rate_hz=1000)
    yield box
    box.close()


def run_worker(
    qapp: QCoreApplication,
    box: FakeM8128 | type,
    *,
    until: Callable[[LoadcellWorker, dict[str, Any]], object],
    timeout_s: float = 5.0,
    record: TextIO | None = None,
) -> tuple[LoadcellWorker, dict[str, Any]]:
    """Démarre un vrai LoadcellWorker sur le faux boîtier jusqu'à until(worker, got)."""
    worker = LoadcellWorker("127.0.0.1", box.port)
    got: dict[str, Any] = {"ok": 0, "failed": []}
    worker.connected_ok.connect(lambda: got.__setitem__("ok", got["ok"] + 1))
    worker.connection_failed.connect(got["failed"].append)
    if record is not None:  # chaque échantillon dans le CSV
        assert worker.start_recording(CsvRecorder(record))
    worker.start()
    t0 = time.monotonic()
    while not until(worker, got) and time.monotonic() - t0 < timeout_s:
        qapp.processEvents()
        time.sleep(0.005)
    return worker, got


def samples(worker: LoadcellWorker) -> int:
    return worker.latest.n if worker.latest is not None else 0


class KeepOpen(io.StringIO):
    closed_by_worker: bool

    def close(self) -> None:
        self.closed_by_worker = True


def test_processes_and_records_every_validated_sample_in_order(qapp, box) -> None:
    box.skip = {65534, 3}  # deux paquets perdus, dont un juste avant le bouclage
    box.garbage_every = 5  # octets parasites qui cassent une trame
    csv_file = KeepOpen()

    worker, got = run_worker(
        qapp, box, until=lambda w, g: samples(w) >= 300, record=csv_file
    )
    worker.stop_polling()
    qapp.processEvents()

    assert got["ok"] == 1 and got["failed"] == []
    latest = worker.latest
    assert latest is not None
    rows = list(csv.reader(io.StringIO(csv_file.getvalue())))[1:]
    fx = [float(r[1]) for r in rows]  # Fx = numéro de paquet (fake_m8128.values_for)
    assert len(fx) == latest.n >= 300
    assert fx[0] == 65530
    order = [(int(s) - 65530) % 65536 for s in fx]  # rang d'envoi, bouclage compris
    assert order == sorted(set(order))  # dans l'ordre, sans doublon
    assert not box.skip & set(fx)
    assert len(fx) == worker.tracker.packets_received
    assert latest.raw == values_for(latest.seq)
    assert csv_file.closed_by_worker  # fermé par le thread loadcell à l'arrêt
    # Chaque parasite casse une trame (SUM faux) et forme un faux en-tête
    # (longueur fausse) : une seule trame perdue, rien n'est décalé.
    assert worker.parser.length_errors == worker.parser.checksum_errors >= 1
    assert worker.tracker.packets_missed == 2 + worker.parser.checksum_errors
    assert latest.t == pytest.approx(
        (worker.tracker.packets_received + worker.tracker.packets_missed - 1) / 1000
    )


def test_publishes_latest_without_per_sample_signal(qapp, box) -> None:
    worker, _got = run_worker(qapp, box, until=lambda w, g: samples(w) >= 50)
    worker.stop_polling()

    assert not hasattr(worker, "reading_updated")
    latest = worker.latest
    assert latest is not None
    assert latest.wrench == values_for(latest.seq)  # pas de compensation
    assert latest.n >= 50


def test_session_setup_and_stop_on_disconnect(qapp, box) -> None:
    worker, _got = run_worker(qapp, box, until=lambda w, g: samples(w) >= 20)
    worker.stop_polling()

    assert box.commands[:3] == ["AT+GSD=STOP", "AT+SMPF=?", "AT+GSD"]
    assert box.stopped.wait(2), "AT+GSD=STOP non reçu à la déconnexion"
    assert worker.sample_rate_written is False
    assert not worker.isRunning()


def test_wrong_rate_is_corrected_once(qapp, box) -> None:
    box.rate_hz = 100

    worker, _got = run_worker(qapp, box, until=lambda w, g: samples(w))
    worker.stop_polling()

    assert box.commands[:5] == [
        "AT+GSD=STOP",
        "AT+SMPF=?",
        "AT+SMPF=1000",
        "AT+SMPF=?",
        "AT+GSD",
    ]
    assert box.rate_hz == 1000
    assert worker.sample_rate_written is True


def test_rate_refused_fails_connection_without_streaming(qapp, box) -> None:
    box.rate_hz = 100
    box.accept_rate = False

    worker, got = run_worker(qapp, box, until=lambda w, g: g["failed"])
    worker.wait(2000)
    qapp.processEvents()

    assert got["ok"] == 0
    assert len(got["failed"]) == 1 and "1000" in got["failed"][0]
    assert "AT+GSD" not in box.commands
    assert worker.latest is None


def test_stream_left_running_by_previous_session_is_drained(qapp, box) -> None:
    box.stream_on_connect = True  # le boîtier envoie déjà des trames

    worker, got = run_worker(qapp, box, until=lambda w, g: samples(w))
    worker.stop_polling()
    qapp.processEvents()  # connected_ok est livré par la boucle Qt

    assert got["ok"] == 1 and got["failed"] == []
    assert box.commands[:3] == ["AT+GSD=STOP", "AT+SMPF=?", "AT+GSD"]


def test_connection_refused_reports_failure_and_closes_recording(qapp) -> None:
    box = FakeM8128()
    port = box.port
    box.close()
    csv_file = KeepOpen()

    worker, got = run_worker(
        qapp,
        type("B", (), {"port": port}),
        until=lambda w, g: g["failed"],
        record=csv_file,
    )
    worker.wait(3000)

    assert got["ok"] == 0 and len(got["failed"]) == 1
    assert csv_file.closed_by_worker
    assert worker.start_recording(CsvRecorder(io.StringIO())) is False  # thread terminé


# --- Enregistrement : demandes du thread GUI appliquées sur le thread loadcell ---


def test_recording_requests_apply_in_order_and_close_previous_file() -> None:
    worker = LoadcellWorker("host", 0)
    a, b = KeepOpen(), KeepOpen()

    worker.start_recording(CsvRecorder(a))
    worker.start_recording(CsvRecorder(b))  # remplace a
    worker._apply_recorder_requests()
    assert getattr(a, "closed_by_worker", False) and not hasattr(b, "closed_by_worker")

    worker.stop_recording()
    worker._apply_recorder_requests()
    assert b.closed_by_worker
    assert worker._recorder is None


def test_stop_then_start_before_the_worker_reacts_keeps_the_new_file() -> None:
    worker = LoadcellWorker("host", 0)
    a, b = KeepOpen(), KeepOpen()
    worker.start_recording(CsvRecorder(a))
    worker._apply_recorder_requests()

    worker.stop_recording()
    worker.start_recording(CsvRecorder(b))
    worker._apply_recorder_requests()

    assert a.closed_by_worker and not hasattr(b, "closed_by_worker")
    assert worker._recorder is not None


def test_low_pass_filter_keeps_dc_and_shape() -> None:
    data = np.tile(np.array(VALUES), (2000, 1))

    out = low_pass_filter(data)

    assert out.shape == data.shape
    assert_allclose(out, data, atol=1e-9)


def test_low_pass_filter_attenuates_high_frequency() -> None:
    t = np.arange(4000) / FS_LOADCELL
    slow = np.sin(2 * np.pi * 0.5 * t)
    fast = np.sin(2 * np.pi * 20 * CUTOFF_HZ * t)
    data = np.column_stack([slow + fast] * 6)

    out = low_pass_filter(data)

    middle = slice(500, -500)  # ignore les effets de bord
    assert_allclose(out[middle], data[middle] - fast[middle, None], atol=0.02)


def test_recording_from_the_box_runs_through_offline_analysis(
    qapp, box, tmp_path
) -> None:
    """Sans matériel : enregistrer, puis lancer analyses.py sur le fichier."""
    from ur5_plateform import analyses
    import pandas as pd

    path = tmp_path / "rec.csv"
    with open(path, "w", newline="") as f:  # le worker le ferme aussi en s'arrêtant
        worker, _got = run_worker(
            qapp, box, until=lambda w, g: samples(w) >= 1500, record=f
        )
        worker.stop_polling()

    df = pd.read_csv(path)
    assert (df["timestamp"].diff().dropna() >= 1_000_000).all()  # 1 ms, trous possibles
    assert df["pc_time_ns"].is_monotonic_increasing
    analyses.analyse_loadcell(str(path), str(tmp_path), 8.8, 1.2, 0.1, 0.1, 0.1)
    filtered = pd.read_csv(tmp_path / "rec_loadcell_filtre.csv")
    assert len(filtered) == len(df) >= 1500
    assert filtered["t"].iloc[1] == pytest.approx(0.001)
