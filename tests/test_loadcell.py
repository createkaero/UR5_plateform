"""loadcell.py : session M8128 de LoadcellWorker et filtre Butterworth hors ligne."""

from fake_m8128 import FakeM8128
from fake_m8128 import values_for
from numpy.testing import assert_allclose
from ur5_plateform import m8128
from ur5_plateform.config import CUTOFF_HZ
from ur5_plateform.config import FS_LOADCELL
from ur5_plateform.loadcell import LoadcellWorker
from ur5_plateform.loadcell import low_pass_filter
import numpy as np
import pytest
import time

VALUES = (1.5, -2.25, 9.75, 0.125, -0.5, 3.0)  # exactement représentables en float32


@pytest.fixture
def box(monkeypatch):
    monkeypatch.setattr(m8128, "DRAIN_QUIET_S", 0.05)
    box = FakeM8128(rate_hz=1000)
    yield box
    box.close()


def run_worker(qapp, box, *, until, timeout_s=5.0):
    """Démarre un vrai LoadcellWorker sur le faux boîtier jusqu'à until(got)."""
    worker = LoadcellWorker("127.0.0.1", box.port)
    got = {"readings": [], "ok": 0, "failed": []}
    worker.reading_updated.connect(got["readings"].append)
    worker.connected_ok.connect(lambda: got.__setitem__("ok", got["ok"] + 1))
    worker.connection_failed.connect(got["failed"].append)
    worker.start()
    t0 = time.monotonic()
    while not until(got) and time.monotonic() - t0 < timeout_s:
        qapp.processEvents()
        time.sleep(0.005)
    return worker, got


def test_streams_validated_readings_in_order(qapp, box):
    box.skip = {65534, 3}  # deux paquets perdus, dont un juste avant le bouclage
    box.garbage_every = 5  # octets parasites qui cassent une trame

    worker, got = run_worker(qapp, box, until=lambda g: len(g["readings"]) >= 300)
    worker.stop_polling()
    qapp.processEvents()

    assert got["ok"] == 1 and got["failed"] == []
    readings = got["readings"]
    assert len(readings) >= 300
    assert readings[0] == values_for(65530)
    assert all(type(r) is tuple and len(r) == 6 for r in readings)
    assert worker.parser.checksum_errors >= 1
    # Chaque parasite casse une trame (SUM faux) et forme un faux en-tête
    # (longueur fausse) : une seule trame perdue, rien n'est décalé.
    assert worker.parser.length_errors == worker.parser.checksum_errors
    assert worker.tracker.packets_missed == 2 + worker.parser.checksum_errors
    assert worker.last_sample_time_s == pytest.approx(
        (worker.tracker.packets_received + worker.tracker.packets_missed - 1) / 1000
    )


def test_session_setup_and_stop_on_disconnect(qapp, box):
    worker, got = run_worker(qapp, box, until=lambda g: len(g["readings"]) >= 20)
    worker.stop_polling()

    assert box.commands[:3] == ["AT+GSD=STOP", "AT+SMPF=?", "AT+GSD"]
    assert box.stopped.wait(2), "AT+GSD=STOP non reçu à la déconnexion"
    assert worker.sample_rate_written is False
    assert not worker.isRunning()


def test_wrong_rate_is_corrected_once(qapp, box):
    box.rate_hz = 100

    worker, got = run_worker(qapp, box, until=lambda g: g["readings"])
    worker.stop_polling()

    assert box.commands[:5] == ["AT+GSD=STOP", "AT+SMPF=?", "AT+SMPF=1000", "AT+SMPF=?", "AT+GSD"]
    assert box.rate_hz == 1000
    assert worker.sample_rate_written is True


def test_rate_refused_fails_connection_without_streaming(qapp, box):
    box.rate_hz = 100
    box.accept_rate = False

    worker, got = run_worker(qapp, box, until=lambda g: g["failed"])
    worker.wait(2000)
    qapp.processEvents()

    assert got["ok"] == 0
    assert len(got["failed"]) == 1 and "1000" in got["failed"][0]
    assert "AT+GSD" not in box.commands
    assert got["readings"] == []


def test_stream_left_running_by_previous_session_is_drained(qapp, box):
    box.stream_on_connect = True  # le boîtier envoie déjà des trames

    worker, got = run_worker(qapp, box, until=lambda g: g["readings"])
    worker.stop_polling()

    assert got["ok"] == 1 and got["failed"] == []
    assert box.commands[:3] == ["AT+GSD=STOP", "AT+SMPF=?", "AT+GSD"]


def test_connection_refused_reports_failure(qapp):
    box = FakeM8128()
    port = box.port
    box.close()

    worker, got = run_worker(qapp, type("B", (), {"port": port}), until=lambda g: g["failed"])
    worker.wait(3000)

    assert got["ok"] == 0 and len(got["failed"]) == 1

def test_low_pass_filter_keeps_dc_and_shape():
    data = np.tile(np.array(VALUES), (2000, 1))

    out = low_pass_filter(data)

    assert out.shape == data.shape
    assert_allclose(out, data, atol=1e-9)


def test_low_pass_filter_attenuates_high_frequency():
    t = np.arange(4000) / FS_LOADCELL
    slow = np.sin(2 * np.pi * 0.5 * t)
    fast = np.sin(2 * np.pi * 20 * CUTOFF_HZ * t)
    data = np.column_stack([slow + fast] * 6)

    out = low_pass_filter(data)

    middle = slice(500, -500)  # ignore les effets de bord
    assert_allclose(out[middle], data[middle] - fast[middle, None], atol=0.02)
