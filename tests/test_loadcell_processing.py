"""loadcell_processing.py : compensation, enregistrement CSV, filtre et historique d'affichage."""

from conftest import random_rotation
from numpy.testing import assert_allclose
from scipy.spatial.transform import Rotation as R
from ur5_plateform import analyses
from ur5_plateform import config
from ur5_plateform.compensation import CalibrationSettings
from ur5_plateform.compensation import CompensationConfig
from ur5_plateform.compensation import GravityModel
from ur5_plateform.loadcell_processing import CSV_HEADER
from ur5_plateform.loadcell_processing import CsvRecorder
from ur5_plateform.loadcell_processing import FirstOrderLowPass
from ur5_plateform.loadcell_processing import TrailHistory
from ur5_plateform.loadcell_processing import compensate
from ur5_plateform.loadcell_processing import process
from ur5_plateform.m8128 import Frame
from ur5_plateform.robot_state import RobotState
import csv
import dataclasses
import io
import math
import numpy as np
import pandas as pd
import pytest

EMPTY = GravityModel(
    b_f=np.array([1.5, -0.7, 3.2]),
    w=np.array([0.0, 0.0, -9.81 * 0.40]),
    b_t=np.array([0.05, -0.12, 0.02]),
    r=np.array([0.0, 0.001, 0.015]),
)
PAYLOAD = GravityModel(
    b_f=np.array([0.01, 0.02, -0.03]),
    w=np.array([0.0, 0.0, -9.81 * 1.25]),
    b_t=np.array([0.001, 0.0, -0.002]),
    r=np.array([0.006, -0.010, 0.060]),
)


# --- Ancienne implémentation (copie de MainWindow, commit 79e4410) ---


class LegacyMainWindow:
    """Copie conforme de MainWindow._on_loadcell_reading / _compensate /
    _on_loadcell_tare_requested / _on_loadcell_record_toggled avant extraction.
    Seule différence : l'horloge (time.perf_counter_ns) est injectée.
    """

    def __init__(self, clock):
        self.clock = clock
        self.pose = [0, 0, 0, 0, 0, 0]
        self.speed = [0, 0, 0, 0, 0, 0]
        self.csv_file = None
        self.csv_writer = None
        self.recording = False
        self.loadcell_tare = [0] * 6
        self.last_raw_loadcell_reading = None
        self.high_frequency = False
        self.b_f, self.w, self.b_t, self.r = 0, 0, 0, 0
        self.b_f_2, self.w_2, self.b_t_2, self.r_2 = 0, 0, 0, 0
        self.last_perf_counter = 0
        self.cog_measured = None
        self.calib_settings = CalibrationSettings()
        self._latest_tared = None

    def _on_loadcell_reading(self, reading):
        self.last_raw_loadcell_reading = reading
        if self.pose is None or not any(self.loadcell_tare):
            tared = tuple(reading)
        else:
            tared = self._compensate(reading)
        tared = tuple(self.calib_settings.add_offsets(tared))
        self._latest_tared = tared
        if self.recording and self.csv_writer is not None:
            now = self.clock()
            if not self.high_frequency:
                if now - self.last_perf_counter >= 10_000_000:
                    self.csv_writer.writerow([now, *tared, *self.pose, *self.speed])
                    self.last_perf_counter = now
            else:
                self.csv_writer.writerow([now, *tared, *self.pose, *self.speed])
                self.last_perf_counter = now

    def _compensate(self, reading):
        reading = np.asarray(reading, dtype=float)
        Rlc = config.DEFAULT_R_LC_TO_TCP
        R_bt = R.from_rotvec(self.pose[3:6]).as_matrix()
        r_ref = self.calib_settings.reference_point_tcp(self.cog_measured, Rlc, R_bt)
        F = Rlc @ reading[:3]
        M = Rlc @ reading[3:6]
        g1 = R_bt.T @ self.w
        g2 = R_bt.T @ self.w_2
        F = F - Rlc @ self.b_f - g1
        M = M - Rlc @ self.b_t - np.cross(Rlc @ self.r, g1)
        F = F - Rlc @ self.b_f_2 - g2
        M = M - Rlc @ self.b_t_2 - np.cross(Rlc @ self.r_2, g2)
        M = M - np.cross(r_ref, F)
        F_world = R_bt @ F
        M_world = R_bt @ M
        return tuple(np.concatenate([F_world, M_world]))

    def _on_loadcell_tare_requested(self):
        if self.last_raw_loadcell_reading is not None:
            self.loadcell_tare = list(self.last_raw_loadcell_reading)

    def start_recording(self, file):
        self.csv_file = file
        self.csv_writer = csv.writer(self.csv_file)
        self.csv_writer.writerow(
            ["timestamp", "Fx", "Fy", "Fz", "Mx", "My", "Mz", "X", "Y", "Z",
             "Rx", "Ry", "Rz", "Vx", "Vy", "Vz", "Vrx", "Vry", "Vrz"]
        )
        self.recording = True


class NewWorkerPath:
    """Même interface, branchée sur le vrai traitement par échantillon du
    thread loadcell (LoadcellWorker._handle_sample)."""

    def __init__(self, clock, monkeypatch):
        from ur5_plateform import loadcell

        monkeypatch.setattr(loadcell.time, "perf_counter_ns", clock)
        self.pose = [0, 0, 0, 0, 0, 0]
        self.speed = [0, 0, 0, 0, 0, 0]
        self.worker = loadcell.LoadcellWorker(
            "host",
            0,
            robot_state=lambda: RobotState(0.0, tuple(self.pose), (0.0,) * 6, tuple(self.speed)),
        )
        self._seq = 0

    @property
    def high_frequency(self):
        return self.worker.high_frequency

    @high_frequency.setter
    def high_frequency(self, value):
        self.worker.high_frequency = value

    def _on_loadcell_reading(self, reading):
        self._seq += 1
        self.worker._handle_sample(self._seq / 1000, Frame(self._seq, reading))

    @property
    def _latest_tared(self):
        return self.worker.latest.wrench

    def _on_loadcell_tare_requested(self):
        self.update(active=True)

    def update(self, **changes):
        self.worker.compensation = dataclasses.replace(self.worker.compensation, **changes)

    def start_recording(self, file):
        assert self.worker.start_recording(CsvRecorder(file))
        self.worker._apply_recorder_requests()  # comme entre deux lectures du socket


def run_scenario(path, rng):
    """Suite d'événements réalistes ; retourne les lectures affichées."""
    outputs = []

    def feed(n):
        for _ in range(n):
            reading = tuple(float(v) for v in rng.normal(scale=10, size=6))
            path._on_loadcell_reading(reading)
            outputs.append(path._latest_tared)

    feed(5)  # avant calibration : lectures brutes
    settings = CalibrationSettings(offsets=rng.normal(size=6))
    set_calibration(path, settings=settings)
    feed(5)  # brut + décalages
    set_calibration(path, empty=EMPTY, payload=PAYLOAD, cog=PAYLOAD.r)
    path._on_loadcell_tare_requested()
    for _ in range(20):  # compensation, le robot bouge
        path.pose = [*rng.normal(size=3), *rng.normal(size=3)]
        path.speed = rng.normal(size=6)
        feed(3)
    for mode in ("loadcell", "custom"):
        set_calibration(
            path, settings=CalibrationSettings(ref_mode=mode, custom_point=rng.normal(size=3))
        )
        feed(5)
    return outputs


def set_calibration(path, settings=None, empty=None, payload=None, cog=None):
    if isinstance(path, NewWorkerPath):
        if settings is not None:
            path.update(settings=settings)
        if empty is not None:
            path.update(empty=empty, payload=payload, cog=cog)
    else:
        if settings is not None:
            path.calib_settings = settings
        if empty is not None:
            path.b_f, path.w, path.b_t, path.r = empty.b_f, empty.w, empty.b_t, empty.r
            path.b_f_2, path.w_2, path.b_t_2, path.r_2 = (
                payload.b_f, payload.w, payload.b_t, payload.r
            )
            path.cog_measured = cog


def make_clock(steps_ns):
    """Horloge qui avance des pas donnés à chaque appel (en boucle)."""
    state = {"t": 1_000_000_000, "i": 0}

    def clock():
        state["t"] += steps_ns[state["i"] % len(steps_ns)]
        state["i"] += 1
        return state["t"]

    return clock


@pytest.mark.parametrize("high_frequency", [False, True])
def test_worker_reading_path_matches_legacy(monkeypatch, high_frequency):
    steps = [2_500_000, 4_000_000, 12_000_000, 1_000_000, 10_000_000]
    old = LegacyMainWindow(make_clock(steps))
    new = NewWorkerPath(make_clock(steps), monkeypatch)
    old_csv, new_csv = io.StringIO(), io.StringIO()
    old.start_recording(old_csv)
    new.start_recording(new_csv)
    old.high_frequency = high_frequency
    new.high_frequency = high_frequency

    old_out = run_scenario(old, np.random.default_rng(7))
    new_out = run_scenario(new, np.random.default_rng(7))

    assert_allclose(np.array(new_out), np.array(old_out), rtol=1e-12, atol=1e-12)
    assert new_csv.getvalue() == old_csv.getvalue()
    assert new_csv.getvalue().count("\n") > 10  # le scénario écrit bien des lignes


# --- process / compensate ---


def test_raw_reading_passes_through_before_activation():
    out = process((1.0, 2.0, 3.0, 4.0, 5.0, 6.0), [0, 0, 0, 0.1, 0.2, 0.3], CompensationConfig())
    assert out == (1.0, 2.0, 3.0, 4.0, 5.0, 6.0)
    assert isinstance(out, tuple)
    assert all(type(v) is float for v in out)


def test_offsets_added_before_activation():
    cfg = CompensationConfig(settings=CalibrationSettings(offsets=np.arange(6.0)))
    out = process((1.0,) * 6, [0] * 6, cfg)
    assert_allclose(out, np.arange(6.0) + 1)


def test_active_config_compensates(rng):
    cfg = CompensationConfig(empty=EMPTY, payload=PAYLOAD, cog=PAYLOAD.r)
    pose = [0.2, 0.1, 0.8, 0.3, -0.2, 0.1]
    reading = tuple(rng.normal(size=6))

    raw = process(reading, pose, cfg)
    compensated = process(reading, pose, dataclasses.replace(cfg, active=True))

    assert raw == reading
    assert_allclose(compensated, compensate(reading, pose, cfg))
    assert not np.allclose(compensated, reading)


def test_compensation_uses_the_config_rotation(rng):
    """La rotation vient de la calibration, plus d'un global modifié en place."""
    cfg = CompensationConfig(empty=EMPTY, payload=PAYLOAD, active=True)
    pose = [0, 0, 0, 0.3, -0.2, 0.1]
    reading = tuple(rng.normal(size=6))

    before = compensate(reading, pose, cfg)
    after = compensate(reading, pose, dataclasses.replace(cfg, R_lc_to_tcp=random_rotation(rng)))

    assert not np.allclose(before, after)
    assert_allclose(cfg.R_lc_to_tcp, config.DEFAULT_R_LC_TO_TCP)


def test_config_is_immutable_and_defaults_are_not_shared():
    a, b = CompensationConfig(), CompensationConfig()
    with pytest.raises(dataclasses.FrozenInstanceError):
        a.active = True
    a.R_lc_to_tcp[0, 0] = 5.0
    assert b.R_lc_to_tcp[0, 0] != 5.0
    assert config.DEFAULT_R_LC_TO_TCP[0, 0] != 5.0

# --- CsvRecorder ---


def test_csv_header_matches_what_analyses_reads():
    required = ["timestamp", *analyses.CHANNELS, *analyses.ROBOT_COLUMNS]
    assert set(required) <= set(CSV_HEADER)
    assert len(CSV_HEADER) == len(set(CSV_HEADER))


def test_recorder_limits_to_100_hz():
    buf = io.StringIO()
    rec = CsvRecorder(buf)
    t0 = 5_000_000_000
    times = [t0, t0 + 9_999_999, t0 + 10_000_000, t0 + 15_000_000, t0 + 20_000_000]

    written = [rec.record(t, (0,) * 6, (0,) * 6, (0,) * 6) for t in times]

    assert written == [True, False, True, False, True]
    rows = list(csv.reader(io.StringIO(buf.getvalue())))
    assert rows[0] == CSV_HEADER
    assert [int(r[0]) for r in rows[1:]] == [times[0], times[2], times[4]]


def test_recorder_high_frequency_writes_every_reading():
    buf = io.StringIO()
    rec = CsvRecorder(buf)
    times = [1_000, 2_000, 3_000]
    assert all(rec.record(t, (0,) * 6, (0,) * 6, (0,) * 6, high_frequency=True) for t in times)
    assert buf.getvalue().count("\n") == 4


def test_recorder_rate_limit_counts_from_last_written_row():
    """Après une ligne haute fréquence, la limite 100 Hz repart de cette ligne."""
    rec = CsvRecorder(io.StringIO())
    t0 = 5_000_000_000
    assert rec.record(t0, (0,) * 6, (0,) * 6, (0,) * 6, high_frequency=True)
    assert not rec.record(t0 + 5_000_000, (0,) * 6, (0,) * 6, (0,) * 6)
    assert rec.record(t0 + 10_000_000, (0,) * 6, (0,) * 6, (0,) * 6)


def test_recorded_file_is_readable_by_analyses(tmp_path):
    path = tmp_path / "loadcell.csv"
    rec = CsvRecorder.open(path)
    for i in range(3):
        wrench = tuple(np.float64(v) for v in range(i, i + 6))
        rec.record(1_000_000_000 + i * 20_000_000, wrench, [0.1] * 6, [0.2] * 6)
    rec.close()

    df = pd.read_csv(path)

    assert list(df.columns) == CSV_HEADER
    assert len(df) == 3
    assert_allclose(df[list(analyses.CHANNELS)].iloc[2], range(2, 8))
    assert_allclose(df["Vrz"], 0.2)


# --- FirstOrderLowPass ---


def legacy_low_pass(state, reading, hz, cutoff=5.0):
    """Copie de LoadcellPage.low_pass_filter (état = dict canal -> valeur)."""
    dt = 1.0 / hz
    rc = 1.0 / (2.0 * math.pi * cutoff)
    alpha = dt / (rc + dt)
    filtered = []
    for channel, value in zip(["Fx", "Fy", "Fz", "Mx", "My", "Mz"], reading):
        previous = state[channel]
        if previous is None:
            filtered_value = value
        else:
            filtered_value = previous + alpha * (value - previous)
        state[channel] = filtered_value
        filtered.append(filtered_value)
    return filtered


@pytest.mark.parametrize("hz", [100, 400])
def test_low_pass_matches_legacy(rng, hz):
    f = FirstOrderLowPass(5.0)
    state = {c: None for c in ["Fx", "Fy", "Fz", "Mx", "My", "Mz"]}
    for _ in range(100):
        reading = tuple(rng.normal(size=6))
        assert f(reading, hz) == legacy_low_pass(state, reading, hz)


def test_low_pass_first_sample_passes_through():
    assert FirstOrderLowPass(5.0)((1, 2, 3, 4, 5, 6), 100) == [1, 2, 3, 4, 5, 6]


def test_low_pass_step_response_time_constant():
    """Après tau = 1 / (2 pi fc), la réponse à un échelon atteint ~63 %."""
    hz, fc = 1000, 5.0
    f = FirstOrderLowPass(fc)
    f((0.0,) * 6, hz)
    n_tau = round(hz / (2 * math.pi * fc))
    for _ in range(n_tau):
        out = f((1.0,) * 6, hz)
    assert out[0] == pytest.approx(1 - math.exp(-1), abs=0.01)


def test_low_pass_reset():
    f = FirstOrderLowPass(5.0)
    f((0.0,) * 6, 100)
    f.reset()
    assert f((7.0,) * 6, 100) == [7.0] * 6


# --- TrailHistory ---


def test_trail_keeps_last_values_and_increasing_index():
    t = TrailHistory(["a", "b"], length=3)
    for i in range(5):
        t.append((i, 10 * i))

    assert t.x == [3, 4, 5]
    assert t.series == {"a": [2, 3, 4], "b": [20, 30, 40]}
    assert t.sample_index == 5
