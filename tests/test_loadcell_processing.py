"""loadcell_processing.py : compensation, enregistrement CSV, filtre et historique d'affichage."""

from _csv import Writer
from _io import StringIO
from collections.abc import Callable
from collections.abc import Iterable
from collections.abc import Sequence
from conftest import random_rotation
from numpy import ndarray
from numpy.random._generator import Generator
from numpy.testing import assert_allclose
from numpy.typing import ArrayLike
from scipy.spatial.transform import Rotation as R
from typing import Any
from ur5_plateform import analyses
from ur5_plateform import config
from ur5_plateform.compensation import CalibrationSettings
from ur5_plateform.compensation import CompensationConfig
from ur5_plateform.compensation import GravityModel
from ur5_plateform.loadcell import LoadcellWorker
from ur5_plateform.loadcell_processing import BatchLowPass
from ur5_plateform.loadcell_processing import CSV_HEADER
from ur5_plateform.loadcell_processing import CsvRecorder
from ur5_plateform.loadcell_processing import RunningMean
from ur5_plateform.loadcell_processing import SampleRing
from ur5_plateform.loadcell_processing import block_mean
from ur5_plateform.loadcell_processing import compensate
from ur5_plateform.loadcell_processing import drain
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

    clock: Callable[[], int]
    pose: list[float]
    speed: list[float]
    csv_file: StringIO | None
    csv_writer: Writer | None
    recording: bool
    loadcell_tare: list[float]
    last_raw_loadcell_reading: Sequence[float] | None
    high_frequency: bool
    # Modèles de gravité : 0 avant la calibration, puis vecteurs (3,)
    b_f: float | ndarray
    w: float | ndarray
    b_t: float | ndarray
    r: float | ndarray
    b_f_2: float | ndarray
    w_2: float | ndarray
    b_t_2: float | ndarray
    r_2: float | ndarray
    last_perf_counter: int
    cog_measured: ndarray | None
    calib_settings: CalibrationSettings
    _latest_tared: tuple[float, ...] | None

    def __init__(self, clock: Callable[[], int]) -> None:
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

    def _on_loadcell_reading(self, reading: Sequence[float]) -> None:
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

    def _compensate(self, reading: ArrayLike) -> tuple[float, ...]:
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

    def _on_loadcell_tare_requested(self) -> None:
        if self.last_raw_loadcell_reading is not None:
            self.loadcell_tare = list(self.last_raw_loadcell_reading)

    def start_recording(self, file: StringIO) -> None:
        self.csv_file = file
        self.csv_writer = csv.writer(self.csv_file)
        self.csv_writer.writerow(
            [
                "timestamp",
                "Fx",
                "Fy",
                "Fz",
                "Mx",
                "My",
                "Mz",
                "X",
                "Y",
                "Z",
                "Rx",
                "Ry",
                "Rz",
                "Vx",
                "Vy",
                "Vz",
                "Vrx",
                "Vry",
                "Vrz",
            ]
        )
        self.recording = True


class NewWorkerPath:
    """Même interface, branchée sur le vrai traitement par échantillon du
    thread loadcell (LoadcellWorker._handle_sample)."""

    clock: Callable[[], int]  # réception, sur le thread loadcell
    pose: list[float]
    speed: list[float]
    worker: LoadcellWorker
    _seq: int

    def __init__(self, clock: Callable[[], int]) -> None:
        from ur5_plateform import loadcell

        self.clock = clock
        self.pose = [0, 0, 0, 0, 0, 0]
        self.speed = [0, 0, 0, 0, 0, 0]
        self.worker = loadcell.LoadcellWorker(
            "host",
            0,
            robot_state=lambda: RobotState(
                0.0, tuple(self.pose), (0.0,) * 6, tuple(self.speed)
            ),
        )
        self._seq = 0

    def _on_loadcell_reading(self, reading: tuple[float, ...]) -> None:
        self._seq += 1
        self.worker._handle_sample(
            self._seq / 1000, Frame(self._seq, reading), self.clock()
        )

    @property
    def _latest_tared(self) -> tuple[float, ...]:
        latest = self.worker.latest
        assert latest is not None  # appelée après _on_loadcell_reading
        return latest.wrench

    def _on_loadcell_tare_requested(self) -> None:
        self.update(active=True)

    def update(self, **changes: Any) -> None:
        self.worker.compensation = dataclasses.replace(
            self.worker.compensation, **changes
        )

    def start_recording(self, file: StringIO) -> None:
        assert self.worker.start_recording(CsvRecorder(file))
        self.worker._apply_recorder_requests()  # comme entre deux lectures du socket


def run_scenario(
    path: LegacyMainWindow | NewWorkerPath, rng: Generator
) -> list[tuple[float, ...] | None]:
    """Suite d'événements réalistes ; retourne les lectures affichées."""
    outputs = []

    def feed(n: int) -> None:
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
        path.speed = rng.normal(size=6).tolist()
        feed(3)
    for mode in ("loadcell", "custom"):
        set_calibration(
            path,
            settings=CalibrationSettings(
                ref_mode=mode, custom_point=rng.normal(size=3)
            ),
        )
        feed(5)
    return outputs


def set_calibration(
    path: LegacyMainWindow | NewWorkerPath,
    settings: CalibrationSettings | None = None,
    empty: GravityModel | None = None,
    payload: GravityModel | None = None,
    cog: ndarray | None = None,
) -> None:
    if isinstance(path, NewWorkerPath):
        if settings is not None:
            path.update(settings=settings)
        if empty is not None:
            path.update(empty=empty, payload=payload, cog=cog)
    else:
        if settings is not None:
            path.calib_settings = settings
        if empty is not None:
            assert payload is not None  # toujours fournis ensemble
            path.b_f, path.w, path.b_t, path.r = empty.b_f, empty.w, empty.b_t, empty.r
            path.b_f_2, path.w_2, path.b_t_2, path.r_2 = (
                payload.b_f,
                payload.w,
                payload.b_t,
                payload.r,
            )
            path.cog_measured = cog


def make_clock(steps_ns: list[int]) -> Callable[[], int]:
    """Horloge qui avance des pas donnés à chaque appel (en boucle)."""
    state = {"t": 1_000_000_000, "i": 0}

    def clock() -> int:
        state["t"] += steps_ns[state["i"] % len(steps_ns)]
        state["i"] += 1
        return state["t"]

    return clock


def test_worker_reading_path_matches_legacy() -> None:
    """Mêmes valeurs affichées ; CSV : chaque échantillon (comme l'ancien mode
    « High Hz »), mêmes valeurs à 9 chiffres, temps capteur + temps PC."""
    steps = [2_500_000, 4_000_000, 12_000_000, 1_000_000, 10_000_000]
    old = LegacyMainWindow(make_clock(steps))
    new = NewWorkerPath(make_clock(steps))
    old_csv, new_csv = io.StringIO(), io.StringIO()
    old.start_recording(old_csv)
    new.start_recording(new_csv)
    old.high_frequency = True

    old_out = run_scenario(old, np.random.default_rng(7))
    new_out = run_scenario(new, np.random.default_rng(7))

    assert_allclose(np.array(new_out), np.array(old_out), rtol=1e-12, atol=1e-12)
    old_rows = list(csv.reader(io.StringIO(old_csv.getvalue())))
    new_rows = list(csv.reader(io.StringIO(new_csv.getvalue())))
    assert new_rows[0] == old_rows[0] + ["pc_time_ns"]
    assert len(new_rows) == len(old_rows) == len(new_out) + 1
    old_values = np.array([[float(v) for v in r[1:19]] for r in old_rows[1:]])
    new_values = np.array([[float(v) for v in r[1:19]] for r in new_rows[1:]])
    assert_allclose(new_values, old_values, rtol=5e-9, atol=1e-300)
    # timestamp : temps capteur (1 ms par paquet) ; pc_time_ns : l'ancienne horloge
    assert [int(r[0]) for r in new_rows[1:]] == [
        i * 1_000_000 for i in range(1, len(new_out) + 1)
    ]
    assert [int(r[19]) for r in new_rows[1:]] == [int(r[0]) for r in old_rows[1:]]


# --- process / compensate ---


def test_raw_reading_passes_through_before_activation() -> None:
    out = process(
        (1.0, 2.0, 3.0, 4.0, 5.0, 6.0), [0, 0, 0, 0.1, 0.2, 0.3], CompensationConfig()
    )
    assert out == (1.0, 2.0, 3.0, 4.0, 5.0, 6.0)
    assert isinstance(out, tuple)
    assert all(type(v) is float for v in out)


def test_offsets_added_before_activation() -> None:
    cfg = CompensationConfig(settings=CalibrationSettings(offsets=np.arange(6.0)))
    out = process((1.0,) * 6, [0] * 6, cfg)
    assert_allclose(out, np.arange(6.0) + 1)


def test_active_config_compensates(rng) -> None:
    cfg = CompensationConfig(empty=EMPTY, payload=PAYLOAD, cog=PAYLOAD.r)
    pose = [0.2, 0.1, 0.8, 0.3, -0.2, 0.1]
    reading = tuple(rng.normal(size=6))

    raw = process(reading, pose, cfg)
    compensated = process(reading, pose, dataclasses.replace(cfg, active=True))

    assert raw == reading
    assert_allclose(compensated, compensate(reading, pose, cfg))
    assert not np.allclose(compensated, reading)


def test_compensation_uses_the_config_rotation(rng) -> None:
    """La rotation vient de la calibration, plus d'un global modifié en place."""
    cfg = CompensationConfig(empty=EMPTY, payload=PAYLOAD, active=True)
    pose = [0, 0, 0, 0.3, -0.2, 0.1]
    reading = tuple(rng.normal(size=6))

    before = compensate(reading, pose, cfg)
    after = compensate(
        reading, pose, dataclasses.replace(cfg, R_lc_to_tcp=random_rotation(rng))
    )

    assert not np.allclose(before, after)
    assert_allclose(cfg.R_lc_to_tcp, config.DEFAULT_R_LC_TO_TCP)


def test_config_is_immutable_and_defaults_are_not_shared() -> None:
    a, b = CompensationConfig(), CompensationConfig()
    with pytest.raises(dataclasses.FrozenInstanceError):
        a.active = True  # pyrefly: ignore[read-only] - c'est ce qu'on vérifie
    a.R_lc_to_tcp[0, 0] = 5.0
    assert b.R_lc_to_tcp[0, 0] != 5.0
    assert config.DEFAULT_R_LC_TO_TCP[0, 0] != 5.0


# --- RunningMean (moyenne de calibration) ---


def test_running_mean_none_until_window_full() -> None:
    m = RunningMean(window=4, n_channels=2)
    assert [m.add((i, -i)) for i in range(3)] == [None, None, None]
    assert m.add((3, -3)) == (1.5, -1.5)


def test_running_mean_slides_over_last_window(rng) -> None:
    m = RunningMean(window=50)
    data = rng.normal(size=(237, 6))

    out = [m.add(row) for row in data]

    assert all(v is None for v in out[:49])
    means = [v for v in out[49:] if v is not None]
    assert len(means) == len(out) - 49
    for k in (49, 50, 99, 150, 236):
        assert_allclose(
            means[k - 49], data[k - 49 : k + 1].mean(axis=0), rtol=1e-12, atol=1e-12
        )
    assert all(type(v) is float for v in means[-1])


def test_running_mean_does_not_drift() -> None:
    """Somme recalculée à chaque tour : pas d'accumulation d'arrondis."""
    m = RunningMean(window=1000, n_channels=1)
    for i in range(200_000):
        mean = m.add((1e6 if i % 2 else 1e-6,))
    assert mean is not None
    assert mean[0] == pytest.approx((1e6 + 1e-6) / 2, rel=1e-15)


def test_worker_publishes_raw_mean() -> None:
    from ur5_plateform.loadcell import LoadcellWorker

    # Décalages manuels : la lecture traitée diffère de la brute
    offsets = CalibrationSettings(offsets=np.full(6, 100.0))
    worker = LoadcellWorker(
        "host", 0, compensation=CompensationConfig(settings=offsets)
    )
    for seq in range(1, RunningMean.WINDOW + 1):
        worker._handle_sample(seq / 1000, Frame(seq, (float(seq),) * 6), 0)
        if seq == RunningMean.WINDOW - 1:
            assert worker.latest is not None and worker.latest.raw_mean is None

    latest = worker.latest
    assert latest is not None
    assert latest.raw_mean == pytest.approx(
        ((RunningMean.WINDOW + 1) / 2,) * 6
    )  # brute
    assert latest.wrench[0] == RunningMean.WINDOW + 100.0


def test_worker_queues_processed_samples_for_display() -> None:
    from ur5_plateform.loadcell import LoadcellWorker

    offsets = CalibrationSettings(offsets=np.full(6, 100.0))
    worker = LoadcellWorker(
        "host", 0, compensation=CompensationConfig(settings=offsets)
    )
    for seq in (1, 2, 3):
        worker._handle_sample(seq / 1000, Frame(seq, (float(seq),) * 6), 0)

    batch = drain(worker.display_queue)
    assert batch is not None
    t, wrench = batch
    assert_allclose(t, [0.001, 0.002, 0.003])
    assert_allclose(wrench[:, 0], [101.0, 102.0, 103.0])  # affichée = traitée


def test_display_queue_is_bounded() -> None:
    """Interface figée : l'affichage perd les plus anciens, rien d'autre."""
    from ur5_plateform.loadcell import LoadcellWorker

    worker = LoadcellWorker("host", 0)
    for seq in range(1, 5001):
        worker._handle_sample(seq / 1000, Frame(seq % 65536, (0.0,) * 6), 0)

    assert len(worker.display_queue) == 2000
    assert worker.display_queue[0][0] == pytest.approx(3.001)
    assert worker.latest is not None and worker.latest.n == 5000


# --- CsvRecorder ---


def test_csv_header_matches_what_analyses_reads() -> None:
    required = ["timestamp", *analyses.CHANNELS, *analyses.ROBOT_COLUMNS]
    assert set(required) <= set(CSV_HEADER)
    assert len(CSV_HEADER) == len(set(CSV_HEADER))


def test_recorder_writes_every_sample_with_both_times() -> None:
    buf = io.StringIO()
    rec = CsvRecorder(buf)

    for i in range(3):  # 1 ms entre deux échantillons : plus de limite à 100 Hz
        rec.record(
            i * 1_000_000, 5_000_000_000 + i * 999_000, (0.0,) * 6, (0,) * 6, (0,) * 6
        )

    rows = list(csv.reader(io.StringIO(buf.getvalue())))
    assert rows[0] == CSV_HEADER
    assert [r[0] for r in rows[1:]] == ["0", "1000000", "2000000"]
    assert [r[-1] for r in rows[1:]] == ["5000000000", "5000999000", "5001998000"]


def test_recorder_writes_nine_significant_digits() -> None:
    buf = io.StringIO()
    rec = CsvRecorder(buf)
    f32 = float(np.float32(-7.63794))  # valeur brute du M8128 (float32)
    wrench = (f32, 1 / 3, 1e-12, -123456789.123, 0.0, np.float64(2.5))

    rec.record(0, 0, wrench, (0.8, 0, 0, 0, 0, 0), (0,) * 6)

    row = buf.getvalue().splitlines()[1].split(",")
    assert row[1:7] == ["-7.63793993", "0.333333333", "1e-12", "-123456789", "0", "2.5"]
    assert float(np.float32(float(row[1]))) == f32  # relu exactement en float32
    assert row[7] == "0.8"


def test_recorded_file_is_readable_by_analyses(tmp_path) -> None:
    path = tmp_path / "loadcell.csv"
    rec = CsvRecorder.open(path)
    for i in range(3):
        wrench = tuple(np.float64(v) for v in range(i, i + 6))
        rec.record(i * 1_000_000, 7_000_000 + i, wrench, [0.1] * 6, [0.2] * 6)
    rec.close()

    df = pd.read_csv(path)

    assert list(df.columns) == CSV_HEADER
    assert len(df) == 3
    assert_allclose(df[list(analyses.CHANNELS)].iloc[2], range(2, 8))
    assert_allclose(df["Vrz"], 0.2)


# --- BatchLowPass (filtre d'affichage) ---


def legacy_low_pass(
    state: dict[str, float | None],
    reading: Iterable[float],
    hz: float,
    cutoff: float = 5.0,
) -> list[float]:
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


@pytest.mark.parametrize("hz", [100, 1000])
@pytest.mark.parametrize("sizes", [(1,), (7, 40, 1, 33)])
def test_batch_low_pass_matches_legacy_per_sample(rng, hz, sizes) -> None:
    """Découper le flux en lots ne change rien au résultat."""
    f = BatchLowPass(5.0, hz)
    state: dict[str, float | None] = {
        c: None for c in ["Fx", "Fy", "Fz", "Mx", "My", "Mz"]
    }
    data = rng.normal(size=(300, 6))
    expected = np.array([legacy_low_pass(state, row, hz) for row in data])

    out, k, i = [], 0, 0
    while k < len(data):
        n = sizes[i % len(sizes)]
        out.append(f(data[k : k + n]))
        k, i = k + n, i + 1

    assert_allclose(np.vstack(out), expected, rtol=1e-12, atol=1e-12)


def test_batch_low_pass_first_sample_passes_through() -> None:
    out = BatchLowPass(5.0, 1000)(np.array([[1, 2, 3, 4, 5, 6]], float))
    assert_allclose(out, [[1, 2, 3, 4, 5, 6]])


def test_batch_low_pass_step_response_time_constant() -> None:
    """Après tau = 1 / (2 pi fc), la réponse à un échelon atteint ~63 %."""
    hz, fc = 1000, 5.0
    f = BatchLowPass(fc, hz)
    f(np.zeros((1, 6)))
    out = f(np.ones((round(hz / (2 * math.pi * fc)), 6)))
    assert out[-1, 0] == pytest.approx(1 - math.exp(-1), abs=0.01)


def test_batch_low_pass_reset_and_empty_batch() -> None:
    f = BatchLowPass(5.0, 1000)
    f(np.zeros((3, 6)))
    assert f(np.zeros((0, 6))).shape == (0, 6)
    f.reset()
    assert_allclose(f(np.full((1, 6), 7.0)), [[7.0] * 6])


# --- SampleRing ---


def test_ring_keeps_last_samples_in_order() -> None:
    ring = SampleRing(5, n_channels=2)
    for k in range(4):  # lots de 3 : on fait plusieurs tours
        t = np.arange(3 * k, 3 * k + 3, dtype=float)
        ring.extend(t, np.column_stack([t, -t]))

    times, values = ring.view()
    assert_allclose(times, [7, 8, 9, 10, 11])
    assert_allclose(values[:, 1], [-7, -8, -9, -10, -11])
    assert ring.count == 5


def test_ring_batch_larger_than_capacity_and_clear() -> None:
    ring = SampleRing(4, n_channels=1)
    ring.extend(np.arange(10.0), np.arange(10.0)[:, None])
    assert_allclose(ring.view()[0], [6, 7, 8, 9])

    ring.clear()
    assert ring.view()[0].size == 0
    ring.extend([1.0], [[2.0]])
    assert_allclose(ring.view()[1], [[2.0]])


def test_ring_total_counts_every_sample_since_clear() -> None:
    ring = SampleRing(4, n_channels=1)
    ring.extend(
        np.arange(10.0), np.arange(10.0)[:, None]
    )  # lot plus grand que la capacité
    ring.extend([10.0, 11.0], [[10.0], [11.0]])
    assert (ring.total, ring.count) == (12, 4)
    assert ring.view()[0][0] == ring.total - ring.count  # indice absolu du plus ancien

    ring.clear()
    assert ring.total == 0


# --- block_mean ---


def reference_block_mean(
    t: ndarray, y: ndarray, block: int, first_index: int
) -> tuple[ndarray, ndarray]:
    """Boucle explicite : blocs alignés sur les multiples de block (indice absolu)."""
    groups = {}
    for k in range(len(t)):
        groups.setdefault((first_index + k) // block, []).append(k)
    idx = [groups[g] for g in sorted(groups)]
    return (
        np.array([np.mean(t[i]) for i in idx]),
        np.array([np.mean(y[i], axis=0) for i in idx]),
    )


@pytest.mark.parametrize(
    "n, first_index", [(100, 0), (97, 0), (100, 7), (5, 13), (20, 20), (1, 3)]
)
def test_block_mean_matches_explicit_loop(rng, n, first_index) -> None:
    t = (first_index + np.arange(n)) / 1000
    y = rng.normal(size=(n, 6))

    tm, ym = block_mean(t, y, 20, first_index)

    t_ref, y_ref = reference_block_mean(t, y, 20, first_index)
    assert_allclose(tm, t_ref, rtol=1e-12)
    assert_allclose(ym, y_ref, rtol=1e-12, atol=1e-12)


def test_block_mean_of_aligned_window_is_reshape_mean(rng) -> None:
    y = rng.normal(size=(10_000, 6))
    t = np.arange(10_000) / 1000

    tm, ym = block_mean(t, y, 20, first_index=40_000)

    assert ym.shape == (500, 6)
    assert_allclose(ym, y.reshape(500, 20, 6).mean(axis=1), rtol=1e-12, atol=1e-12)
    assert_allclose(tm, t.reshape(500, 20).mean(axis=1))


def test_block_mean_blocks_do_not_move_when_window_scrolls(rng) -> None:
    """Fenêtre glissante de 10 000 échantillons avancée de 37 : les blocs
    complets communs aux deux vues ont exactement la même valeur."""
    y_all = rng.normal(size=(12_037, 2))
    t_all = np.arange(12_037) / 1000
    before = block_mean(t_all[2_000:12_000], y_all[2_000:12_000], 20, 2_000)
    after = block_mean(t_all[2_037:12_037], y_all[2_037:12_037], 20, 2_037)

    # blocs [2040, 12000) : indices 2..499 avant, 1..498 après (le 1er est partiel)
    assert_allclose(after[0][1:499], before[0][2:500], rtol=0, atol=0)
    assert_allclose(after[1][1:499], before[1][2:500], rtol=0, atol=0)


def test_block_mean_empty_and_one_dimensional() -> None:
    tm, ym = block_mean(np.array([]), np.zeros((0, 6)), 20, 0)
    assert tm.size == 0 and ym.shape == (0, 6)
    tm, ym = block_mean(np.arange(4.0), np.array([1.0, 3.0, 5.0, 7.0]), 2, 1)
    assert_allclose(tm, [0, 1.5, 3])
    assert_allclose(ym, [1, 4, 7])


# --- drain ---


def test_drain_takes_everything_present_as_arrays() -> None:
    from collections import deque

    q = deque([(0.001 * i, (float(i),) * 6) for i in range(5)])

    batch = drain(q)
    assert batch is not None
    t, w = batch

    assert_allclose(t, [0, 0.001, 0.002, 0.003, 0.004])
    assert w.shape == (5, 6) and w[4, 0] == 4.0
    assert len(q) == 0
    assert drain(q) is None
