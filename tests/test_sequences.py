"""Séquences automatiques (calibration, inertie, aéro) sur un robot simulé.

Les assertions ne portent que sur le comportement observable (commandes
envoyées, signaux émis, résultats) pour rester valides après le refactor
du threading ; voir fakes.SequenceHarness.
"""

from PyQt6.QtCore import pyqtBoundSignal
from collections.abc import Callable
from collections.abc import Mapping
from collections.abc import Sequence
from conftest import random_rotation
from conftest import synth_readings
from fakes import Command
from fakes import FakeRobot
from fakes import SequenceHarness
from numpy.testing import assert_allclose
from typing import Any
from ur5_plateform import config
from ur5_plateform.sequences import AeroMesure
from ur5_plateform.sequences import InertiaMesure
from ur5_plateform.sequences import LoadcellTare
from ur5_plateform.sequences import RobotSequence
from ur5_plateform.sequences import points_balayage
import math
import numpy as np
import pytest

EMPTY = {
    "b_f": np.array([1.5, -0.7, 3.2]),
    "w": np.array([0.0, 0.0, -9.81 * 0.40]),
    "b_t": np.array([0.05, -0.12, 0.02]),
    "r": np.array([0.0, 0.001, 0.015]),
}
PAYLOAD = {
    "b_f": np.zeros(3),
    "w": np.array([0.0, 0.0, -9.81 * 1.25]),
    "b_t": np.zeros(3),
    "r": np.array([0.006, -0.010, 0.060]),
}
CALIB_SPEED = math.radians(config.DEFAULT_CALIBRATION_JOINT_SPEED_DEG_S)


def model(
    R_lc_to_tcp: np.ndarray, *params: Mapping[str, np.ndarray]
) -> Callable[[Sequence[float]], np.ndarray]:
    """Lecture loadcell statique pour une pose donnée (somme des modèles)."""

    def reading(pose: Sequence[float]) -> np.ndarray:
        return sum(
            (synth_readings([pose[3:6]], R_lc_to_tcp, **p)[0] for p in params),
            np.zeros(6),
        )

    return reading


def collect(signal: pyqtBoundSignal) -> list[tuple[Any, ...]]:
    received: list[tuple[Any, ...]] = []  # arguments de chaque émission
    signal.connect(lambda *args: received.append(args))
    return received


def assert_moves(
    robot: FakeRobot,
    name: str,
    targets: Sequence[Sequence[float]],
    speed: float,
    accel: float,
) -> None:
    assert [c.name for c in robot.commands] == [name] * len(targets)
    for cmd, target in zip(robot.commands, targets):
        assert_allclose(cmd.target, target, atol=1e-12)
        assert cmd.speed == pytest.approx(speed)
        assert cmd.accel == pytest.approx(accel)


def assert_never_preempts(robot: FakeRobot) -> None:
    """Chaque mouvement n'est envoyé qu'une fois le précédent terminé."""
    assert not any(c.robot_was_moving for c in robot.commands)


# --- Calibration (LoadcellTare) ---


@pytest.fixture(params=[2000, 2400, 2450], ids=lambda ms: f"move{ms}ms")
def calib(
    qapp, request
) -> tuple[FakeRobot, LoadcellTare, SequenceHarness, list[tuple[Any, ...]]]:
    """Plusieurs durées de mouvement : l'arrêt tombe à différents moments par
    rapport aux attentes de la séquence. Les lectures restent faussées pendant
    le mouvement et SETTLE_MS après l'arrêt : un résultat exact prouve qu'aucune
    lecture non stabilisée n'a été utilisée.
    """
    robot = FakeRobot(move_ms=request.param)
    seq = LoadcellTare(robot, robot.lock)
    return robot, seq, SequenceHarness(seq, robot), collect(seq.Calibration_Data)


def test_calibration_empty_pass_moves_and_identifies(calib, rng) -> None:
    robot, _seq, harness, results = calib
    R_true = random_rotation(rng, max_angle=0.3)
    robot.wrench_model = model(R_true, EMPTY)

    harness.run()

    assert_moves(
        robot, "moveJ", config.Calibration_point, CALIB_SPEED, config.ACCELERATION
    )
    assert_never_preempts(robot)
    assert len(results) == 1
    (result,) = results[0]
    assert_allclose(result.R_lc_to_tcp, R_true, atol=1e-9)
    m = result.model
    assert_allclose(m.b_f, EMPTY["b_f"], atol=1e-9)
    assert_allclose(m.w, EMPTY["w"], atol=1e-9)
    assert_allclose(m.b_t, EMPTY["b_t"], atol=1e-9)
    assert_allclose(m.r, EMPTY["r"], atol=1e-9)


def test_calibration_two_passes_identify_payload(calib, rng) -> None:
    """Comme dans MainWindow : 1re passe à vide, puis second_pass sur le même objet."""
    robot, seq, harness, results = calib
    R_true = random_rotation(rng, max_angle=0.3)
    robot.wrench_model = model(R_true, EMPTY)
    harness.run()

    robot.wrench_model = model(R_true, EMPTY, PAYLOAD)  # l'utilisateur ajoute l'objet
    seq.second_pass = True
    harness.run()

    assert len(robot.commands) == 2 * len(config.Calibration_point)
    assert_never_preempts(robot)
    assert len(results) == 2
    (first,), (second,) = results
    assert second.R_lc_to_tcp is first.R_lc_to_tcp  # identifiée par la passe à vide
    m = second.model
    assert_allclose(m.w, PAYLOAD["w"], atol=1e-9)
    assert_allclose(m.b_f, 0, atol=1e-9)
    assert_allclose(m.b_t, 0, atol=1e-9)
    assert_allclose(m.r, PAYLOAD["r"], atol=1e-9)


def test_calibration_second_pass_without_empty_pass_fails(qapp) -> None:
    robot = FakeRobot()
    seq = LoadcellTare(robot, robot.lock)
    results = collect(seq.Calibration_Data)
    harness = SequenceHarness(seq, robot)
    seq.second_pass = True

    harness.run()

    assert robot.commands == [] and results == []
    assert len(harness.failures) == 1


def test_calibration_interrupt_stops_moving(calib) -> None:
    robot, _seq, harness, results = calib

    def interrupt_after_second_move(cmd: Command) -> None:
        if len(robot.commands) == 2:
            harness.interrupt = True

    robot.on_command = interrupt_after_second_move
    harness.run()

    assert len(robot.commands) == 2
    assert results == []


# --- Mesure d'inertie ---


@pytest.fixture
def inertia(
    qapp,
) -> tuple[FakeRobot, InertiaMesure, SequenceHarness, list[tuple[Any, ...]]]:
    robot = FakeRobot()
    seq = InertiaMesure(robot, robot.lock, vitesse_cible=1.5, acceleration_cible=2.0)
    return robot, seq, SequenceHarness(seq, robot), collect(seq.inertia_done)


def test_inertia_moves_through_points_at_requested_speed(inertia) -> None:
    robot, _seq, harness, done = inertia

    harness.run()

    assert_moves(robot, "moveL", config.Inertia_point, 1.5, 2.0)
    assert_never_preempts(robot)
    assert done == [()]


def test_inertia_tolerates_speed_noise_at_rest(inertia) -> None:
    """Seuil de 0.01 rad/s : un bruit de capteur au repos ne bloque pas la séquence."""
    robot, _seq, harness, done = inertia
    robot.rest_speed_noise = 1e-4

    harness.run()

    assert done == [()]


def test_inertia_interrupt_stops_moving(inertia) -> None:
    robot, _seq, harness, done = inertia

    def interrupt_after_third_move(cmd: Command) -> None:
        if len(robot.commands) == 3:
            harness.interrupt = True

    robot.on_command = interrupt_after_third_move
    harness.run()

    assert len(robot.commands) == 3
    assert done == []


# --- Mesure aérodynamique ---


@pytest.fixture
def sweep(monkeypatch) -> None:
    """Plage réduite, comme si l'utilisateur avait cliqué « Apply »."""
    monkeypatch.setattr(config, "AERO_START", -2)
    monkeypatch.setattr(config, "AERO_STOP", 2)
    monkeypatch.setattr(config, "AERO_STEP", 1.0)


@pytest.mark.parametrize("type_, axe", [(1, 0), (2, 1), (3, 2)])
def test_aero_sweeps_axis_with_dwell(qapp, sweep, type_, axe) -> None:
    robot = FakeRobot()
    seq = AeroMesure(type_, robot, robot.lock)
    done = collect(seq.Mesure_aero_done)

    SequenceHarness(seq, robot).run()

    assert_moves(
        robot,
        "moveL",
        points_balayage(axe, -2, 2, 1.0),
        math.radians(config.DEFAULT_CALIBRATION_JOINT_SPEED_DEG_S),
        config.ACCELERATION,
    )
    assert_never_preempts(robot)
    # Fenêtre de mesure : le robot reste immobile >= 3 s à chaque angle
    starts = [c.t_ms for c in robot.commands[1:]] + [robot.t_ms]
    for end, next_start in zip(robot.motion_ends, starts):
        assert next_start - end >= 3000
    assert done == [()]


def test_aero_interrupt_stops_moving(qapp, sweep) -> None:
    robot = FakeRobot()
    seq = AeroMesure(1, robot, robot.lock)
    done = collect(seq.Mesure_aero_done)
    harness = SequenceHarness(seq, robot)
    robot.on_command = lambda cmd: setattr(
        harness, "interrupt", len(robot.commands) == 2
    )

    harness.run()

    assert len(robot.commands) == 2
    assert done == []


# --- Interruption (perte de connexion) ---
#
# MainWindow._handle_connection_lost appelle requestInterruption() puis
# wait(2000) : chaque séquence doit s'arrêter en moins de 2 s.

INTERRUPT_DEADLINE_MS = 2000

SEQUENCES = {
    "calibration": lambda r: LoadcellTare(r, r.lock),
    "inertia": lambda r: InertiaMesure(r, r.lock, 1.0, 1.0),
    "aero": lambda r: AeroMesure(1, r, r.lock),
}


def run_with_interrupt(
    make_seq: Callable[[FakeRobot], RobotSequence],
    when: Callable[[FakeRobot], bool],
    move_ms: int = 5000,
) -> tuple[FakeRobot, SequenceHarness]:
    """Lance la séquence et demande l'interruption au premier instant où when(robot)."""
    robot = FakeRobot(move_ms=move_ms)
    seq = make_seq(robot)
    harness = SequenceHarness(seq, robot, max_sim_ms=5 * 60 * 1000)

    def on_tick(h: SequenceHarness) -> None:
        if when(robot):
            h.request_interruption()

    harness.on_tick = on_tick
    harness.run()
    return robot, harness


def second_move_underway(robot: FakeRobot) -> bool:
    return robot.moving and len(robot.commands) == 2


def dwelling_after_second_move(robot: FakeRobot) -> bool:
    return (
        not robot.moving
        and len(robot.commands) == 2
        and robot.t_ms - robot.motion_ends[-1] >= 500
    )


@pytest.mark.parametrize(
    "name",
    [
        "calibration",
        "inertia",
        "aero",
    ],
)
def test_interrupt_while_moving_stops_quickly(qapp, sweep, name) -> None:
    robot, harness = run_with_interrupt(SEQUENCES[name], second_move_underway)

    assert len(robot.commands) == 2
    assert harness.interruption_latency_ms <= INTERRUPT_DEADLINE_MS


@pytest.mark.parametrize("name", ["aero"])
def test_interrupt_during_measurement_dwell_stops_quickly(qapp, sweep, name) -> None:
    robot, harness = run_with_interrupt(SEQUENCES[name], dwelling_after_second_move)

    assert len(robot.commands) == 2
    assert harness.interruption_latency_ms <= INTERRUPT_DEADLINE_MS


@pytest.mark.parametrize(
    "name",
    [
        "calibration",
        "inertia",
        "aero",
    ],
)
def test_connection_lost_mid_move_then_interrupted(qapp, sweep, name) -> None:
    """Scénario réel : RTDE coupé au milieu d'un mouvement (la séquence a déjà
    reçu une vitesse non nulle), puis requestInterruption() par MainWindow."""
    robot = FakeRobot(move_ms=5000)
    seq = SEQUENCES[name](robot)
    harness = SequenceHarness(seq, robot, max_sim_ms=60_000)

    def on_tick(h: SequenceHarness) -> None:
        if len(robot.commands) == 2 and robot.t_ms - robot.commands[1].t_ms >= 2500:
            if h.data_stops_ms is None:
                h.data_stops_ms = robot.t_ms
            h.request_interruption()

    harness.on_tick = on_tick
    harness.run()

    assert len(robot.commands) == 2
    assert harness.interruption_latency_ms <= INTERRUPT_DEADLINE_MS


# --- Anciens bogues (corrigés par wait_until_stopped / interruptible_sleep) ---


def completion(
    seq: AeroMesure | InertiaMesure | LoadcellTare,
) -> list[tuple[Any, ...]]:
    """Signal émis en fin normale de séquence."""
    for name in ("Calibration_Data", "inertia_done", "Mesure_aero_done"):
        if hasattr(seq, name):
            return collect(getattr(seq, name))
    raise AssertionError(f"pas de signal de fin connu sur {type(seq).__name__}")


@pytest.mark.parametrize("name", list(SEQUENCES))
def test_speed_noise_at_rest_does_not_block(qapp, sweep, name) -> None:
    """Le repos est donné par le contrôleur (isSteady), pas par une vitesse nulle."""
    robot = FakeRobot()
    robot.rest_speed_noise = 1e-4
    seq = SEQUENCES[name](robot)
    done = completion(seq)
    harness = SequenceHarness(seq, robot, max_sim_ms=10 * 60 * 1000)

    harness.run()

    assert len(done) == 1
    assert harness.failures == []


@pytest.mark.parametrize("name", list(SEQUENCES))
def test_sequence_waits_for_first_robot_data(qapp, sweep, name) -> None:
    robot = FakeRobot()
    seq = SEQUENCES[name](robot)
    done = completion(seq)
    harness = SequenceHarness(seq, robot, data_starts_ms=5000)

    harness.run()

    assert robot.commands[0].t_ms >= 5000
    assert len(done) == 1
    assert harness.failures == []


@pytest.mark.parametrize("name", list(SEQUENCES))
def test_no_robot_data_at_all_fails_without_moving(qapp, sweep, name) -> None:
    robot = FakeRobot()
    seq = SEQUENCES[name](robot)
    done = completion(seq)
    harness = SequenceHarness(seq, robot, data_starts_ms=10**9)

    harness.run()

    assert robot.commands == []
    assert done == []
    assert len(harness.failures) == 1


# --- Échecs signalés au lieu d'une attente sans fin ---


@pytest.mark.parametrize("name", list(SEQUENCES))
def test_connection_lost_mid_move_without_interruption_fails(qapp, sweep, name) -> None:
    """Données robot coupées, personne n'interrompt : erreur rapide, plus de mouvement."""
    robot = FakeRobot(move_ms=5000)
    seq = SEQUENCES[name](robot)
    done = completion(seq)
    harness = SequenceHarness(seq, robot, max_sim_ms=60_000)

    def on_tick(h: SequenceHarness) -> None:
        if h.data_stops_ms is None and len(robot.commands) == 2 and robot.moving:
            h.data_stops_ms = robot.t_ms

    harness.on_tick = on_tick
    harness.run()

    assert len(robot.commands) == 2
    assert done == []
    assert len(harness.failures) == 1
    stale_ms = seq.STALE_AFTER_S * 1000
    assert harness.ms_after_data_stopped <= stale_ms + 2 * seq.POLL_MS


@pytest.mark.parametrize("name", list(SEQUENCES))
def test_refused_move_fails(qapp, sweep, name) -> None:
    robot = FakeRobot()
    robot.refuse_moves = True
    seq = SEQUENCES[name](robot)
    done = completion(seq)
    harness = SequenceHarness(seq, robot)

    harness.run()

    assert done == []
    assert len(harness.failures) == 1
    assert (
        harness.finished_at_ms < 1000
    )  # tout de suite, pas après le délai de mouvement


def test_move_that_never_ends_times_out(qapp, sweep) -> None:
    robot = FakeRobot(move_ms=10**9)
    seq = AeroMesure(1, robot, robot.lock)
    harness = SequenceHarness(seq, robot, max_sim_ms=10 * 60 * 1000)

    harness.run()

    assert len(robot.commands) == 1
    assert len(harness.failures) == 1
    assert harness.finished_at_ms <= (seq.MOVE_TIMEOUT_S + 1) * 1000


def test_calibration_fails_without_loadcell_data(qapp) -> None:
    robot = FakeRobot()
    seq = LoadcellTare(robot, robot.lock)
    results = collect(seq.Calibration_Data)
    harness = SequenceHarness(seq, robot)
    seq.wrench_state = lambda: None

    harness.run()

    assert len(robot.commands) == 1
    assert results == []
    assert len(harness.failures) == 1


# --- Fin de mouvement : le statut asynchrone doit avoir changé ---


@pytest.mark.parametrize("name", list(SEQUENCES))
def test_waits_for_moves_that_start_late(qapp, sweep, name, rng) -> None:
    """Juste après l'envoi, le robot n'a pas encore démarré : il est au repos et
    aucune opération ne tourne. La séquence ne doit pas croire le mouvement fini."""
    robot = FakeRobot()
    robot.async_start_delay_ms = 120
    R_true = random_rotation(rng, max_angle=0.3)
    robot.wrench_model = model(R_true, EMPTY)
    seq = SEQUENCES[name](robot)
    done = completion(seq)
    harness = SequenceHarness(seq, robot)

    harness.run()

    assert_never_preempts(robot)
    assert len(robot.motion_ends) == len(robot.commands)
    assert len(done) == 1
    if name == "calibration":  # lectures prises robot stabilisé
        assert_allclose(done[0][0].R_lc_to_tcp, R_true, atol=1e-9)


@pytest.mark.parametrize("name", ["calibration", "inertia"])
def test_next_move_waits_until_robot_is_steady(qapp, sweep, name) -> None:
    """Le contrôleur peut déclarer le robot au repos bien après la fin du mouvement."""
    robot = FakeRobot()
    robot.steady_delay_ms = 400  # plus long que la pause de stabilisation (300 ms)
    seq = SEQUENCES[name](robot)
    done = completion(seq)

    SequenceHarness(seq, robot).run()

    assert all(c.robot_was_steady for c in robot.commands)
    assert len(done) == 1


# --- Calibration : moyenne de 1000 échantillons par pose ---


def test_calibration_averages_noisy_samples(qapp, rng) -> None:
    """Bruit de 0.5 N par échantillon : une lecture unique donnerait ~0.5 N
    d'erreur, la moyenne de 1000 échantillons ~0.02 N."""
    robot = FakeRobot()
    R_true = random_rotation(rng, max_angle=0.3)
    robot.wrench_model = model(R_true, EMPTY)
    robot.reading_noise = 0.5
    seq = LoadcellTare(robot, robot.lock)
    results = collect(seq.Calibration_Data)

    SequenceHarness(seq, robot).run()

    (result,) = results[0]
    assert_allclose(result.model.w, EMPTY["w"], atol=0.1)
    assert_allclose(result.model.b_f, EMPTY["b_f"], atol=0.1)


def test_calibration_waits_one_second_of_samples_at_each_pose(qapp) -> None:
    robot = FakeRobot(move_ms=2000)
    seq = LoadcellTare(robot, robot.lock)

    SequenceHarness(seq, robot).run()

    starts = [c.t_ms for c in robot.commands]
    gaps = np.diff(starts)
    assert all(gap >= 2000 + seq.SETTLE_MS + 1000 for gap in gaps)
    assert all(
        gap <= 2000 + seq.SETTLE_MS + 1000 + 3 * seq.POLL_MS + 100 for gap in gaps
    )


def resting_at_third_pose(robot: FakeRobot, ms_after_stop: int) -> bool:
    return (
        len(robot.commands) == 3
        and not robot.moving
        and len(robot.motion_ends) == 3
        and robot.t_ms - robot.motion_ends[-1] >= ms_after_stop
    )


def test_calibration_loadcell_lost_while_averaging_fails(qapp) -> None:
    robot = FakeRobot()
    seq = LoadcellTare(robot, robot.lock)
    results = collect(seq.Calibration_Data)
    harness = SequenceHarness(seq, robot, max_sim_ms=120_000)

    def on_tick(h: SequenceHarness) -> None:
        if h.data_stops_ms is None and resting_at_third_pose(
            robot, seq.SETTLE_MS + 500
        ):
            h.data_stops_ms = robot.t_ms

    harness.on_tick = on_tick
    harness.run()

    assert len(robot.commands) == 3
    assert results == []
    assert len(harness.failures) == 1
    assert harness.ms_after_data_stopped <= 500 + 3 * seq.POLL_MS


def test_calibration_interrupt_while_averaging_stops_quickly(qapp) -> None:
    robot, harness = run_with_interrupt(
        SEQUENCES["calibration"], lambda r: resting_at_third_pose(r, 300 + 400)
    )

    assert len(robot.commands) == 3
    assert harness.interruption_latency_ms <= 2 * LoadcellTare.POLL_MS
