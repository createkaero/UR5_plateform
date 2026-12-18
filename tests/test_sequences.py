"""Séquences automatiques (calibration, inertie, aéro) sur un robot simulé.

Les assertions ne portent que sur le comportement observable (commandes
envoyées, signaux émis, résultats) pour rester valides après le refactor
du threading ; voir fakes.SequenceHarness.
"""

from conftest import random_rotation
from conftest import synth_readings
from fakes import FakeRobot
from fakes import SequenceHarness
from fakes import SimulationTimeout
from numpy.testing import assert_allclose
from ur5_plateform import config
from ur5_plateform.sequences import AeroMesure
from ur5_plateform.sequences import InertiaMesure
from ur5_plateform.sequences import LoadcellTare
from ur5_plateform.sequences import points_balayage
import math
import numpy as np
import pytest

EMPTY = dict(
    b_f=np.array([1.5, -0.7, 3.2]),
    w=np.array([0.0, 0.0, -9.81 * 0.40]),
    b_t=np.array([0.05, -0.12, 0.02]),
    r=np.array([0.0, 0.001, 0.015]),
)
PAYLOAD = dict(
    b_f=np.zeros(3),
    w=np.array([0.0, 0.0, -9.81 * 1.25]),
    b_t=np.zeros(3),
    r=np.array([0.006, -0.010, 0.060]),
)
CALIB_SPEED = math.radians(config.DEFAULT_CALIBRATION_JOINT_SPEED_DEG_S)


def model(R_lc_to_tcp, *params):
    """Lecture loadcell statique pour une pose donnée (somme des modèles)."""

    def reading(pose):
        return sum(synth_readings([pose[3:6]], R_lc_to_tcp, **p)[0] for p in params)

    return reading


def collect(signal):
    received = []
    signal.connect(lambda *args: received.append(args))
    return received


def assert_moves(robot, name, targets, speed, accel):
    assert [c.name for c in robot.commands] == [name] * len(targets)
    for cmd, target in zip(robot.commands, targets):
        assert_allclose(cmd.target, target, atol=1e-12)
        assert cmd.speed == pytest.approx(speed)
        assert cmd.accel == pytest.approx(accel)


def assert_never_preempts(robot):
    """Chaque mouvement n'est envoyé qu'une fois le précédent terminé."""
    assert not any(c.robot_was_moving for c in robot.commands)


# --- Calibration (LoadcellTare) ---


@pytest.fixture(params=[2000, 2400, 2450], ids=lambda ms: f"move{ms}ms")
def calib(qapp, request):
    """Plusieurs durées de mouvement : l'arrêt tombe à différents moments par
    rapport aux attentes de la séquence. Les lectures restent faussées pendant
    le mouvement et SETTLE_MS après l'arrêt : un résultat exact prouve qu'aucune
    lecture non stabilisée n'a été utilisée.
    """
    robot = FakeRobot(move_ms=request.param)
    seq = LoadcellTare(robot, robot.lock)
    return robot, seq, SequenceHarness(seq, robot), collect(seq.Calibration_Data)


def test_calibration_empty_pass_moves_and_identifies(calib, rng):
    robot, seq, harness, results = calib
    R_true = random_rotation(rng, max_angle=0.3)
    robot.wrench_model = model(R_true, EMPTY)

    harness.run()

    assert_moves(
        robot, "moveJ", config.Calibration_point, CALIB_SPEED, config.ACCELERATION
    )
    assert_never_preempts(robot)
    assert len(results) == 1
    b_f, w, b_t, r = results[0]
    assert_allclose(config.R_LC_TO_TCP, R_true, atol=1e-9)
    assert_allclose(b_f, EMPTY["b_f"], atol=1e-9)
    assert_allclose(w, EMPTY["w"], atol=1e-9)
    assert_allclose(b_t, EMPTY["b_t"], atol=1e-9)
    assert_allclose(r, EMPTY["r"], atol=1e-9)


def test_calibration_two_passes_identify_payload(calib, rng):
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
    b_f2, w2, b_t2, r2 = results[1]
    assert_allclose(w2, PAYLOAD["w"], atol=1e-9)
    assert_allclose(b_f2, 0, atol=1e-9)
    assert_allclose(b_t2, 0, atol=1e-9)
    assert_allclose(r2, PAYLOAD["r"], atol=1e-9)


def test_calibration_interrupt_stops_moving(calib):
    robot, seq, harness, results = calib

    def interrupt_after_second_move(cmd):
        if len(robot.commands) == 2:
            harness.interrupt = True

    robot.on_command = interrupt_after_second_move
    harness.run()

    assert len(robot.commands) == 2
    assert results == []


# --- Mesure d'inertie ---


@pytest.fixture
def inertia(qapp):
    robot = FakeRobot()
    seq = InertiaMesure(robot, robot.lock, vitesse_cible=1.5, acceleration_cible=2.0)
    return robot, seq, SequenceHarness(seq, robot), collect(seq.inertia_done)


def test_inertia_moves_through_points_at_requested_speed(inertia):
    robot, seq, harness, done = inertia

    harness.run()

    assert_moves(robot, "moveL", config.Inertia_point, 1.5, 2.0)
    assert_never_preempts(robot)
    assert done == [()]


def test_inertia_tolerates_speed_noise_at_rest(inertia):
    """Seuil de 0.01 rad/s : un bruit de capteur au repos ne bloque pas la séquence."""
    robot, seq, harness, done = inertia
    robot.rest_speed_noise = 1e-4

    harness.run()

    assert done == [()]


def test_inertia_interrupt_stops_moving(inertia):
    robot, seq, harness, done = inertia

    def interrupt_after_third_move(cmd):
        if len(robot.commands) == 3:
            harness.interrupt = True

    robot.on_command = interrupt_after_third_move
    harness.run()

    assert len(robot.commands) == 3
    assert done == []


# --- Mesure aérodynamique ---


@pytest.fixture
def sweep(monkeypatch):
    """Plage réduite, comme si l'utilisateur avait cliqué « Apply »."""
    monkeypatch.setattr(config, "AERO_START", -2)
    monkeypatch.setattr(config, "AERO_STOP", 2)
    monkeypatch.setattr(config, "AERO_STEP", 1.0)


@pytest.mark.parametrize("type_, axe", [(1, 0), (2, 1), (3, 2)])
def test_aero_sweeps_axis_with_dwell(qapp, sweep, type_, axe):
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


def test_aero_interrupt_stops_moving(qapp, sweep):
    robot = FakeRobot()
    seq = AeroMesure(1, robot, robot.lock)
    done = collect(seq.Mesure_aero_done)
    harness = SequenceHarness(seq, robot)
    robot.on_command = lambda cmd: setattr(harness, "interrupt", len(robot.commands) == 2)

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

NOT_INTERRUPTIBLE_WHILE_MOVING = pytest.mark.xfail(
    strict=True,
    reason="Bogue connu : InertiaMesure ne vérifie pas l'interruption en attendant "
    "l'arrêt du robot ; elle attend la fin du mouvement.",
)
NOT_INTERRUPTIBLE_DURING_DWELL = pytest.mark.xfail(
    strict=True,
    reason="Bogue connu : AeroMesure attend 3 s d'un bloc (msleep(3000)) à chaque "
    "angle ; l'interruption n'est vue qu'après.",
)


def run_with_interrupt(make_seq, when, move_ms=5000):
    """Lance la séquence et demande l'interruption au premier instant où when(robot)."""
    robot = FakeRobot(move_ms=move_ms)
    seq = make_seq(robot)
    harness = SequenceHarness(seq, robot, max_sim_ms=5 * 60 * 1000)

    def on_tick(h):
        if when(robot):
            h.request_interruption()

    harness.on_tick = on_tick
    harness.run()
    return robot, harness


def second_move_underway(robot):
    return robot.moving and len(robot.commands) == 2


def dwelling_after_second_move(robot):
    return (
        not robot.moving
        and len(robot.commands) == 2
        and robot.t_ms - robot.motion_ends[-1] >= 500
    )


@pytest.mark.parametrize(
    "name",
    [
        "calibration",
        pytest.param("inertia", marks=NOT_INTERRUPTIBLE_WHILE_MOVING),
        "aero",
    ],
)
def test_interrupt_while_moving_stops_quickly(qapp, sweep, name):
    robot, harness = run_with_interrupt(SEQUENCES[name], second_move_underway)

    assert len(robot.commands) == 2
    assert harness.interruption_latency_ms <= INTERRUPT_DEADLINE_MS


@pytest.mark.parametrize("name", [pytest.param("aero", marks=NOT_INTERRUPTIBLE_DURING_DWELL)])
def test_interrupt_during_measurement_dwell_stops_quickly(qapp, sweep, name):
    robot, harness = run_with_interrupt(SEQUENCES[name], dwelling_after_second_move)

    assert len(robot.commands) == 2
    assert harness.interruption_latency_ms <= INTERRUPT_DEADLINE_MS


@pytest.mark.parametrize(
    "name",
    [
        "calibration",
        pytest.param(
            "inertia",
            marks=pytest.mark.xfail(
                strict=True,
                raises=SimulationTimeout,
                reason="Bogue connu : sans nouvelles données RTDE, InertiaMesure garde "
                "la dernière vitesse (en mouvement) et boucle sans fin, même interrompue.",
            ),
        ),
        "aero",
    ],
)
def test_connection_lost_mid_move_then_interrupted(qapp, sweep, name):
    """Scénario réel : RTDE coupé au milieu d'un mouvement (la séquence a déjà
    reçu une vitesse non nulle), puis requestInterruption() par MainWindow."""
    robot = FakeRobot(move_ms=5000)
    seq = SEQUENCES[name](robot)
    harness = SequenceHarness(seq, robot, max_sim_ms=60_000)

    def on_tick(h):
        if len(robot.commands) == 2 and robot.t_ms - robot.commands[1].t_ms >= 2500:
            if h.data_stops_ms is None:
                h.data_stops_ms = robot.t_ms
            h.request_interruption()

    harness.on_tick = on_tick
    harness.run()

    assert len(robot.commands) == 2
    assert harness.interruption_latency_ms <= INTERRUPT_DEADLINE_MS


# --- Bogues connus ---


@pytest.mark.xfail(
    strict=True,
    raises=SimulationTimeout,
    reason="Bogue connu : AeroMesure attend une vitesse exactement nulle (> 0) ; "
    "avec du bruit de capteur au repos, la séquence ne se termine jamais.",
)
def test_aero_tolerates_speed_noise_at_rest(qapp, sweep):
    robot = FakeRobot()
    robot.rest_speed_noise = 1e-4
    seq = AeroMesure(1, robot, robot.lock)

    SequenceHarness(seq, robot, max_sim_ms=10 * 60 * 1000).run()


@pytest.mark.xfail(
    strict=True,
    raises=SimulationTimeout,
    reason="Bogue connu : LoadcellTare attend une vitesse exactement nulle (> 0) ; "
    "avec du bruit de capteur au repos, la séquence ne se termine jamais.",
)
def test_calibration_tolerates_speed_noise_at_rest(qapp):
    robot = FakeRobot()
    robot.rest_speed_noise = 1e-4
    seq = LoadcellTare(robot, robot.lock)

    SequenceHarness(seq, robot, max_sim_ms=10 * 60 * 1000).run()


@pytest.mark.parametrize(
    "make_seq",
    [
        pytest.param(lambda r: LoadcellTare(r, r.lock), id="calibration"),
        pytest.param(lambda r: InertiaMesure(r, r.lock, 1.0, 1.0), id="inertia"),
        pytest.param(lambda r: AeroMesure(1, r, r.lock), id="aero"),
    ],
)
@pytest.mark.xfail(
    strict=True,
    raises=TypeError,
    reason="Bogue connu : si aucune donnée RTDE n'est encore arrivée, la vitesse vaut "
    "None et la comparaison `None > 0` fait planter le thread.",
)
def test_sequence_waits_for_first_robot_data(qapp, sweep, make_seq):
    robot = FakeRobot()
    seq = make_seq(robot)

    SequenceHarness(seq, robot, data_starts_ms=5000).run()
