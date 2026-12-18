"""Calculs purs des séquences : R_LC_TO_TCP, transformation 2e passe, points de balayage.

Ces méthodes n'utilisent pas l'état Qt du thread : on les appelle avec un
objet minimal à la place de `self`.
"""

from conftest import calibration_rotvecs
from conftest import random_rotation
from conftest import synth_readings
from numpy.testing import assert_allclose
from types import SimpleNamespace
from ur5_plateform import config
from ur5_plateform.calibration import estimer_biais_et_gravite
from ur5_plateform.sequences import LoadcellTare
from ur5_plateform.sequences import points_balayage
import math
import numpy as np
import pytest

# Calibration à vide : plaque de montage seule
EMPTY = dict(
    b_f=np.array([1.5, -0.7, 3.2]),
    w=np.array([0.0, 0.0, -9.81 * 0.40]),
    b_t=np.array([0.05, -0.12, 0.02]),
    r=np.array([0.0, 0.001, 0.015]),
)
# Objet ajouté (sans biais propre)
PAYLOAD = dict(
    b_f=np.zeros(3),
    w=np.array([0.0, 0.0, -9.81 * 1.25]),
    b_t=np.zeros(3),
    r=np.array([0.006, -0.010, 0.060]),
)


# --- calc_R_LC_TO_TCP ---


@pytest.mark.parametrize("seed", range(5))
def test_calc_R_LC_TO_TCP_recovers_rotation(seed):
    rng = np.random.default_rng(seed)
    R_true = random_rotation(rng)
    rotvecs = calibration_rotvecs()
    readings = synth_readings(rotvecs, R_true, **EMPTY)

    R_est = LoadcellTare.calc_R_LC_TO_TCP(None, readings, rotvecs)

    assert_allclose(R_est, R_true, atol=1e-9)


def test_calc_R_LC_TO_TCP_is_proper_rotation(rng):
    rotvecs = calibration_rotvecs()
    readings = synth_readings(rotvecs, config.R_LC_TO_TCP, **EMPTY)
    noisy = [x + rng.normal(0, 0.05, 6) for x in readings]

    R_est = LoadcellTare.calc_R_LC_TO_TCP(None, noisy, rotvecs)

    assert_allclose(R_est @ R_est.T, np.eye(3), atol=1e-12)
    assert np.linalg.det(R_est) == pytest.approx(1.0)


def test_calc_R_LC_TO_TCP_ignores_bias(rng):
    rotvecs = calibration_rotvecs()
    R_true = random_rotation(rng)
    a = synth_readings(rotvecs, R_true, **EMPTY)
    b = synth_readings(rotvecs, R_true, **{**EMPTY, "b_f": np.array([50, -20, 8])})

    assert_allclose(
        LoadcellTare.calc_R_LC_TO_TCP(None, a, rotvecs),
        LoadcellTare.calc_R_LC_TO_TCP(None, b, rotvecs),
        atol=1e-9,
    )


# --- Data_transformation (2e passe : retire la calibration à vide) ---


def test_data_transformation_leaves_only_payload(rng):
    config.R_LC_TO_TCP = random_rotation(rng, max_angle=0.2)
    rv = np.array([0.3, -0.4, 0.1])
    empty = synth_readings([rv], config.R_LC_TO_TCP, **EMPTY)[0]
    payload = synth_readings([rv], config.R_LC_TO_TCP, **PAYLOAD)[0]
    stub = SimpleNamespace(
        _last_reading=tuple(empty + payload),
        _last_tcp=[0.2, 0.127, 0.798, *rv],
        **EMPTY,
    )

    out = LoadcellTare.Data_transformation(stub)

    assert_allclose(out, payload, atol=1e-9)


def test_full_two_pass_calibration_pipeline(rng):
    """Enchaînement réel : R_LC_TO_TCP -> passe à vide -> passe avec objet."""
    R_true = random_rotation(rng, max_angle=0.3)
    rotvecs = calibration_rotvecs()

    # Passe à vide (comme LoadcellTare._run_empty)
    empty_readings = synth_readings(rotvecs, R_true, **EMPTY)
    config.R_LC_TO_TCP = LoadcellTare.calc_R_LC_TO_TCP(None, empty_readings, rotvecs)
    b_f, w, b_t, r = estimer_biais_et_gravite(empty_readings, rotvecs)

    # Passe avec objet (comme LoadcellTare._run_with_object)
    stage1 = SimpleNamespace(b_f=b_f, w=w, b_t=b_t, r=r)
    transformed = []
    for rv, x_empty, x_payload in zip(
        rotvecs,
        empty_readings,
        synth_readings(rotvecs, R_true, **PAYLOAD),
    ):
        stage1._last_reading = tuple(x_empty + x_payload)
        stage1._last_tcp = [0, 0, 0, *rv]
        transformed.append(LoadcellTare.Data_transformation(stage1))
    b_f2, w2, b_t2, r2 = estimer_biais_et_gravite(transformed, rotvecs)

    assert_allclose(config.R_LC_TO_TCP, R_true, atol=1e-9)
    assert_allclose(w, EMPTY["w"], atol=1e-9)
    assert_allclose(w2, PAYLOAD["w"], atol=1e-9)
    assert_allclose(b_f2, 0, atol=1e-9)
    assert_allclose(r2, PAYLOAD["r"], atol=1e-9)


# --- points_balayage ---


@pytest.mark.parametrize("axe", [0, 1, 2])
def test_points_balayage_sweeps_one_axis(axe):
    points = points_balayage(axe, -20, 20, 5)

    angles = [p[3 + axe] for p in points]
    assert_allclose(angles, np.radians(np.arange(-20, 21, 5)))
    for p in points:
        assert p[:3] == config.POSITION_MESURE[:3]
        others = [p[3 + i] for i in range(3) if i != axe]
        assert others == [0.0, 0.0]


def test_points_balayage_includes_end_with_fractional_step():
    points = points_balayage(0, -1, 1, 0.5)

    assert len(points) == 5
    assert points[-1][3] == pytest.approx(math.radians(1))
