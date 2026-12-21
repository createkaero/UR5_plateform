"""calibration.estimer_biais_et_gravite : identification biais / gravité / centre de masse."""

from conftest import calibration_rotvecs
from conftest import random_rotation
from conftest import synth_readings
from numpy.testing import assert_allclose
from ur5_plateform import config
from ur5_plateform.calibration import estimer_biais_et_gravite
from ur5_plateform.calibration import skew
import numpy as np
import pytest

B_F = np.array([1.5, -0.7, 3.2])  # N
W = np.array([0.0, 0.0, -9.81 * 0.85])  # N, poids de 0.85 kg dans la base
B_T = np.array([0.05, -0.12, 0.02])  # N·m
COG = np.array([0.004, -0.012, 0.035])  # m, repère loadcell


def test_skew_matches_cross_product(rng) -> None:
    a, b = rng.normal(size=3), rng.normal(size=3)
    assert_allclose(skew(a) @ b, np.cross(a, b))


@pytest.mark.parametrize("use_default_rotation", [True, False])
def test_recovers_parameters_from_calibration_points(rng, use_default_rotation) -> None:
    Rlc = config.DEFAULT_R_LC_TO_TCP if use_default_rotation else random_rotation(rng)
    rotvecs = calibration_rotvecs()
    readings = synth_readings(rotvecs, Rlc, B_F, W, B_T, COG)

    b_f, w, b_t, r = estimer_biais_et_gravite(readings, rotvecs, Rlc)

    assert_allclose(b_f, B_F, atol=1e-9)
    assert_allclose(w, W, atol=1e-9)
    assert_allclose(b_t, B_T, atol=1e-9)
    assert_allclose(r, COG, atol=1e-9)


def test_accepts_tuples_and_lists() -> None:
    """La séquence passe des tuples (lectures) et des listes (pose[3:])."""
    rotvecs = calibration_rotvecs()
    Rlc = config.DEFAULT_R_LC_TO_TCP
    readings = synth_readings(rotvecs, Rlc, B_F, W, B_T, COG)

    _b_f, _w, _b_t, r = estimer_biais_et_gravite(
        [tuple(x) for x in readings], [list(rv) for rv in rotvecs], Rlc
    )

    assert_allclose(r, COG, atol=1e-9)


def test_noise_gives_small_error(rng) -> None:
    """Bruit réaliste de capteur : l'erreur d'estimation reste bornée."""
    rotvecs = calibration_rotvecs()
    Rlc = config.DEFAULT_R_LC_TO_TCP
    readings = synth_readings(rotvecs, Rlc, B_F, W, B_T, COG)
    noisy = [
        x + np.concatenate([rng.normal(0, 0.02, 3), rng.normal(0, 0.001, 3)])
        for x in readings
    ]

    b_f, w, _b_t, r = estimer_biais_et_gravite(noisy, rotvecs, Rlc)

    assert_allclose(w, W, atol=0.1)
    assert_allclose(b_f, B_F, atol=0.1)
    assert_allclose(r, COG, atol=2e-3)
