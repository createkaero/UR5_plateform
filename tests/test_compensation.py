"""compensation.py : retrait biais/gravité et changement de repère des lectures."""

from conftest import random_rotation
from conftest import synth_readings
from numpy.testing import assert_allclose
from scipy.spatial.transform import Rotation as R
from types import SimpleNamespace
from ur5_plateform import config
from ur5_plateform.compensation import CalibrationSettings
from ur5_plateform.compensation import GravityModel
from ur5_plateform.compensation import compensate_wrench
from ur5_plateform.compensation import rotation_tcp_to_base
import numpy as np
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


def legacy_compensate(reading, pose, Rlc, empty, payload, r_ref):
    """Copie conforme de MainWindow._compensate avant l'extraction (commit 79e4410)."""
    reading = np.asarray(reading, dtype=float)
    R_bt = R.from_rotvec(pose[3:6]).as_matrix()
    F = Rlc @ reading[:3]
    M = Rlc @ reading[3:6]
    g1 = R_bt.T @ empty.w
    g2 = R_bt.T @ payload.w
    F = F - Rlc @ empty.b_f - g1
    M = M - Rlc @ empty.b_t - np.cross(Rlc @ empty.r, g1)
    F = F - Rlc @ payload.b_f - g2
    M = M - Rlc @ payload.b_t - np.cross(Rlc @ payload.r, g2)
    M = M - np.cross(r_ref, F)
    F_world = R_bt @ F
    M_world = R_bt @ M
    return tuple(np.concatenate([F_world, M_world]))


def random_gravity_model(rng):
    return GravityModel(*(rng.normal(size=3) for _ in range(4)))


def model_reading(rv, Rlc, *models):
    """Lecture brute que produiraient les modèles (somme) à l'orientation rv."""
    return sum(
        synth_readings([rv], Rlc, m.b_f, m.w, m.b_t, m.r)[0] for m in models
    )


# --- Équivalence avec l'ancienne implémentation ---


def test_matches_legacy_implementation(rng):
    for _ in range(200):
        reading = rng.normal(scale=20, size=6)
        pose = np.concatenate([rng.normal(size=3), rng.normal(size=3)])
        Rlc = random_rotation(rng)
        empty, payload = random_gravity_model(rng), random_gravity_model(rng)
        r_ref = rng.normal(scale=0.1, size=3)

        new = compensate_wrench(
            reading, rotation_tcp_to_base(pose[3:6]), Rlc, empty, payload, r_ref
        )
        old = legacy_compensate(reading, pose, Rlc, empty, payload, r_ref)

        assert_allclose(new, old, rtol=1e-12, atol=1e-12)


def test_accepts_tuple_reading_and_list_pose():
    """La lecture arrive en tuple et la pose RTDE en liste."""
    reading = (1.0, 2.0, 3.0, 0.1, 0.2, 0.3)
    pose = [0.2, 0.1, 0.8, 0.1, -0.2, 0.3]

    out = compensate_wrench(
        reading,
        rotation_tcp_to_base(pose[3:6]),
        config.R_LC_TO_TCP,
        EMPTY,
        PAYLOAD,
        np.zeros(3),
    )

    assert out.shape == (6,)


# --- Physique ---


@pytest.mark.parametrize("seed", range(5))
def test_static_reading_compensates_to_zero(seed):
    """Robot immobile, aucun effort externe : la sortie doit être nulle."""
    rng = np.random.default_rng(seed)
    Rlc = random_rotation(rng, max_angle=0.3)
    rv = R.from_matrix(random_rotation(rng)).as_rotvec()

    reading = model_reading(rv, Rlc, EMPTY, PAYLOAD)
    out = compensate_wrench(
        reading,
        rotation_tcp_to_base(rv),
        Rlc,
        EMPTY,
        PAYLOAD,
        Rlc @ PAYLOAD.r,
    )

    assert_allclose(out, 0, atol=1e-9)


def test_external_force_expressed_in_base_frame(rng):
    Rlc = random_rotation(rng, max_angle=0.3)
    rv = R.from_matrix(random_rotation(rng)).as_rotvec()
    R_bt = rotation_tcp_to_base(rv)
    F_ext_base = np.array([3.0, -1.0, 12.0])
    M_ext_base = np.array([0.2, 0.4, -0.1])
    # Effort externe mesuré dans le repère loadcell (moment à l'origine loadcell)
    ext_lc = np.concatenate(
        [Rlc.T @ R_bt.T @ F_ext_base, Rlc.T @ R_bt.T @ M_ext_base]
    )

    reading = model_reading(rv, Rlc, EMPTY, PAYLOAD) + ext_lc
    out = compensate_wrench(reading, R_bt, Rlc, EMPTY, PAYLOAD, np.zeros(3))

    assert_allclose(out[:3], F_ext_base, atol=1e-9)
    assert_allclose(out[3:], M_ext_base, atol=1e-9)


def test_moment_transported_to_reference_point(rng):
    """Une force pure appliquée au point de référence ne donne aucun moment."""
    Rlc = random_rotation(rng, max_angle=0.3)
    rv = R.from_matrix(random_rotation(rng)).as_rotvec()
    R_bt = rotation_tcp_to_base(rv)
    p_lc = np.array([0.02, -0.05, 0.12])  # point d'application, repère loadcell
    f_lc = np.array([4.0, 1.0, -7.0])

    reading = model_reading(rv, Rlc, EMPTY, PAYLOAD) + np.concatenate(
        [f_lc, np.cross(p_lc, f_lc)]
    )
    out = compensate_wrench(reading, R_bt, Rlc, EMPTY, PAYLOAD, Rlc @ p_lc)

    assert_allclose(out[:3], R_bt @ Rlc @ f_lc, atol=1e-9)
    assert_allclose(out[3:], 0, atol=1e-9)


# --- CalibrationSettings ---


def test_reference_point_cog_mode(rng):
    Rlc, R_bt = random_rotation(rng), random_rotation(rng)
    cog = np.array([0.01, 0.02, 0.03])
    st = CalibrationSettings(ref_mode="cog")

    assert_allclose(st.reference_point_tcp(cog, Rlc, R_bt), Rlc @ cog)
    assert_allclose(st.reference_point_tcp(None, Rlc, R_bt), np.zeros(3))


def test_reference_point_custom_mode_is_base_to_tcp(rng):
    Rlc, R_bt = random_rotation(rng), random_rotation(rng)
    point_base = np.array([0.1, -0.2, 0.05])
    st = CalibrationSettings(ref_mode="custom", custom_point=point_base)

    assert_allclose(st.reference_point_tcp(None, Rlc, R_bt), R_bt.T @ point_base)


def test_reference_point_loadcell_mode(rng):
    st = CalibrationSettings(ref_mode="loadcell")
    out = st.reference_point_tcp(np.ones(3), random_rotation(rng), random_rotation(rng))
    assert_allclose(out, np.zeros(3))


def test_add_offsets():
    st = CalibrationSettings(offsets=np.arange(6.0))
    assert_allclose(st.add_offsets((1, 1, 1, 1, 1, 1)), np.arange(6.0) + 1)


def test_default_settings_are_independent():
    a, b = CalibrationSettings(), CalibrationSettings()
    a.offsets[0] = 5.0
    assert b.offsets[0] == 0.0


# --- Branchement dans MainWindow ---


def test_main_window_compensate_uses_module(rng):
    """MainWindow._compensate doit donner le même résultat que l'ancienne version."""
    from ur5_plateform.ui.main_window import MainWindow

    pose = [0.2, 0.127, 0.798, 0.3, -0.5, 0.2]
    cog = np.array([0.006, -0.01, 0.06])
    stub = SimpleNamespace(
        pose=pose,
        calib_settings=CalibrationSettings(ref_mode="cog"),
        cog_measured=cog,
        b_f=EMPTY.b_f, w=EMPTY.w, b_t=EMPTY.b_t, r=EMPTY.r,
        b_f_2=PAYLOAD.b_f, w_2=PAYLOAD.w, b_t_2=PAYLOAD.b_t, r_2=PAYLOAD.r,
    )
    reading = tuple(rng.normal(scale=10, size=6))

    out = MainWindow._compensate(stub, reading)

    expected = legacy_compensate(
        reading, pose, config.R_LC_TO_TCP, EMPTY, PAYLOAD, config.R_LC_TO_TCP @ cog
    )
    assert isinstance(out, tuple) and len(out) == 6
    assert_allclose(out, expected, rtol=1e-12, atol=1e-12)
