"""maths.py : cinématique UR5 et conversions de rotations (comparées à scipy)."""

from conftest import random_rotation
from numpy.testing import assert_allclose
from scipy.spatial.transform import Rotation as R
from ur5_plateform.maths import elementary_rotation
from ur5_plateform.maths import matrix_to_rotvec
from ur5_plateform.maths import rotation_matrix_to_euler_xyz
from ur5_plateform.maths import rotvec_to_matrix
from ur5_plateform.maths import ur5_joint_positions
import numpy as np
import pytest


def random_rotvec(rng: np.random.Generator, angle: float) -> np.ndarray:
    axis = rng.normal(size=3)
    return axis / np.linalg.norm(axis) * angle


@pytest.mark.parametrize("angle", [0.0, 1e-9, 0.1, 1.0, 2.5, np.pi - 0.01])
def test_rotvec_to_matrix_matches_scipy(rng, angle) -> None:
    rv = random_rotvec(rng, angle)
    assert_allclose(rotvec_to_matrix(rv), R.from_rotvec(rv).as_matrix(), atol=1e-12)


@pytest.mark.parametrize("angle", [0.0, 0.1, 1.0, 2.5, np.pi - 0.01])
def test_matrix_to_rotvec_round_trip(rng, angle) -> None:
    rv = random_rotvec(rng, angle)
    assert_allclose(matrix_to_rotvec(rotvec_to_matrix(rv)), rv, atol=1e-9)


@pytest.mark.parametrize("angle", [np.pi - 1e-4, np.pi - 1e-7, np.pi])
def test_matrix_to_rotvec_near_pi(rng, angle) -> None:
    """Outil vers le bas => rotvec proche de pi : cas courant sur un UR.

    À pi, rv et -rv sont la même rotation : on compare donc les matrices.
    """
    for _ in range(20):
        M = rotvec_to_matrix(random_rotvec(rng, angle))
        assert_allclose(rotvec_to_matrix(matrix_to_rotvec(M)), M, atol=1e-12)


@pytest.mark.parametrize("start", [[0, np.pi, 0], [np.pi, 0, 0]])
@pytest.mark.parametrize("direction", [1, -1])
def test_tool_yaw_jog_with_tool_pointing_down(start, direction) -> None:
    """Cas de jog_page._emit_tcp_jog : Rz outil quand l'outil pointe vers le bas.

    La composition reste exactement à 180° ; l'ancienne implémentation
    ajoutait ~0.06° d'inclinaison parasite à chaque pas.
    """
    R_new = rotvec_to_matrix(start) @ elementary_rotation(2, direction * 0.05)
    assert_allclose(rotvec_to_matrix(matrix_to_rotvec(R_new)), R_new, atol=1e-12)


@pytest.mark.parametrize("axis", [0, 1, 2])
@pytest.mark.parametrize("angle", [-1.2, 0.0, 0.05, 2.0])
def test_elementary_rotation_matches_scipy(axis, angle) -> None:
    expected = R.from_euler("xyz"[axis], angle).as_matrix()
    assert_allclose(elementary_rotation(axis, angle), expected, atol=1e-12)


def test_euler_xyz_matches_scipy(rng) -> None:
    for _ in range(50):
        M = random_rotation(rng)
        expected = R.from_matrix(M).as_euler("xyz")  # extrinsèque : Rz @ Ry @ Rx
        assert_allclose(rotation_matrix_to_euler_xyz(M), expected, atol=1e-9)


def test_euler_xyz_gimbal_lock_reconstructs_matrix() -> None:
    M = R.from_euler("xyz", [0.3, np.pi / 2, 0.0]).as_matrix()
    x, y, z = rotation_matrix_to_euler_xyz(M)
    assert_allclose(R.from_euler("xyz", [x, y, z]).as_matrix(), M, atol=1e-6)


def test_ur5_joint_positions_zero_configuration() -> None:
    """Position connue de la bride du UR5 à q = 0 (paramètres DH standard)."""
    positions = ur5_joint_positions([0.0] * 6)

    assert positions.shape == (7, 3)
    assert_allclose(positions[0], [0, 0, 0])
    assert_allclose(positions[-1], [-0.81725, -0.19145, -0.005491], atol=1e-9)


def test_ur5_joint_positions_base_rotation_rotates_whole_arm(rng) -> None:
    q = rng.uniform(-np.pi, np.pi, 6)
    q_rot = q.copy()
    q_rot[0] += 0.7

    Rz = R.from_euler("z", 0.7).as_matrix()
    assert_allclose(
        ur5_joint_positions(q_rot), ur5_joint_positions(q) @ Rz.T, atol=1e-12
    )
