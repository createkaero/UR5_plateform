"""Cinématique du UR5 et conversions de rotations."""

from .config import UR5_DH_A
from .config import UR5_DH_ALPHA
from .config import UR5_DH_D
from collections.abc import Sequence
from numpy.typing import ArrayLike
from scipy.spatial.transform import Rotation as R
import numpy as np


def dh_transform(a: float, d: float, alpha: float, theta: float) -> np.ndarray:
    ct, st = np.cos(theta), np.sin(theta)
    ca, sa = np.cos(alpha), np.sin(alpha)

    return np.array(
        [
            [ct, -st * ca, st * sa, a * ct],
            [st, ct * ca, -ct * sa, a * st],
            [0, sa, ca, d],
            [0, 0, 0, 1],
        ]
    )


def ur5_joint_positions(joint_angles: Sequence[float]) -> np.ndarray:
    """Positions (7, 3) de la base et de chaque articulation, repère base (m)."""
    T = np.eye(4)
    positions = [T[:3, 3].copy()]
    for i in range(6):
        T = T @ dh_transform(UR5_DH_A[i], UR5_DH_D[i], UR5_DH_ALPHA[i], joint_angles[i])
        positions.append(T[:3, 3].copy())

    return np.array(positions)


def rotvec_to_matrix(rv: ArrayLike) -> np.ndarray:
    return R.from_rotvec(np.asarray(rv, dtype=float)).as_matrix()


def matrix_to_rotvec(M: np.ndarray) -> np.ndarray:
    # scipy passe par les quaternions : stable même à 180° (outil vers le bas)
    return R.from_matrix(M).as_rotvec()


def rotation_matrix_to_euler_xyz(R: np.ndarray) -> np.ndarray:
    sy = np.sqrt(R[0, 0] ** 2 + R[1, 0] ** 2)
    singular = sy < 1e-6
    if not singular:
        x = np.arctan2(R[2, 1], R[2, 2])
        y = np.arctan2(-R[2, 0], sy)
        z = np.arctan2(R[1, 0], R[0, 0])
    else:
        x = np.arctan2(-R[1, 2], R[1, 1])
        y = np.arctan2(-R[2, 0], sy)
        z = 0

    return np.array([x, y, z])


def elementary_rotation(axis_index: int, angle: float) -> np.ndarray:
    c, s = np.cos(angle), np.sin(angle)
    if axis_index == 0:
        return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])
    if axis_index == 1:
        return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])

    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
