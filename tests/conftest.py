"""Fixtures et générateurs de données synthétiques partagés par les tests."""

import os

# Qt sans fenêtre : doit être défini avant la création du QApplication
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from scipy.spatial.transform import Rotation as R
from ur5_plateform import config
import numpy as np
import pytest


@pytest.fixture(scope="session")
def qapp():
    from PyQt6.QtWidgets import QApplication

    app = QApplication.instance() or QApplication([])
    yield app


@pytest.fixture(autouse=True)
def default_rotation_never_modified():
    """La calibration produit sa propre rotation : la valeur par défaut est constante."""
    saved = config.DEFAULT_R_LC_TO_TCP.copy()
    yield
    assert np.array_equal(config.DEFAULT_R_LC_TO_TCP, saved), (
        "DEFAULT_R_LC_TO_TCP modifié"
    )


@pytest.fixture
def rng():
    return np.random.default_rng(1234)


def calibration_rotvecs():
    """Orientations réellement utilisées par la séquence de calibration."""
    return [np.asarray(p[3:6], float) for p in config.Calibration_point]


def random_rotation(rng, max_angle=np.pi):
    axis = rng.normal(size=3)
    axis /= np.linalg.norm(axis)
    return R.from_rotvec(axis * rng.uniform(0, max_angle)).as_matrix()


def synth_readings(rotvecs, R_lc_to_tcp, b_f, w, b_t, r):
    """Lectures loadcell générées avec le modèle de calibration.estimer_biais_et_gravite.

    f = b_f + R_lc_to_tcp.T @ R_bt.T @ w
    m = b_t + r x f_g
    """
    readings = []
    for rv in rotvecs:
        R_bt = R.from_rotvec(rv).as_matrix()
        f_g = R_lc_to_tcp.T @ R_bt.T @ np.asarray(w, float)
        f = np.asarray(b_f, float) + f_g
        m = np.asarray(b_t, float) + np.cross(r, f_g)
        readings.append(np.concatenate([f, m]))
    return readings
