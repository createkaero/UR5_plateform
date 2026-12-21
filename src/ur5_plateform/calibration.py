"""Estimation des biais, de la gravité et du centre de masse."""

from collections.abc import Sequence
from scipy.spatial.transform import Rotation as R
import numpy as np


def skew(v: Sequence[float] | np.ndarray) -> np.ndarray:
    return np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])


# --- MAIN ---
def estimer_biais_et_gravite(
    lectures: Sequence[Sequence[float] | np.ndarray],
    rotvecs: Sequence[Sequence[float] | np.ndarray],
    R_lc_to_tcp: np.ndarray,
) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """
    lectures    : liste de [Fx, Fy, Fz, Mx, My, Mz] statiques (repère loadcell)
    rotvecs     : liste de pose[3:6] correspondantes
    R_lc_to_tcp : rotation loadcell -> TCP (identifiée par la 1re passe)
    Retourne b_f, w (repère base), b_t, r (centre de masse, repère loadcell)
    """
    # --- Forces : f = b_f + M w ---
    A, y, Ms = [], [], []
    for f, rv in zip(lectures, rotvecs):
        R_bt = R.from_rotvec(rv).as_matrix()
        M = R_lc_to_tcp.T @ R_bt.T
        Ms.append(M)
        A.append(np.hstack([np.eye(3), M]))
        y.append(np.asarray(f[:3], dtype=float))
    X, *_ = np.linalg.lstsq(np.vstack(A), np.concatenate(y), rcond=None)
    b_f, w = X[:3], X[3:]

    # --- Couples : m = b_t + r x (M w) = b_t - skew(M w) r ---
    A_t, y_t = [], []
    for f, M in zip(lectures, Ms):
        f_g = M @ w  # gravité dans le repère loadcell
        A_t.append(np.hstack([np.eye(3), -skew(f_g)]))
        y_t.append(np.asarray(f[3:6], dtype=float))
    X_t, *_ = np.linalg.lstsq(np.vstack(A_t), np.concatenate(y_t), rcond=None)
    b_t, r = X_t[:3], X_t[3:]

    return b_f, w, b_t, r
