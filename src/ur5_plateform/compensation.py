"""Compensation des lectures de la loadcell (biais, gravité, point de référence).

Logique pure (numpy seulement, aucune dépendance Qt) pour pouvoir la tester
et l'exécuter hors du thread GUI.

Repères :
  - loadcell (LC) : repère de mesure du capteur
  - TCP           : repère outil du robot
  - base          : repère de la base du robot
R_lc_to_tcp : matrice LC -> TCP (identifiée par la calibration)
R_bt        : matrice TCP -> base (à partir du rotvec de la pose)
"""

from .config import DEFAULT_R_LC_TO_TCP
from collections.abc import Sequence
from dataclasses import dataclass
from dataclasses import field
from numpy.typing import ArrayLike
from scipy.spatial.transform import Rotation as R
import numpy as np


@dataclass(frozen=True)
class GravityModel:
    """Paramètres estimés par calibration.estimer_biais_et_gravite.

    Modèle (repère loadcell) :
        f = b_f + R_lc_to_tcp.T @ R_bt.T @ w
        m = b_t + r x (R_lc_to_tcp.T @ R_bt.T @ w)
    b_f, b_t, r : repère loadcell ; w : poids dans le repère base.
    """

    b_f: np.ndarray
    w: np.ndarray
    b_t: np.ndarray
    r: np.ndarray


@dataclass
class CalibrationSettings:
    offsets: np.ndarray = field(default_factory=lambda: np.zeros(6))
    ref_mode: str = "cog"  # "cog" garde ton comportement actuel
    custom_point: np.ndarray = field(default_factory=lambda: np.zeros(3))

    def reference_point_tcp(
        self, cog_lc: ArrayLike | None, R_lc_to_tcp: np.ndarray, R_bt: np.ndarray
    ) -> np.ndarray:
        """Point d'expression des moments, retourné dans le repère TCP (m)."""
        if self.ref_mode == "cog":
            return (
                np.zeros(3)
                if cog_lc is None
                else R_lc_to_tcp @ np.asarray(cog_lc, float)
            )
        if self.ref_mode == "custom":
            return R_bt.T @ np.asarray(self.custom_point, float)  # base -> TCP
        return np.zeros(3)  # origine de la loadcell

    def add_offsets(self, wrench: ArrayLike) -> np.ndarray:
        return np.asarray(wrench, float) + self.offsets


@dataclass(frozen=True, eq=False)
class CalibrationResult:
    """Résultat d'une passe de calibration (LoadcellTare.Calibration_Data)."""

    R_lc_to_tcp: np.ndarray  # rotation loadcell -> TCP utilisée pour l'identification
    model: GravityModel


@dataclass(frozen=True, eq=False)
class CompensationConfig:
    """Tout ce que la compensation lit, en un seul objet immuable.

    Le thread GUI en construit un nouveau (dataclasses.replace) et le
    remplace en bloc : le thread loadcell ne voit jamais une calibration à
    moitié mise à jour.
    """

    R_lc_to_tcp: np.ndarray = field(default_factory=lambda: DEFAULT_R_LC_TO_TCP.copy())
    empty: GravityModel | None = None  # calibration à vide
    payload: GravityModel | None = None  # calibration avec l'objet
    cog: np.ndarray | None = None  # centre de masse de l'objet, repère loadcell (m)
    settings: CalibrationSettings = field(default_factory=CalibrationSettings)
    # Activée à la fin de la calibration (ancienne « tare », qui ne servait
    # que d'indicateur) ; avant, la lecture brute passe telle quelle.
    active: bool = False


def rotation_tcp_to_base(rotvec: Sequence[float] | np.ndarray) -> np.ndarray:
    """Matrice TCP -> base à partir du rotvec (pose[3:6]) du robot."""
    return R.from_rotvec(rotvec).as_matrix()


def compensate_wrench(
    reading: ArrayLike,
    R_bt: np.ndarray,
    R_lc_to_tcp: np.ndarray,
    empty: GravityModel,
    payload: GravityModel,
    r_ref_tcp: np.ndarray,
) -> np.ndarray:
    """Retire biais et gravité d'une lecture brute et l'exprime dans la base.

    reading    : [Fx, Fy, Fz, Mx, My, Mz] brut (repère loadcell)
    R_bt       : matrice TCP -> base
    empty      : GravityModel de la calibration à vide
    payload    : GravityModel de la calibration avec l'objet
    r_ref_tcp  : point d'expression des moments (repère TCP, m)
    Retourne un np.ndarray (6,) [F_base, M_base].
    """
    reading = np.asarray(reading, dtype=float)
    Rlc = R_lc_to_tcp

    # 1) loadcell -> TCP : lecture brute
    F = Rlc @ reading[:3]
    M = Rlc @ reading[3:6]

    # 2) Retrait de chaque étape de calibration (gravité exprimée dans le TCP)
    for stage in (empty, payload):
        g = R_bt.T @ stage.w
        F = F - Rlc @ stage.b_f - g
        M = M - Rlc @ stage.b_t - np.cross(Rlc @ stage.r, g)

    # 3) Transport des moments au point de référence
    M = M - np.cross(r_ref_tcp, F)

    # 4) TCP -> base
    return np.concatenate([R_bt @ F, R_bt @ M])
