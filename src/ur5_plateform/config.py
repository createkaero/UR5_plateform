"""Constantes et paramètres (réseau, vitesses, points, avion)."""

import numpy as np

# --- CONSTANTES ---

STEP_M = 0.01


ANGLE_STEP_RAD = 0.05


ACCELERATION = 0.2


DECCELERATION = 1


MAX_SPEED_M_S = 0.100


MAX_JOINT_SPEED_DEG_S = 30


JOINT_LIMITS_RAD = [(-2 * np.pi, 2 * np.pi)] * 6


DEFAULT_LINEAR_SPEED_MM_S = 20


DEFAULT_JOINT_SPEED_DEG_S = 15


DEFAULT_CALIBRATION_JOINT_SPEED_DEG_S = 30


LOADCELL_HOST_DEFAULT = "192.168.88.108"


LOADCELL_PORT_DEFAULT = 4008


# Fréquence d'échantillonnage imposée au M8128 à chaque connexion (Hz)
LOADCELL_SAMPLE_RATE_HZ = 1000


# Au-delà de cet âge (s), le dernier état du robot est considéré absent : la
# loadcell utilise alors une pose nulle (CSV, compensation) et la page Loadcell
# affiche un avertissement. Le robot publie à 500 Hz.
ROBOT_STATE_STALE_S = 0.5


# Taille de lecture du socket loadcell (environ 130 trames de 31 octets)
LOADCELL_RECV_BYTES = 4096


AERO_STEP: float = 1


AERO_START: int = -20


AERO_STOP: int = 20


HOME_JOINTS = [
    3.13181214,
    -0.557992295,
    -0.720731653,
    -0.291870851,
    1.569501964,
    0.00628894712,
]


Calibration_point = (
    [0.2, 0.127, 0.798, 0, 0, 0],
    [0.2, 0.127, 0.798, -0.786, 0, 0],
    [0.2, 0.127, 0.798, 0.377, 0, 0],
    [0.2, 0.127, 0.798, 0, -0.786, 0],
    [0.2, 0.127, 0.798, 0, 0.35, 0],
    [0.2, 0.127, 0.798, 0, 0, 0.786],
    [0.2, 0.127, 0.798, 0, 0, 0],
)


Inertia_point = (
    [0.2, 0.127, 0.798, 0, 0, 0],
    [0.2, 0.127, 0.798, -0.786, 0, 0],
    [0.2, 0.127, 0.798, 0.377, 0, 0],
    [0.2, 0.127, 0.798, -0.786, 0, 0],
    [0.2, 0.127, 0.798, 0.377, 0, 0],
    [0.2, 0.127, 0.798, -0.786, 0, 0],
    [0.2, 0.127, 0.798, 0.377, 0, 0],
    [0.2, 0.127, 0.798, -0.786, 0, 0],
    [0.2, 0.127, 0.798, 0.377, 0, 0],
    [0.2, 0.127, 0.798, -0.786, 0, 0],
    [0.2, 0.127, 0.798, 0.377, 0, 0],
    [0.2, 0.127, 0.798, -0.786, 0, 0],
    [0.2, 0.127, 0.798, 0.377, 0, 0],
    [0.2, 0.127, 0.798, 0, 0, 0],
    [0.2, 0.127, 0.798, 0, -0.786, 0],
    [0.2, 0.127, 0.798, 0, 0.35, 0],
    [0.2, 0.127, 0.798, 0, -0.786, 0],
    [0.2, 0.127, 0.798, 0, 0.35, 0],
    [0.2, 0.127, 0.798, 0, -0.786, 0],
    [0.2, 0.127, 0.798, 0, 0.35, 0],
    [0.2, 0.127, 0.798, 0, -0.786, 0],
    [0.2, 0.127, 0.798, 0, 0.35, 0],
    [0.2, 0.127, 0.798, 0, -0.786, 0],
    [0.2, 0.127, 0.798, 0, 0.35, 0],
    [0.2, 0.127, 0.798, 0, -0.786, 0],
    [0.2, 0.127, 0.798, 0, 0.35, 0],
    [0.2, 0.127, 0.798, 0, -0.786, 0],
    [0.2, 0.127, 0.798, 0, 0.35, 0],
    [0.2, 0.127, 0.798, 0, -0.786, 0],
    [0.2, 0.127, 0.798, 0, 0.35, 0],
    [0.2, 0.127, 0.798, 0, 0, 0],
    [0.2, 0.127, 0.798, 0, 0, 0.786],
    [0.2, 0.127, 0.798, 0, 0, 0],
    [0.2, 0.127, 0.798, 0, 0, 0.786],
    [0.2, 0.127, 0.798, 0, 0, 0],
    [0.2, 0.127, 0.798, 0, 0, 0.786],
    [0.2, 0.127, 0.798, 0, 0, 0],
    [0.2, 0.127, 0.798, 0, 0, 0.786],
    [0.2, 0.127, 0.798, 0, 0, 0],
    [0.2, 0.127, 0.798, 0, 0, 0.786],
    [0.2, 0.127, 0.798, 0, 0, 0],
    [0.2, 0.127, 0.798, 0, 0, 0.786],
    [0.2, 0.127, 0.798, 0, 0, 0],
    [0.2, 0.127, 0.798, 0, 0, 0.786],
    [0.2, 0.127, 0.798, 0, 0, 0],
    [0.2, 0.127, 0.798, 0, 0, 0.786],
    [0.2, 0.127, 0.798, 0, 0, 0],
)


POSITION_MESURE = [0.2, 0.127, 0.798]


UR5_DH_A = [0, -0.42500, -0.39225, 0, 0, 0]


UR5_DH_D = [0.089159, 0, 0, 0.10915, 0.09465, 0.0823]


UR5_DH_ALPHA = [np.pi / 2, 0, 0, np.pi / 2, -np.pi / 2, 0]


# Rotation loadcell -> TCP par défaut, avant la première calibration. Jamais
# modifiée : la calibration produit sa propre rotation (CompensationConfig).
DEFAULT_R_LC_TO_TCP = np.array(
    [
        [0.99969, -0.02403, -0.00586],
        [0.02429, 0.99855, 0.04811],
        [0.00469, -0.04824, 0.99882],
    ]
)


# ---------- Soufflerie ----------
V_VENT = 8.8  # m/s ; ignorée si le CSV contient une colonne "V_vent"


RHO = 1.20  # kg/m³


# ---------- Avion ----------
S_REF = 0.11025  # surface alaire (m²)


C_REF = 0.1613  # corde moyenne (m)


B_REF = 0.70  # envergure (m)


# ============================================================
# OUTILS COMMUNS
# ============================================================

FS_LOADCELL = LOADCELL_SAMPLE_RATE_HZ  # Hz, nom gardé pour les analyses


CUTOFF_HZ = 5  # passe-bas loadcell (Hz)


CHANNELS = ["Fx", "Fy", "Fz", "Tx", "Ty", "Tz"]


LINEAR_VELOCITIES = ["Vx", "Vy", "Vz"]


ANGULAR_VELOCITIES = ["Vrx", "Vry", "Vrz"]


POSITION_COLUMNS = ["X", "Y", "Z"]


ORIENTATION_COLUMNS = ["Rx", "Ry", "Rz"]


ROBOT_COLUMNS = (
    LINEAR_VELOCITIES + ANGULAR_VELOCITIES + POSITION_COLUMNS + ORIENTATION_COLUMNS
)
