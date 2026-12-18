"""Traitement des lectures de la loadcell : compensation, enregistrement CSV, affichage.

Logique pure (aucune dépendance Qt) pour pouvoir la tester et, plus tard,
l'exécuter hors du thread GUI.
"""

from .compensation import CalibrationSettings
from .compensation import compensate_wrench
from .compensation import rotation_tcp_to_base
from . import config
import csv
import math

WRENCH_CHANNELS = ("Fx", "Fy", "Fz", "Mx", "My", "Mz")

CSV_HEADER = [
    "timestamp",
    *WRENCH_CHANNELS,
    "X",
    "Y",
    "Z",
    "Rx",
    "Ry",
    "Rz",
    "Vx",
    "Vy",
    "Vz",
    "Vrx",
    "Vry",
    "Vrz",
]


# --- COMPENSATION ---


class WrenchProcessor:
    """Lecture brute de la loadcell -> lecture affichée / enregistrée.

    Tant que la compensation n'est pas activée (tare), la lecture brute passe
    telle quelle ; ensuite biais et gravité sont retirés et le résultat est
    exprimé dans la base. Les décalages manuels sont ajoutés dans les deux cas.
    """

    def __init__(self):
        self.settings = CalibrationSettings()
        self.empty = None  # GravityModel, calibration à vide
        self.payload = None  # GravityModel, calibration avec l'objet
        self.cog = None  # centre de masse de l'objet, repère loadcell (m)
        self.tare = [0] * 6
        self.last_raw = None

    @property
    def compensation_active(self):
        # La « tare » ne sert que d'indicateur : la lecture mémorisée n'est
        # jamais soustraite, seul le fait qu'elle soit non nulle compte.
        return any(self.tare)

    def tare_from_last_reading(self):
        """Active la compensation. Retourne False si aucune lecture reçue."""
        if self.last_raw is None:
            return False
        self.tare = list(self.last_raw)
        return True

    def compensate(self, reading, pose):
        Rlc = config.R_LC_TO_TCP  # loadcell -> TCP (mis à jour par la calibration)
        R_bt = rotation_tcp_to_base(pose[3:6])  # TCP -> base
        r_ref = self.settings.reference_point_tcp(self.cog, Rlc, R_bt)
        return tuple(
            compensate_wrench(reading, R_bt, Rlc, self.empty, self.payload, r_ref)
        )

    def process(self, reading, pose):
        self.last_raw = reading
        if pose is None or not self.compensation_active:
            wrench = tuple(reading)
        else:
            wrench = self.compensate(reading, pose)
        return tuple(self.settings.add_offsets(wrench))


# --- ENREGISTREMENT CSV ---


class CsvRecorder:
    """Écrit les lectures dans un CSV, à 100 Hz max sauf en mode haute fréquence."""

    MIN_INTERVAL_NS = 10_000_000  # 100 Hz

    def __init__(self, file):
        self._file = file
        self._writer = csv.writer(file)
        self._writer.writerow(CSV_HEADER)
        self._last_ns = 0

    @classmethod
    def open(cls, path):
        """Ouvre (écrase) le fichier ; lève OSError si impossible."""
        return cls(open(path, "w", newline=""))

    def record(self, now_ns, wrench, pose, speed, high_frequency=False):
        """Retourne True si la ligne a été écrite."""
        if not high_frequency and now_ns - self._last_ns < self.MIN_INTERVAL_NS:
            return False
        self._writer.writerow([now_ns, *wrench, *pose, *speed])
        self._last_ns = now_ns
        return True

    def close(self):
        self._file.close()


# --- AFFICHAGE ---


class FirstOrderLowPass:
    """Filtre passe-bas IIR du 1er ordre, un état par canal."""

    def __init__(self, cutoff_hz, n_channels=len(WRENCH_CHANNELS)):
        self.cutoff_hz = cutoff_hz
        self.n_channels = n_channels
        self.reset()

    def reset(self):
        self._state = [None] * self.n_channels

    def __call__(self, reading, sample_rate_hz):
        dt = 1.0 / sample_rate_hz
        rc = 1.0 / (2.0 * math.pi * self.cutoff_hz)
        alpha = dt / (rc + dt)

        filtered = []
        for i, value in zip(range(self.n_channels), reading):
            previous = self._state[i]
            if previous is None:  # premier échantillon
                filtered_value = value
            else:
                filtered_value = previous + alpha * (value - previous)
            self._state[i] = filtered_value
            filtered.append(filtered_value)
        return filtered


class TrailHistory:
    """Dernières `length` valeurs de chaque canal, pour le graphe défilant."""

    def __init__(self, channels, length):
        self.channels = tuple(channels)
        self.length = length
        self.sample_index = 0
        self.x = []
        self.series = {channel: [] for channel in self.channels}

    def append(self, values):
        self.sample_index += 1
        self.x.append(self.sample_index)
        self.x = self.x[-self.length :]
        for channel, value in zip(self.channels, values):
            self.series[channel].append(value)
            self.series[channel] = self.series[channel][-self.length :]
