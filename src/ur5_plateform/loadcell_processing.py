"""Traitement des lectures de la loadcell : compensation, enregistrement CSV, affichage.

Logique pure (aucune dépendance Qt) : la compensation et l'enregistrement
s'exécutent sur le thread loadcell, l'affichage sur le thread GUI.
"""

from .compensation import compensate_wrench
from .compensation import rotation_tcp_to_base
from dataclasses import dataclass
import csv
import math
import numpy as np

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
    "pc_time_ns",
]


# --- COMPENSATION ---


def compensate(reading, pose, cfg):
    """Retire biais et gravité (CompensationConfig cfg) et exprime dans la base."""
    Rlc = cfg.R_lc_to_tcp
    R_bt = rotation_tcp_to_base(pose[3:6])  # TCP -> base
    r_ref = cfg.settings.reference_point_tcp(cfg.cog, Rlc, R_bt)
    return tuple(compensate_wrench(reading, R_bt, Rlc, cfg.empty, cfg.payload, r_ref))


def process(reading, pose, cfg):
    """Lecture brute -> lecture affichée / enregistrée.

    Tant que la compensation n'est pas active, la lecture brute passe telle
    quelle ; les décalages manuels sont ajoutés dans les deux cas.
    """
    if pose is None or not cfg.active:
        wrench = tuple(reading)
    else:
        wrench = compensate(reading, pose, cfg)
    return tuple(float(v) for v in cfg.settings.add_offsets(wrench))


@dataclass(frozen=True)
class WrenchState:
    """Dernier échantillon publié par le thread loadcell (LoadcellWorker.latest)."""

    t: float  # temps capteur (s), à partir des numéros de paquet
    seq: int  # PackageNo du M8128
    n: int  # échantillons reçus depuis la connexion
    raw: tuple  # lecture brute, repère loadcell
    wrench: tuple  # lecture traitée, affichée et enregistrée
    # Moyenne des RunningMean.WINDOW dernières lectures brutes (None avant)
    raw_mean: tuple = None


class RunningMean:
    """Moyenne glissante des WINDOW derniers échantillons (6 canaux).

    Tampon circulaire numpy et somme courante, entièrement recalculée à
    chaque tour du tampon pour que les erreurs d'arrondi ne s'accumulent
    pas. Utilisée par un seul thread (loadcell) : les autres lisent la
    moyenne dans le WrenchState immuable.
    """

    WINDOW = 1000  # 1 s à 1 kHz

    def __init__(self, window=WINDOW, n_channels=len(WRENCH_CHANNELS)):
        self.window = window
        self._buf = np.zeros((window, n_channels))
        self._sum = np.zeros(n_channels)
        self._count = 0

    def add(self, values):
        """Ajoute un échantillon ; retourne la moyenne (tuple) ou None si incomplet."""
        i = self._count % self.window
        if self._count >= self.window:
            self._sum -= self._buf[i]
        self._buf[i] = values
        self._sum += self._buf[i]
        self._count += 1
        if self._count < self.window:
            return None
        if i == self.window - 1:
            self._sum = self._buf.sum(axis=0)
        return tuple(float(v) for v in self._sum / self.window)

# --- ENREGISTREMENT CSV ---


def format_float(value):
    """9 chiffres significatifs : relit exactement un float32 (données brutes du
    M8128), sans les 17 chiffres de repr() ; environ 0.9 Go par heure à 1 kHz."""
    return f"{value:.9g}"


class CsvRecorder:
    """Écrit chaque échantillon dans un CSV (1000 lignes/s).

    timestamp  : temps capteur en ns, tiré des numéros de paquet (1 ms
                 exactement entre deux échantillons, trou si paquet perdu)
    pc_time_ns : perf_counter_ns() à la réception, sur le thread loadcell
                 (dérive entre horloges, délai de traitement)
    Robot      : dernier état publié au moment du traitement de l'échantillon.
    """

    def __init__(self, file):
        self._file = file
        self._writer = csv.writer(file)
        self._writer.writerow(CSV_HEADER)

    @classmethod
    def open(cls, path):
        """Ouvre (écrase) le fichier ; lève OSError si impossible."""
        return cls(open(path, "w", newline=""))

    def record(self, timestamp_ns, pc_time_ns, wrench, pose, speed):
        floats = (*wrench, *pose, *speed)
        self._writer.writerow(
            [int(timestamp_ns), *(format_float(v) for v in floats), int(pc_time_ns)]
        )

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
