"""Traitement des lectures de la loadcell : compensation, enregistrement CSV, affichage.

Logique pure (aucune dépendance Qt) : la compensation et l'enregistrement
s'exécutent sur le thread loadcell, l'affichage sur le thread GUI.
"""

from .compensation import CompensationConfig
from .compensation import compensate_wrench
from .compensation import rotation_tcp_to_base
from _csv import Writer
from collections import deque
from collections.abc import Iterable
from collections.abc import Sequence
from dataclasses import dataclass
from numpy.typing import ArrayLike
from os import PathLike
from scipy.signal import lfilter
from typing import Self
from typing import TextIO
import csv
import math
import numpy as np

WRENCH_CHANNELS = ("Fx", "Fy", "Fz", "Mx", "My", "Mz")
N_WRENCH_CHANNELS = len(WRENCH_CHANNELS)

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


def compensate(
    reading: Sequence[float], pose: Sequence[float], cfg: CompensationConfig
) -> tuple[float, ...]:
    """Retire biais et gravité (CompensationConfig cfg) et exprime dans la base."""
    empty, payload = cfg.empty, cfg.payload
    assert (
        empty is not None and payload is not None
    )  # active seulement après calibration
    Rlc = cfg.R_lc_to_tcp
    R_bt = rotation_tcp_to_base(pose[3:6])  # TCP -> base
    r_ref = cfg.settings.reference_point_tcp(cfg.cog, Rlc, R_bt)
    return tuple(compensate_wrench(reading, R_bt, Rlc, empty, payload, r_ref))


def process(
    reading: Sequence[float], pose: Sequence[float] | None, cfg: CompensationConfig
) -> tuple[float, ...]:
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
    raw_mean: tuple | None = None


class RunningMean:
    """Moyenne glissante des WINDOW derniers échantillons (6 canaux).

    Tampon circulaire numpy et somme courante, entièrement recalculée à
    chaque tour du tampon pour que les erreurs d'arrondi ne s'accumulent
    pas. Utilisée par un seul thread (loadcell) : les autres lisent la
    moyenne dans le WrenchState immuable.
    """

    WINDOW = 1000  # 1 s à 1 kHz

    window: int
    _buf: np.ndarray  # (window, n_channels)
    _sum: np.ndarray  # (n_channels,)
    _count: int

    def __init__(
        self, window: int = WINDOW, n_channels: int = N_WRENCH_CHANNELS
    ) -> None:
        self.window = window
        self._buf = np.zeros((window, n_channels))
        self._sum = np.zeros(n_channels)
        self._count = 0

    def add(self, values: ArrayLike) -> tuple[float, ...] | None:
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


def format_float(value: float) -> str:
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

    _file: TextIO
    _writer: Writer

    def __init__(self, file: TextIO) -> None:
        self._file = file
        self._writer = csv.writer(file)
        self._writer.writerow(CSV_HEADER)

    @classmethod
    def open(cls, path: str | PathLike[str]) -> Self:
        """Ouvre (écrase) le fichier ; lève OSError si impossible."""
        return cls(open(path, "w", newline=""))

    def record(
        self,
        timestamp_ns: int,
        pc_time_ns: int,
        wrench: Iterable[float],
        pose: Iterable[float],
        speed: Iterable[float],
    ) -> None:
        floats = (*wrench, *pose, *speed)
        self._writer.writerow(
            [int(timestamp_ns), *(format_float(v) for v in floats), int(pc_time_ns)]
        )

    def close(self) -> None:
        self._file.close()


# --- AFFICHAGE ---


def drain[W: Sequence[float]](
    queue: deque[tuple[float, W]],
) -> tuple[np.ndarray, np.ndarray] | None:
    """Vide une file (deque) de (t, wrench) remplie par un autre thread.

    Retourne (t (n,), wrench (n, 6)) ou None si elle est vide. Seuls les
    éléments présents au début sont retirés : le producteur peut continuer
    d'ajouter pendant ce temps (append / popleft sont atomiques).
    """
    n = len(queue)
    if n == 0:
        return None
    items = [queue.popleft() for _ in range(n)]
    t = np.fromiter((item[0] for item in items), float, count=n)
    wrench = np.array([item[1] for item in items], float)
    return t, wrench


class BatchLowPass:
    """Passe-bas IIR du 1er ordre appliqué par lots, à la vraie cadence.

    y[k] = y[k-1] + alpha * (x[k] - y[k-1]), le premier échantillon passant
    tel quel ; l'état est conservé d'un lot à l'autre, donc découper le flux
    en lots ne change rien au résultat.
    """

    cutoff_hz: float
    sample_rate_hz: float
    alpha: float
    _zi: np.ndarray | None  # état du filtre, (n_channels,)

    def __init__(self, cutoff_hz: float, sample_rate_hz: float) -> None:
        self.cutoff_hz = cutoff_hz
        self.sample_rate_hz = sample_rate_hz
        dt = 1.0 / sample_rate_hz
        rc = 1.0 / (2.0 * math.pi * cutoff_hz)
        self.alpha = dt / (rc + dt)
        self.reset()

    def reset(self) -> None:
        self._zi = None

    def __call__(self, x: ArrayLike) -> np.ndarray:
        x = np.asarray(x, float)
        if len(x) == 0:
            return x
        a = self.alpha
        if self._zi is None:
            self._zi = (1.0 - a) * x[0]  # premier échantillon : y = x
        y, zf = lfilter([a], [1.0, a - 1.0], x, axis=0, zi=self._zi[None, :])
        self._zi = zf[0]
        return y


class SampleRing:
    """Les `capacity` derniers échantillons (t, valeurs), pour le graphe défilant."""

    capacity: int
    _t: np.ndarray  # (capacity,)
    _y: np.ndarray  # (capacity, n_channels)
    _end: int
    count: int
    total: int

    def __init__(self, capacity: int, n_channels: int = N_WRENCH_CHANNELS) -> None:
        self.capacity = capacity
        self._t = np.zeros(capacity)
        self._y = np.zeros((capacity, n_channels))
        self._end = 0  # position du prochain échantillon
        self.count = 0
        self.total = 0  # échantillons ajoutés depuis clear() ; le plus ancien gardé a l'indice total - count

    def clear(self) -> None:
        self._end = 0
        self.count = 0
        self.total = 0

    def extend(self, t: Sequence[float] | np.ndarray, y: ArrayLike) -> None:
        self.total += len(t)
        t = np.asarray(t, float)[-self.capacity :]
        y = np.asarray(y, float)[-self.capacity :]
        n = len(t)
        idx = (self._end + np.arange(n)) % self.capacity
        self._t[idx] = t
        self._y[idx] = y
        self._end = (self._end + n) % self.capacity
        self.count = min(self.count + n, self.capacity)

    def view(self) -> tuple[np.ndarray, np.ndarray]:
        """(t, valeurs) dans l'ordre chronologique (copies)."""
        idx = (self._end - self.count + np.arange(self.count)) % self.capacity
        return self._t[idx], self._y[idx]


def block_mean(
    t: ArrayLike, y: ArrayLike, block: int, first_index: int
) -> tuple[np.ndarray, np.ndarray]:
    """Moyenne par blocs de `block` échantillons : (t moyen, y moyen) par bloc.

    Les frontières de blocs sont alignées sur l'indice absolu des échantillons
    (first_index = indice du premier de t), pas sur le début de la fenêtre :
    quand la fenêtre défile, un bloc complet garde la même valeur d'un tick à
    l'autre au lieu de bouger un peu à chaque fois. Le premier et le dernier
    bloc peuvent être partiels (moyenne de leurs seuls échantillons).
    """
    t = np.asarray(t, float)
    y = np.asarray(y, float)
    n = len(t)
    if n == 0:
        return t, y
    first_full = (-first_index) % block
    starts = np.arange(first_full, n, block)
    if first_full:
        starts = np.concatenate(([0], starts))
    counts = np.diff(np.append(starts, n))
    t_mean = np.add.reduceat(t, starts) / counts
    y_mean = np.add.reduceat(y, starts, axis=0) / counts.reshape(
        (-1,) + (1,) * (y.ndim - 1)
    )
    return t_mean, y_mean
