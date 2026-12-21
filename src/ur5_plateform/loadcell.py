"""Communication avec la loadcell M8128 et filtrage."""

from . import m8128
from .compensation import CompensationConfig
from .config import CUTOFF_HZ
from .config import FS_LOADCELL
from .config import LOADCELL_RECV_BYTES
from .config import LOADCELL_SAMPLE_RATE_HZ
from .loadcell_processing import CsvRecorder
from .loadcell_processing import RunningMean
from .loadcell_processing import WrenchState
from .loadcell_processing import process
from .qt_signal import Signal
from .robot_state import IDLE_STATE
from .robot_state import RobotState
from PyQt6.QtCore import QObject
from PyQt6.QtCore import QThread
from collections import deque
from collections.abc import Callable
from scipy.signal import butter
from scipy.signal import sosfiltfilt
from socket import AF_INET
from socket import SOCK_STREAM
from socket import socket
import contextlib
import numpy as np
import threading
import time

SOCKET_TIMEOUT_S = 2.0  # sans données pendant ce délai, la connexion est perdue

# --- THREAD LOAD CELL ---


class LoadcellWorker(QThread):
    """Session M8128, traitement et enregistrement, tout sur ce thread.

    À chaque connexion : arrêt d'un flux éventuel, fréquence imposée à
    LOADCELL_SAMPLE_RATE_HZ (écrite seulement si différente), puis flux
    continu découpé et validé par M8128FrameParser. Les numéros de paquet
    donnent le temps capteur et les pertes (tracker).

    Pour chaque échantillon : compensation avec le dernier état robot,
    ligne CSV si un enregistrement est en cours, puis publication de
    ``latest`` (WrenchState immuable) que les autres threads lisent à leur
    rythme, et ajout à ``display_queue`` pour le graphe. Aucun signal par
    échantillon.
    """

    connected_ok = Signal()
    connection_failed = Signal(str)

    host: str
    port: int
    _running: bool
    sock: socket | None
    parser: m8128.M8128FrameParser
    tracker: m8128.SequenceTracker
    sample_rate_written: bool
    robot_state: Callable[[], RobotState | None]
    compensation: CompensationConfig
    latest: WrenchState | None
    _n: int
    _raw_mean: RunningMean
    display_queue: deque[tuple[float, tuple[float, ...]]]
    _recorder: CsvRecorder | None
    _recorder_requests: list[CsvRecorder | None]  # None : arrêt demandé
    _requests_lock: threading.Lock
    _accepting_requests: bool

    def __init__(
        self,
        host: str,
        port: int,
        robot_state: Callable[[], RobotState | None] | None = None,
        compensation: CompensationConfig | None = None,
        parent: QObject | None = None,
    ) -> None:
        super().__init__(parent)
        self.host = host
        self.port = port
        self._running = False
        self.sock = None
        self.parser = m8128.M8128FrameParser()
        self.tracker = m8128.SequenceTracker(LOADCELL_SAMPLE_RATE_HZ)
        self.sample_rate_written = False  # True si SMPF a dû être réécrit
        # État robot associé à chaque échantillon
        self.robot_state = robot_state or (lambda: IDLE_STATE)
        # Remplacée en bloc par le thread GUI ; lue une fois par échantillon
        self.compensation = compensation or CompensationConfig()
        self.latest = None  # None avant le premier échantillon
        self._n = 0
        self._raw_mean = RunningMean()  # pour la calibration
        # Échantillons à afficher (t, wrench), vidée par le timer d'affichage.
        # Bornée : si l'interface se fige plus de 2 s, l'affichage perd les plus
        # anciens ; l'enregistrement et les séquences n'en dépendent pas.
        self.display_queue = deque(maxlen=2 * LOADCELL_SAMPLE_RATE_HZ)
        # Enregistrement : le fichier n'est écrit et fermé que sur ce thread.
        # Le thread GUI dépose ses demandes ; elles sont appliquées entre deux
        # lectures du socket, et à la sortie de run().
        self._recorder = None
        self._recorder_requests = []
        self._requests_lock = threading.Lock()
        self._accepting_requests = True

    @property
    def missed_packets_per_s(self) -> float:
        return self.tracker.missed_packets_per_s

    # --- enregistrement (appelé depuis le thread GUI) ---

    def start_recording(self, recorder: CsvRecorder) -> bool:
        """Confie un CsvRecorder ouvert au thread ; False si le thread est terminé."""
        with self._requests_lock:
            if not self._accepting_requests:
                return False
            self._recorder_requests.append(recorder)
        return True

    def stop_recording(self) -> None:
        with self._requests_lock:
            if self._accepting_requests:
                self._recorder_requests.append(None)

    def _apply_recorder_requests(self) -> None:
        with self._requests_lock:
            requests, self._recorder_requests = self._recorder_requests, []
        for recorder in requests:
            if self._recorder is not None:
                self._recorder.close()
            self._recorder = recorder

    # --- thread ---

    def _open_session(self) -> socket:
        sock = self.sock = socket(AF_INET, SOCK_STREAM)
        sock.settimeout(SOCKET_TIMEOUT_S)
        sock.connect((self.host, self.port))
        m8128.stop_stream_and_drain(sock)
        self.sample_rate_written = m8128.ensure_sample_rate(
            sock, LOADCELL_SAMPLE_RATE_HZ
        )
        sock.settimeout(SOCKET_TIMEOUT_S)
        m8128.send_command(sock, "GSD")
        return sock

    def run(self) -> None:
        try:
            self._run_session()
        finally:
            with self._requests_lock:
                self._accepting_requests = False
            self._apply_recorder_requests()
            if self._recorder is not None:
                self._recorder.close()
                self._recorder = None

    def _run_session(self) -> None:
        try:
            sock = self._open_session()
        except Exception as e:  # noqa: BLE001 - toute erreur de connexion est signalée à l'interface
            self._close_socket()
            self.connection_failed.emit(str(e))
            return
        self._running = True
        self.connected_ok.emit()

        while self._running:
            try:
                chunk = sock.recv(LOADCELL_RECV_BYTES)
                if not chunk:
                    raise ConnectionError("Connexion fermée par le capteur.")
                received_ns = time.perf_counter_ns()
                self._apply_recorder_requests()
                for frame in self.parser.feed(chunk):
                    t = self.tracker.update(frame.seq)
                    if t is not None:  # None : doublon
                        self._handle_sample(t, frame, received_ns)
            except Exception as e:  # noqa: BLE001 - fin du thread : l'erreur est signalée, pas perdue
                if self._running:
                    self.connection_failed.emit(str(e))
                break

    def _handle_sample(self, t: float, frame: m8128.Frame, received_ns: int) -> None:
        """t : temps capteur (s) ; received_ns : perf_counter_ns() à la réception."""
        robot = self.robot_state() or IDLE_STATE
        wrench = process(frame.values, robot.pose, self.compensation)
        if self._recorder is not None:
            self._recorder.record(
                round(t * 1_000_000_000), received_ns, wrench, robot.pose, robot.speed
            )
        self._n += 1
        raw_mean = self._raw_mean.add(frame.values)
        self.latest = WrenchState(t, frame.seq, self._n, frame.values, wrench, raw_mean)
        self.display_queue.append((t, wrench))

    def stop_polling(self) -> None:
        self._running = False
        if self.sock is not None:
            with contextlib.suppress(OSError):  # connexion déjà perdue
                m8128.send_command(self.sock, "GSD=STOP")
        self._close_socket()
        self.wait()

    def _close_socket(self) -> None:
        if self.sock is not None:
            with contextlib.suppress(OSError):
                self.sock.close()


def low_pass_filter(
    data: np.ndarray, cutoff: int = CUTOFF_HZ, fs: int = FS_LOADCELL
) -> np.ndarray:
    """Butterworth d'ordre 3, appliqué dans les deux sens (pas de déphasage)."""
    sos = butter(3, cutoff, btype="low", fs=fs, output="sos")
    return sosfiltfilt(sos, data, axis=0)
