"""Communication avec la loadcell M8128 et filtrage."""

from PyQt6.QtCore import QThread
from PyQt6.QtCore import pyqtSignal
from . import m8128
from .config import CUTOFF_HZ
from .config import FS_LOADCELL
from .config import LOADCELL_RECV_BYTES
from .config import LOADCELL_SAMPLE_RATE_HZ
from scipy.signal import butter
from scipy.signal import sosfiltfilt
from socket import AF_INET
from socket import SOCK_STREAM
from socket import socket

SOCKET_TIMEOUT_S = 2.0  # sans données pendant ce délai, la connexion est perdue

# --- THREAD LOAD CELL ---


class LoadcellWorker(QThread):
    """Session M8128 : configuration à la connexion, puis lecture du flux GSD.

    À chaque connexion : arrêt d'un flux éventuel, fréquence imposée à
    LOADCELL_SAMPLE_RATE_HZ (écrite seulement si différente), puis flux
    continu découpé et validé par M8128FrameParser. Les numéros de paquet
    donnent le temps capteur et les pertes (tracker).
    """

    connected_ok = pyqtSignal()
    connection_failed = pyqtSignal(str)
    reading_updated = pyqtSignal(tuple)

    def __init__(self, host: str, port: int, parent=None):
        super().__init__(parent)
        self.host = host
        self.port = port
        self._running = False
        self.sock = None
        self.parser = m8128.M8128FrameParser()
        self.tracker = m8128.SequenceTracker(LOADCELL_SAMPLE_RATE_HZ)
        self.sample_rate_written = False  # True si SMPF a dû être réécrit
        self.last_sample_time_s = None  # temps capteur du dernier échantillon

    @property
    def missed_packets_per_s(self):
        return self.tracker.missed_packets_per_s

    def _open_session(self):
        self.sock = socket(AF_INET, SOCK_STREAM)
        self.sock.settimeout(SOCKET_TIMEOUT_S)
        self.sock.connect((self.host, self.port))
        m8128.stop_stream_and_drain(self.sock)
        self.sample_rate_written = m8128.ensure_sample_rate(self.sock, LOADCELL_SAMPLE_RATE_HZ)
        self.sock.settimeout(SOCKET_TIMEOUT_S)
        m8128.send_command(self.sock, "GSD")

    def run(self):
        try:
            self._open_session()
        except Exception as e:
            self._close_socket()
            self.connection_failed.emit(str(e))
            return
        self._running = True
        self.connected_ok.emit()

        while self._running:
            try:
                chunk = self.sock.recv(LOADCELL_RECV_BYTES)
                if not chunk:
                    raise ConnectionError("Connexion fermée par le capteur.")
                for frame in self.parser.feed(chunk):
                    t = self.tracker.update(frame.seq)
                    if t is None:
                        continue  # doublon
                    self.last_sample_time_s = t
                    self.reading_updated.emit(frame.values)
            except Exception as e:
                if self._running:
                    self.connection_failed.emit(str(e))
                break

    def stop_polling(self):
        self._running = False
        if self.sock is not None:
            try:
                m8128.send_command(self.sock, "GSD=STOP")
            except Exception:
                pass  # connexion déjà perdue
        self._close_socket()
        self.wait()

    def _close_socket(self):
        if self.sock is not None:
            try:
                self.sock.close()
            except Exception:
                pass

def low_pass_filter(data, cutoff=CUTOFF_HZ, fs=FS_LOADCELL):
    """Butterworth d'ordre 3, appliqué dans les deux sens (pas de déphasage)."""
    sos = butter(3, cutoff, btype="low", fs=fs, output="sos")
    return sosfiltfilt(sos, data, axis=0)
