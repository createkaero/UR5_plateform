"""Protocole du boîtier SRI M8128 (manuel M8128 V2.1, docs/m8128.pdf).

Tout est indépendant du thread : M8128FrameParser et SequenceTracker sont
purs, les fonctions de session ne demandent qu'un objet socket (recv,
sendall, settimeout), ce qui permet de les tester sans matériel.
"""

from dataclasses import dataclass
from typing import Protocol
import struct
import time

# --- Trames binaires (§5.8, valeurs par défaut : 6 canaux, float32, 1 échantillon) ---

HEADER = b"\xaa\x55"
PACKAGE_LENGTH = 27  # PackageNo (2) + 6 canaux * 4 octets * 1 échantillon + SUM (1)
FRAME_BYTES = 4 + PACKAGE_LENGTH  # en-tête (2) + PackageLength (2) + reste
_DATA = slice(6, 30)
_SUM_INDEX = 30
SEQUENCE_MODULO = 65536  # PackageNo sur 16 bits


@dataclass(frozen=True)
class Frame:
    seq: int  # PackageNo, 0 à 65535
    values: tuple  # Fx, Fy, Fz (N), Mx, My, Mz (N·m)


class SocketLike(Protocol):
    """Ce que les fonctions de session demandent d'un socket (socket.socket ou un faux)."""

    def recv(self, bufsize: int, /) -> bytes: ...
    def sendall(self, data: bytes, /) -> None: ...
    def settimeout(self, value: float, /) -> None: ...


def checksum(frame: bytes | bytearray) -> int:
    """SUM : somme des octets de données, modulo 256.

    Non explicité par le manuel ; déduit des deux trames d'exemple (p. 13, 24).
    """
    return sum(frame[_DATA]) & 0xFF


class M8128FrameParser:
    """Découpe un flux d'octets en trames validées.

    feed() accepte des morceaux de taille quelconque ; une trame incomplète
    reste en mémoire jusqu'au morceau suivant. Une trame rejetée (longueur
    ou SUM faux) ne fait sauter qu'un octet : la recherche d'en-tête reprend
    juste après son 0xAA, pour ne pas manquer un vrai en-tête caché dedans.
    """

    _buf: bytearray
    frames_ok: int
    checksum_errors: int
    length_errors: int
    bytes_discarded: int

    def __init__(self) -> None:
        self._buf = bytearray()
        self.frames_ok = 0
        self.checksum_errors = 0
        self.length_errors = 0
        self.bytes_discarded = 0

    def feed(self, chunk: bytes) -> list[Frame]:
        buf = self._buf
        buf += chunk
        frames: list[Frame] = []
        pos = 0
        end = len(buf)
        while True:
            start = buf.find(HEADER, pos)
            if start < 0:
                # Un 0xAA final peut être le début d'un en-tête coupé en deux
                keep = end - 1 if end > pos and buf[end - 1] == 0xAA else end
                self.bytes_discarded += keep - pos
                pos = keep
                break
            self.bytes_discarded += start - pos
            pos = start
            if end - pos < 4:
                break
            length = (buf[pos + 2] << 8) | buf[pos + 3]
            if length != PACKAGE_LENGTH:
                self.length_errors += 1
                self.bytes_discarded += 1
                pos += 1
                continue
            if end - pos < FRAME_BYTES:
                break
            frame = buf[pos : pos + FRAME_BYTES]
            if checksum(frame) != frame[_SUM_INDEX]:
                self.checksum_errors += 1
                self.bytes_discarded += 1
                pos += 1
                continue
            seq = (frame[4] << 8) | frame[5]
            values = tuple(float(v) for v in struct.unpack_from("<6f", frame, 6))
            frames.append(Frame(seq, values))
            self.frames_ok += 1
            pos += FRAME_BYTES
        del buf[:pos]
        return frames


class SequenceTracker:
    """Transforme les PackageNo en ligne de temps et compte les paquets perdus.

    update(seq) retourne l'instant de l'échantillon en secondes de temps
    capteur (0 au premier paquet, 1/rate par paquet, trous compris), ou None
    pour un doublon à ignorer. Un trou de 65536 paquets ou plus est
    indétectable, mais le délai du socket (2 s) coupe la connexion bien avant.
    """

    rate_hz: float
    packets_received: int
    packets_missed: int
    duplicates: int
    missed_packets_per_s: float
    _prev: int | None
    _index: int
    _window_start: int
    _window_missed: int

    def __init__(self, rate_hz: float) -> None:
        self.rate_hz = rate_hz
        self.packets_received = 0
        self.packets_missed = 0
        self.duplicates = 0
        # Paquets perdus sur la dernière seconde complète de temps capteur
        self.missed_packets_per_s = 0.0
        self._prev = None
        self._index = 0  # numéro de paquet déroulé, relatif au premier
        self._window_start = 0
        self._window_missed = 0

    def update(self, seq: int) -> float | None:
        if self._prev is None:
            self._prev = seq
            self.packets_received = 1
            return 0.0
        delta = (seq - self._prev) % SEQUENCE_MODULO
        if delta == 0:
            self.duplicates += 1
            return None
        self._prev = seq
        self._index += delta
        self.packets_received += 1
        self.packets_missed += delta - 1
        self._window_missed += delta - 1
        span = self._index - self._window_start
        if span >= self.rate_hz:
            self.missed_packets_per_s = self._window_missed * self.rate_hz / span
            self._window_start = self._index
            self._window_missed = 0
        return self._index / self.rate_hz


# --- Commandes ASCII (§5) ---

REPLY_TIMEOUT_S = 1.0
DRAIN_QUIET_S = 0.2  # silence attendu après AT+GSD=STOP
DRAIN_MAX_S = 2.0


class M8128Error(Exception):
    """Réponse absente ou inattendue du M8128."""


def send_command(sock: SocketLike, command: str) -> None:
    sock.sendall(f"AT+{command}\r\n".encode("ascii"))


def stop_stream_and_drain(sock: SocketLike) -> None:
    """Arrête un flux éventuel (session précédente mal fermée) et vide l'entrée."""
    send_command(sock, "GSD=STOP")
    sock.settimeout(DRAIN_QUIET_S)
    t0 = time.monotonic()
    while True:
        try:
            chunk = sock.recv(4096)
        except TimeoutError:
            return  # silence : plus rien en transit
        if not chunk:
            raise ConnectionError("Connexion fermée par le capteur.")
        if time.monotonic() - t0 > DRAIN_MAX_S:
            raise M8128Error(
                "Le M8128 continue d'envoyer des données après AT+GSD=STOP."
            )


def read_reply(sock: SocketLike, command: str) -> str:
    """Lit la réponse ACK+<command>=<paramètre>$OK et retourne le paramètre."""
    deadline = time.monotonic() + REPLY_TIMEOUT_S
    line = bytearray()
    while not line.endswith(b"\r\n"):
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            raise M8128Error(f"Pas de réponse du M8128 à AT+{command}.")
        sock.settimeout(remaining)
        try:
            chunk = sock.recv(1)  # une ligne à la fois : rien n'est lu au-delà
        except TimeoutError:
            continue
        if not chunk:
            raise ConnectionError("Connexion fermée par le capteur.")
        line += chunk
    text = line[:-2].decode("ascii", errors="replace")
    prefix = f"ACK+{command}="
    parameter, _, code = text.removeprefix(prefix).rpartition("$")
    if not text.startswith(prefix) or code != "OK":
        raise M8128Error(f"Réponse inattendue du M8128 à AT+{command} : {text!r}")
    return parameter


def query_sample_rate(sock: SocketLike) -> float:
    send_command(sock, "SMPF=?")
    reply = read_reply(sock, "SMPF")
    try:
        return float(reply)
    except ValueError:
        raise M8128Error(
            f"Fréquence illisible dans la réponse du M8128 : {reply!r}"
        ) from None


def ensure_sample_rate(sock: SocketLike, rate_hz: int) -> bool:
    """Impose la fréquence d'échantillonnage ; retourne True si elle a été écrite.

    SMPF est stocké en mémoire flash (§6) : on ne l'écrit qu'en cas d'écart,
    puis on relit pour confirmer.
    """
    if query_sample_rate(sock) == rate_hz:
        return False
    send_command(sock, f"SMPF={rate_hz}")
    read_reply(sock, "SMPF")
    confirmed = query_sample_rate(sock)
    if confirmed != rate_hz:
        raise M8128Error(
            f"Le M8128 n'a pas accepté {rate_hz} Hz (fréquence relue : {confirmed:g} Hz)."
        )
    return True
