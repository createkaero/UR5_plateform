"""Faux boîtier M8128 sur TCP local, pour tester LoadcellWorker de bout en bout.

Répond aux commandes AT comme le manuel (ACK+CMD=param$OK), garde la
fréquence comme en flash et, après AT+GSD, envoie des trames jusqu'à
AT+GSD=STOP. Chaque commande reçue est notée dans `commands`.
"""

from ur5_plateform import m8128
import socket
import struct
import threading
import time


def make_frame(
    seq: int,
    values: tuple[float, float, float, float, float, float],
    *,
    corrupt_sum: bool = False,
) -> bytes:
    body = struct.pack("<6f", *values)
    frame = bytearray(
        m8128.HEADER + struct.pack(">HH", m8128.PACKAGE_LENGTH, seq % 65536) + body
    )
    frame.append((sum(body) + (1 if corrupt_sum else 0)) & 0xFF)
    return bytes(frame)


def values_for(seq: int) -> tuple[float, float, float, float, float, float]:
    return (float(seq), 0.5, -1.0, 0.25, -0.125, 2.0)


class FakeM8128:
    rate_hz: int  # « mémoire flash »
    accept_rate: bool  # False : SMPF=… répond OK mais ne change rien
    stream_on_connect: bool  # flux d'une session mal fermée
    frames_per_burst: int  # trames par envoi, toutes les 20 ms
    next_seq: int  # proche du bouclage 16 bits
    skip: set[int]  # numéros de paquet à ne pas envoyer
    garbage_every: int | None  # octets parasites tous les N envois
    commands: list[str]
    streaming: threading.Event
    stopped: threading.Event  # GSD=STOP reçu pendant le flux
    _server: socket.socket
    port: int
    _conn: socket.socket | None
    _send_lock: threading.Lock
    _closing: bool
    _thread: threading.Thread

    def __init__(
        self,
        *,
        rate_hz: int = 1000,
        accept_rate: bool = True,
        stream_on_connect: bool = False,
    ) -> None:
        self.rate_hz = rate_hz
        self.accept_rate = accept_rate
        self.stream_on_connect = stream_on_connect
        self.frames_per_burst = 20
        self.next_seq = 65530
        self.skip = set()
        self.garbage_every = None
        self.commands = []
        self.streaming = threading.Event()
        self.stopped = threading.Event()
        self._server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self._server.bind(("127.0.0.1", 0))
        self._server.listen(1)
        self.port = self._server.getsockname()[1]
        self._conn = None
        self._send_lock = threading.Lock()
        self._closing = False
        self._thread = threading.Thread(target=self._serve, daemon=True)
        self._thread.start()

    def close(self) -> None:
        self._closing = True
        self.streaming.clear()
        for s in (self._conn, self._server):
            if s is not None:
                try:
                    s.close()
                except OSError:
                    pass
        self._thread.join(2)

    def _send(self, data: bytes) -> None:
        conn = self._conn
        assert conn is not None, "_send() avant la connexion du client"
        with self._send_lock:
            conn.sendall(data)

    def _serve(self) -> None:
        try:
            self._conn, _ = self._server.accept()
        except OSError:
            return
        if self.stream_on_connect:
            self.streaming.set()
        threading.Thread(target=self._stream, daemon=True).start()
        buf = b""
        try:
            while not self._closing:
                chunk = self._conn.recv(1024)
                if not chunk:
                    break
                buf += chunk
                while b"\r\n" in buf:
                    line, buf = buf.split(b"\r\n", 1)
                    self._handle(line.decode("ascii"))
        except OSError:
            pass
        finally:
            self.streaming.clear()

    def _handle(self, line: str) -> None:
        self.commands.append(line)
        if line == "AT+GSD":
            self.streaming.set()
        elif line == "AT+GSD=STOP":
            if self.streaming.is_set():
                self.stopped.set()
            self.streaming.clear()
        elif line == "AT+SMPF=?":
            self._send(f"ACK+SMPF={self.rate_hz}$OK\r\n".encode())
        elif line.startswith("AT+SMPF="):
            value = int(line.removeprefix("AT+SMPF="))
            if self.accept_rate:
                self.rate_hz = value
            self._send(f"ACK+SMPF={value}$OK\r\n".encode())
        else:
            self._send(f"ACK+{line[3:]}$ERROR\r\n".encode())

    def _stream(self) -> None:
        bursts = 0
        while not self._closing:
            if not self.streaming.wait(0.05):
                continue
            data = bytearray()
            for _ in range(self.frames_per_burst):
                seq = self.next_seq % 65536
                self.next_seq += 1
                if seq not in self.skip:
                    data += make_frame(seq, values_for(seq))
            bursts += 1
            if self.garbage_every and bursts % self.garbage_every == 0:
                data[10:10] = b"\xaa\x55\x13\x37"  # au milieu d'une trame
            try:
                self._send(bytes(data))
            except OSError:
                return
            time.sleep(0.02)
