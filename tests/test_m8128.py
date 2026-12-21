"""m8128.py : trames, numéros de paquet et commandes du boîtier SRI M8128."""

from collections.abc import Iterable
from collections.abc import Mapping
from fake_m8128 import make_frame
from ur5_plateform import m8128
from ur5_plateform.m8128 import Frame
from ur5_plateform.m8128 import M8128Error
from ur5_plateform.m8128 import M8128FrameParser
from ur5_plateform.m8128 import SequenceTracker
import pytest

# Trames d'exemple du manuel M8128 V2.1 (réponses à AT+GOD)
MANUAL_P13 = bytes.fromhex(
    "AA55001B04BBA18CB841E0193042DD82B040A262B8C0DB6875409BEB164030"
)
MANUAL_P24 = bytes.fromhex(
    "AA55001BC4C7016AF4C0EF7D33C04962C9C0A25CC6BDA6198FBDAFDA693E6E"
)
P24_VALUES = (-7.637940, -2.804561, -6.293248, -0.096856, -0.069873, 0.228373)


def frames(*seqs: int) -> bytes:
    return b"".join(make_frame(s, (float(s), 0, 0, 0, 0, 0)) for s in seqs)


def seqs_of(result: Iterable[Frame]) -> list[int]:
    return [f.seq for f in result]


# --- Trames ---


def test_manual_example_frames_are_accepted() -> None:
    parser = M8128FrameParser()

    got = parser.feed(MANUAL_P13 + MANUAL_P24)

    assert seqs_of(got) == [0x04BB, 50375]
    assert got[1].values == pytest.approx(P24_VALUES, abs=1e-6)
    assert parser.frames_ok == 2
    assert parser.checksum_errors == parser.length_errors == parser.bytes_discarded == 0


def test_values_are_python_floats_in_a_tuple() -> None:
    (frame,) = M8128FrameParser().feed(MANUAL_P24)
    assert isinstance(frame, Frame)
    assert isinstance(frame.values, tuple)
    assert all(type(v) is float for v in frame.values)


def test_frames_split_at_every_byte_boundary() -> None:
    stream = frames(1, 2, 3)
    for cut in range(1, len(stream)):
        parser = M8128FrameParser()
        got = parser.feed(stream[:cut]) + parser.feed(stream[cut:])
        assert seqs_of(got) == [1, 2, 3], cut
        assert parser.bytes_discarded == 0, cut


def test_byte_by_byte_feed() -> None:
    parser = M8128FrameParser()
    got = []
    for b in frames(7, 8):
        got += parser.feed(bytes([b]))
    assert seqs_of(got) == [7, 8]


def test_garbage_before_and_between_frames_is_skipped() -> None:
    parser = M8128FrameParser()

    got = parser.feed(b"ACK+SMPF=1000$OK\r\n" + frames(1) + b"\x00\xaa\x01" + frames(2))

    assert seqs_of(got) == [1, 2]
    assert parser.bytes_discarded == 18 + 3


def test_bad_checksum_is_rejected_and_next_frame_kept() -> None:
    parser = M8128FrameParser()
    bad = make_frame(1, (1, 2, 3, 4, 5, 6), corrupt_sum=True)

    got = parser.feed(bad + frames(2))

    assert seqs_of(got) == [2]
    assert parser.checksum_errors == 1
    assert parser.bytes_discarded == len(bad)


def test_wrong_length_is_rejected() -> None:
    parser = M8128FrameParser()
    bad = bytearray(frames(1))
    bad[3] = 26

    got = parser.feed(bytes(bad) + frames(2))

    assert seqs_of(got) == [2]
    assert parser.length_errors == 1


def test_resync_finds_a_header_inside_a_rejected_frame() -> None:
    """Un faux en-tête suivi, moins de 31 octets plus loin, d'une vraie trame."""
    parser = M8128FrameParser()
    fake_start = (
        b"\xaa\x55\x00\x1b\x00\x09" + b"\x01" * 4
    )  # longueur plausible, SUM faux

    got = parser.feed(fake_start + frames(5, 6))

    assert seqs_of(got) == [5, 6]
    assert parser.checksum_errors == 1
    assert parser.bytes_discarded == len(fake_start)


def test_lost_byte_costs_one_frame_only() -> None:
    """Avant : lecture par blocs de 31 octets, toutes les trames suivantes décalées."""
    stream = bytearray(frames(*range(10)))
    del stream[3 * 31 + 12]  # un octet perdu dans la trame 3

    got = M8128FrameParser().feed(bytes(stream))

    assert seqs_of(got) == [0, 1, 2, 4, 5, 6, 7, 8, 9]


def test_trailing_partial_header_is_kept() -> None:
    parser = M8128FrameParser()
    stream = frames(1)
    assert parser.feed(b"\x00" * 5 + stream[:1]) == []
    assert seqs_of(parser.feed(stream[1:])) == [1]
    assert parser.bytes_discarded == 5


def test_buffer_does_not_grow_on_garbage() -> None:
    parser = M8128FrameParser()
    for _ in range(100):
        parser.feed(b"\x01\x02\x03" * 1000)
    assert len(parser._buf) <= 1


# --- Numéros de paquet ---


def test_timestamps_start_at_zero_and_step_by_sample_period() -> None:
    tracker = SequenceTracker(1000)

    times = [tracker.update(s) for s in (500, 501, 502)]

    assert times == [0.0, 0.001, 0.002]
    assert tracker.packets_received == 3
    assert tracker.packets_missed == 0


def test_wraparound_is_continuous() -> None:
    tracker = SequenceTracker(1000)

    times = [tracker.update(s) for s in (65534, 65535, 0, 1)]

    assert times == pytest.approx([0.0, 0.001, 0.002, 0.003])
    assert tracker.packets_missed == 0


def test_gap_leaves_a_hole_and_counts_missed() -> None:
    tracker = SequenceTracker(1000)

    times = [tracker.update(s) for s in (65535, 3, 4)]

    assert times == pytest.approx([0.0, 0.004, 0.005])
    assert tracker.packets_missed == 3


def test_duplicate_is_dropped() -> None:
    tracker = SequenceTracker(1000)
    tracker.update(10)

    assert tracker.update(10) is None
    assert tracker.update(11) == 0.001
    assert tracker.duplicates == 1
    assert tracker.packets_received == 2


def test_missed_packets_per_second() -> None:
    tracker = SequenceTracker(1000)
    seq = 0
    tracker.update(seq)
    while seq < 2000:  # deux secondes, 1 paquet sur 10 perdu
        seq += 2 if seq % 10 == 0 else 1
        tracker.update(seq % 65536)
    assert tracker.missed_packets_per_s == pytest.approx(100, rel=0.02)

    for _ in range(1000):  # une seconde sans perte
        seq += 1
        tracker.update(seq % 65536)
    assert tracker.missed_packets_per_s == 0


def test_missed_rate_is_zero_before_a_full_second() -> None:
    tracker = SequenceTracker(1000)
    for s in (0, 5, 10):
        tracker.update(s)
    assert tracker.missed_packets_per_s == 0
    assert tracker.packets_missed == 8


# --- Commandes ---


class ScriptedSocket:
    """Socket dont les réponses sont écrites d'avance, octet par octet."""

    sent: list[str]
    replies: dict[str, str | list[str]]  # commande -> réponse(s) à renvoyer
    incoming: bytearray
    timeouts: list[float]

    def __init__(self, replies: Mapping[str, str | list[str]] | None = None) -> None:
        self.sent = []
        self.replies = dict(replies or {})
        self.incoming = bytearray()
        self.timeouts = []

    def sendall(self, data: bytes) -> None:
        line = data.decode("ascii")
        assert line.endswith("\r\n")
        cmd = line[:-2]
        self.sent.append(cmd)
        reply = self.replies.get(cmd)
        if isinstance(reply, list):
            reply = reply.pop(0)
        if reply is not None:
            self.incoming += reply.encode("ascii")

    def settimeout(self, t: float) -> None:
        self.timeouts.append(t)

    def recv(self, n: int) -> bytes:
        if not self.incoming:
            raise TimeoutError()
        data = bytes(self.incoming[:n])
        del self.incoming[:n]
        return data


@pytest.fixture
def fast(monkeypatch) -> None:
    monkeypatch.setattr(m8128, "REPLY_TIMEOUT_S", 0.05)
    monkeypatch.setattr(m8128, "DRAIN_QUIET_S", 0.01)


def test_rate_already_set_is_not_rewritten(fast) -> None:
    sock = ScriptedSocket({"AT+SMPF=?": "ACK+SMPF=1000$OK\r\n"})

    assert m8128.ensure_sample_rate(sock, 1000) is False

    assert sock.sent == ["AT+SMPF=?"]


def test_rate_mismatch_is_written_then_confirmed(fast) -> None:
    sock = ScriptedSocket(
        {
            "AT+SMPF=?": ["ACK+SMPF=100$OK\r\n", "ACK+SMPF=1000$OK\r\n"],
            "AT+SMPF=1000": "ACK+SMPF=1000$OK\r\n",
        }
    )

    assert m8128.ensure_sample_rate(sock, 1000) is True

    assert sock.sent == ["AT+SMPF=?", "AT+SMPF=1000", "AT+SMPF=?"]


def test_rate_not_taken_fails(fast) -> None:
    sock = ScriptedSocket(
        {
            "AT+SMPF=?": ["ACK+SMPF=100$OK\r\n", "ACK+SMPF=100$OK\r\n"],
            "AT+SMPF=1000": "ACK+SMPF=1000$OK\r\n",
        }
    )

    with pytest.raises(M8128Error, match="100 Hz"):
        m8128.ensure_sample_rate(sock, 1000)


@pytest.mark.parametrize(
    "reply",
    [
        "ACK+SMPF=1000$ERROR\r\n",
        "ACK+SMPR=1000$OK\r\n",
        "ACK+SMPF=abc$OK\r\n",
        "garbage\r\n",
    ],
)
def test_unexpected_reply_fails(fast, reply) -> None:
    sock = ScriptedSocket({"AT+SMPF=?": reply})

    with pytest.raises(M8128Error):
        m8128.ensure_sample_rate(sock, 1000)


def test_no_reply_fails(fast) -> None:
    with pytest.raises(M8128Error, match="Pas de réponse"):
        m8128.ensure_sample_rate(ScriptedSocket(), 1000)


def test_reply_does_not_consume_following_bytes(fast) -> None:
    sock = ScriptedSocket({"AT+SMPF=?": "ACK+SMPF=1000$OK\r\nNEXT"})

    m8128.query_sample_rate(sock)

    assert sock.incoming == b"NEXT"


def test_drain_stops_stream_and_discards_pending_bytes(fast) -> None:
    sock = ScriptedSocket({"AT+GSD=STOP": "x" * 10_000})

    m8128.stop_stream_and_drain(sock)

    assert sock.sent == ["AT+GSD=STOP"]
    assert sock.incoming == b""


def test_drain_fails_if_stream_never_stops(fast, monkeypatch) -> None:
    monkeypatch.setattr(m8128, "DRAIN_MAX_S", 0.05)

    class Endless(ScriptedSocket):
        def recv(self, n: int) -> bytes:
            return b"\x00" * n

    with pytest.raises(M8128Error, match="continue"):
        m8128.stop_stream_and_drain(Endless())
