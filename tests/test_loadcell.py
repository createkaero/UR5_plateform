"""loadcell.py : décodage des paquets M8128 et filtre Butterworth hors ligne."""

from numpy.testing import assert_allclose
from ur5_plateform.config import CUTOFF_HZ
from ur5_plateform.config import FS_LOADCELL
from ur5_plateform.config import LOADCELL_BUFSIZ
from ur5_plateform.loadcell import decode_loadcell_reading
from ur5_plateform.loadcell import low_pass_filter
import numpy as np
import struct

VALUES = (1.5, -2.25, 9.75, 0.125, -0.5, 3.0)  # exactement représentables en float32


def make_packet(values=VALUES):
    """Paquet M8128 : 6 octets d'en-tête, 6 float32 LE, 1 octet de fin."""
    packet = b"\xaa\x55\x00\x1b\x00\x01" + struct.pack("<6f", *values) + b"\x00"
    assert len(packet) == LOADCELL_BUFSIZ
    return packet


def test_decode_returns_six_floats():
    reading = decode_loadcell_reading(make_packet())

    assert reading == VALUES
    assert isinstance(reading, tuple)
    assert all(type(v) is float for v in reading)


def test_decode_short_packet_returns_none():
    assert decode_loadcell_reading(make_packet()[:-1]) is None
    assert decode_loadcell_reading(b"") is None


def test_low_pass_filter_keeps_dc_and_shape():
    data = np.tile(np.array(VALUES), (2000, 1))

    out = low_pass_filter(data)

    assert out.shape == data.shape
    assert_allclose(out, data, atol=1e-9)


def test_low_pass_filter_attenuates_high_frequency():
    t = np.arange(4000) / FS_LOADCELL
    slow = np.sin(2 * np.pi * 0.5 * t)
    fast = np.sin(2 * np.pi * 20 * CUTOFF_HZ * t)
    data = np.column_stack([slow + fast] * 6)

    out = low_pass_filter(data)

    middle = slice(500, -500)  # ignore les effets de bord
    assert_allclose(out[middle], data[middle] - fast[middle, None], atol=0.02)
