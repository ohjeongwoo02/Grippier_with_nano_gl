import struct

from servo_gui import frame, parse


def test_frame_read_angle():
    assert frame(0x92, 1) == bytes([0x3E, 0x92, 0x01, 0x00, 0xD1])


def test_frame_inc_180():
    f = frame(0xA8, 1, struct.pack("<iI", 18000, 6000))
    assert f[:5] == bytes([0x3E, 0xA8, 0x01, 0x08, 0xEF])
    assert f[-1] == sum(f[5:-1]) & 0xFF


def test_parse_roundtrip_and_bad_checksum():
    d = struct.pack("<q", -16124)
    r = frame(0x92, 1, d)
    assert parse(r, 0x92) == d
    assert parse(r[:-1] + bytes([(r[-1] + 1) & 0xFF]), 0x92) is None
    assert parse(r, 0x9A) is None
