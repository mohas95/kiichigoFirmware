"""Protocol tests (no hardware). Run: python3 -m pytest host/python/tests

KIICHIGO_FRAMES=<file> additionally decodes frames produced by the C++ HostLink
(written by the native test binary when KIICHIGO_FRAMES_OUT is set).
"""

import os
import random
import struct
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from kiichigo import protocol as P  # noqa: E402


def test_crc_check_value():
    assert P.crc16_ccitt(b"123456789") == 0x29B1


def test_frame_roundtrip_random():
    rng = random.Random(1)
    dec = P.FrameDecoder()
    for _ in range(300):
        payload = bytes(rng.choice([0, rng.randrange(256)]) for _ in range(rng.randrange(1, 250)))
        frame = P.encode_frame(payload)
        assert frame.endswith(b"\x00") and 0 not in frame[:-1]
        assert dec.feed(frame) == [payload]


def test_corrupt_frame_skipped_and_resync():
    dec = P.FrameDecoder()
    good = P.encode_frame(P.ping(42))
    bad = bytearray(good)
    bad[2] ^= 0x10
    assert dec.feed(bytes(bad) + good) == [P.ping(42)]
    assert dec.errors == 1


def test_setpoint_layout():
    p = P.setpoint(7, [1.0, -2.5, 3.25])
    assert p[0] == P.Msg.SETPOINT
    assert struct.unpack("<H3f", p[1:]) == (7, 1.0, -2.5, 3.25)


def test_cpp_reference_frames():
    path = os.environ.get("KIICHIGO_FRAMES")
    if not path:
        return
    with open(path, "rb") as f:
        frames = P.FrameDecoder().feed(f.read())
    msgs = [P.parse(fr) for fr in frames]
    infos = [m for m in msgs if isinstance(m, P.Info)]
    acks = [m for m in msgs if isinstance(m, P.Ack)]
    statuses = [m for m in msgs if isinstance(m, P.Status)]
    assert infos and infos[0].joint_names == ["x", "y"]
    assert infos[0].joints[0].max_velocity == 50.0
    assert any(a.command == P.Msg.ENABLE and a.result == P.Result.OK for a in acks)
    assert statuses and len(statuses[0].position) == 2
