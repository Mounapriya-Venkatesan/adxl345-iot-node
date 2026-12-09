import random
import subprocess

import pytest

from vibnode import protocol as P
from vibnode.session import FIRMWARE_DIR, build_firmware


def test_crc_check_value():
    assert P.crc16_ccitt_false(b"123456789") == 0x29B1


@pytest.mark.parametrize("seed", range(20))
def test_cobs_roundtrip_has_no_zero_bytes(seed):
    rng = random.Random(seed)
    data = bytes(rng.choice([0, rng.randrange(256)]) for _ in range(rng.randrange(0, 300)))
    enc = P.cobs_encode(data)
    assert 0 not in enc
    assert P.cobs_decode(enc) == data


def test_frame_roundtrip_and_crc_rejection():
    payload = P.cmd_set_config(2, 0x0F)
    wire = P.frame(payload)
    assert wire[-1] == 0 and P.unframe(wire[:-1]) == payload
    bad = bytearray(wire[:-1])
    bad[2] ^= 0x01
    with pytest.raises(P.FramingError):
        P.unframe(bytes(bad))


def test_firmware_c_unit_tests():
    build_firmware()
    out = subprocess.run([str(FIRMWARE_DIR / "build" / "test_proto")], capture_output=True, text=True)
    assert out.returncode == 0, out.stdout


def test_python_and_c_produce_identical_frames():
    """The node's reply to GET_INFO must decode with the Python implementation."""
    build_firmware()
    node = FIRMWARE_DIR / "build" / "node_sim_v1_1"
    out = subprocess.run([str(node)], input=P.frame(P.cmd_get_info()) + P.frame(P.cmd_quit()),
                         capture_output=True)
    raw = out.stdout.split(b"\x00")[0]
    info = P.parse_payload(P.unframe(raw))
    assert isinstance(info, P.Info) and info.devid == 0xE5 and (info.fw_major, info.fw_minor) == (1, 1)
