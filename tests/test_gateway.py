import struct

from vibnode import protocol as P
from vibnode.gateway import Gateway
from vibnode.link import LinkEmulator


def telemetry(seq: int, ver: int = 2) -> bytes:
    p = struct.pack("<BBHIBBH", P.TELEMETRY, ver, seq, seq * 80, 0, 0x0F, 256)
    if ver >= 2:
        p += b"\x00"
    p += struct.pack("<hHHhHHhHH", 0, 566, 800, 0, 354, 500, 1000, 566, 800)
    return P.frame(p)


def feed_chunks(gw: Gateway, data: bytes, chunk: int = 64):
    for i in range(0, len(data), chunk):
        gw.feed(data[i:i + chunk])


def test_gateway_11_resyncs_after_corrupted_frame():
    frames = [telemetry(i) for i in range(6)]
    stream = bytearray(b"".join(frames))
    stream[len(frames[0]) + 3] ^= 0x10          # damage frame 1 only
    gw = Gateway("1.1")
    feed_chunks(gw, bytes(stream))
    assert [t.seq for t in gw.telemetry] == [0, 2, 3, 4, 5]
    assert gw.stats.framing_errors == 1 and gw.stats.seq_lost == 1


def test_gateway_10_reproduces_buffer_flush_defect():
    frames = [telemetry(i, ver=1) for i in range(20)]
    stream = bytearray(b"".join(frames))
    stream[len(frames[0]) + 3] ^= 0x10
    gw = Gateway("1.0")
    feed_chunks(gw, bytes(stream))
    # One damaged byte costs far more than one frame on the original gateway.
    assert len(gw.telemetry) < 18
    assert gw.stats.buffer_flushes >= 1


def test_sequence_wraparound_is_not_counted_as_loss():
    gw = Gateway("1.1")
    feed_chunks(gw, telemetry(0xFFFE) + telemetry(0xFFFF) + telemetry(0) + telemetry(2))
    assert gw.stats.seq_lost == 1 and gw.stats.seq_out_of_order == 0


def test_gateway_10_rejects_protocol_v2_safely():
    gw = Gateway("1.0")
    feed_chunks(gw, telemetry(1, ver=2))
    assert gw.telemetry == [] and gw.stats.rejected == 1


def test_link_emulator_is_deterministic_and_logs_damage():
    data = bytes(range(1, 256)) * 20
    a = LinkEmulator(byte_error_rate=0.01, drop_rate=0.0025, seed=5)
    b = LinkEmulator(byte_error_rate=0.01, drop_rate=0.0025, seed=5)
    out_a, out_b = a.apply(data), b.apply(data)
    assert out_a == out_b and a.damaged == b.damaged and a.damaged
    assert len(out_a) < len(data)                # some bytes were dropped


def test_link_emulator_corrupts_exactly_the_next_frame():
    link = LinkEmulator(corrupt_next_frames=1)
    f1, f2 = P.frame(P.cmd_ping()), P.frame(P.cmd_get_info())
    out = link.apply(f1 + f2)
    assert out[len(f1):] == f2 and out[:len(f1)] != f1 and link.damaged == [0]
