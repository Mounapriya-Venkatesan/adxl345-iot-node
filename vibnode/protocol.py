"""Node <-> gateway serial protocol (mirror of firmware/include/proto.h).

Wire frame: COBS(payload || CRC-16/CCITT-FALSE, little-endian) || 0x00
"""
from __future__ import annotations

import struct
from dataclasses import dataclass, field

CMD_PING, CMD_GET_INFO, CMD_SET_CONFIG, CMD_START, CMD_QUIT = 0x01, 0x02, 0x03, 0x04, 0x05
TELEMETRY = 0x10
RSP_PONG, RSP_INFO, RSP_ACK, RSP_DONE = 0x81, 0x82, 0x83, 0x84
CMD_PROTO_VERSION = 1

FLAG_SATURATED = 0x01
FLAG_OVERRUN = 0x02

ACK_OK, ACK_INVALID_ARG, ACK_SENSOR_FAULT = 0, 1, 2

RANGE_G = {0: 2, 1: 4, 2: 8, 3: 16}
ODR_CODES = {0x0A: 100, 0x0B: 200, 0x0C: 400, 0x0D: 800, 0x0E: 1600, 0x0F: 3200}


class FramingError(Exception):
    """COBS or CRC failure: the bytes between two delimiters are not a valid frame."""


class ProtocolError(Exception):
    """Valid frame, but the content is not acceptable (unknown type, version or length)."""


def crc16_ccitt_false(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def cobs_encode(data: bytes) -> bytes:
    out = bytearray([0])
    code_idx, code = 0, 1
    for b in data:
        if b == 0:
            out[code_idx] = code
            code, code_idx = 1, len(out)
            out.append(0)
        else:
            out.append(b)
            code += 1
            if code == 0xFF:
                out[code_idx] = code
                code, code_idx = 1, len(out)
                out.append(0)
    out[code_idx] = code
    return bytes(out)


def cobs_decode(data: bytes) -> bytes:
    out = bytearray()
    i = 0
    while i < len(data):
        code = data[i]
        i += 1
        if code == 0:
            raise FramingError("zero byte inside COBS block")
        for _ in range(code - 1):
            if i >= len(data) or data[i] == 0:
                raise FramingError("COBS block runs past end of frame")
            out.append(data[i])
            i += 1
        if code != 0xFF and i < len(data):
            out.append(0)
    return bytes(out)


def frame(payload: bytes) -> bytes:
    """Payload -> bytes on the wire, including the 0x00 delimiter."""
    return cobs_encode(payload + struct.pack("<H", crc16_ccitt_false(payload))) + b"\x00"


def unframe(raw: bytes) -> bytes:
    """Bytes between two delimiters -> payload. Raises FramingError."""
    dec = cobs_decode(raw)
    if len(dec) < 3:
        raise FramingError("frame too short")
    payload, crc = dec[:-2], struct.unpack("<H", dec[-2:])[0]
    if crc16_ccitt_false(payload) != crc:
        raise FramingError("CRC mismatch")
    return payload


# ---------------------------------------------------------------- messages

@dataclass
class AxisFeatures:
    mean_mg: int
    rms_mg: int
    peak_mg: int


@dataclass
class Telemetry:
    proto: int
    seq: int
    t_ms: int
    range_code: int
    odr_code: int
    n: int
    flags: int | None
    axes: list[AxisFeatures] = field(default_factory=list)

    @property
    def range_g(self) -> int:
        return RANGE_G[self.range_code]

    @property
    def odr_hz(self) -> float:
        return 3200.0 / (1 << (15 - self.odr_code))

    @property
    def saturated(self) -> bool:
        return bool(self.flags and self.flags & FLAG_SATURATED)

    def to_json_dict(self, node_id: str) -> dict:
        flags = []
        if self.flags is not None:
            if self.flags & FLAG_SATURATED:
                flags.append("saturated")
            if self.flags & FLAG_OVERRUN:
                flags.append("overrun")
        return {
            "node": node_id,
            "proto": self.proto,
            "seq": self.seq,
            "t_ms": self.t_ms,
            "range_g": self.range_g,
            "odr_hz": self.odr_hz,
            "n": self.n,
            "flags": flags,
            "axes": {
                name: {"mean_mg": a.mean_mg, "rms_mg": a.rms_mg, "peak_mg": a.peak_mg}
                for name, a in zip("xyz", self.axes)
            },
        }


@dataclass
class Pong:
    proto: int


@dataclass
class Info:
    proto: int
    fw_major: int
    fw_minor: int
    telem_proto: int
    devid: int
    rx_errors: int


@dataclass
class Ack:
    proto: int
    cmd: int
    status: int
    range_code: int
    odr_code: int


@dataclass
class Done:
    proto: int
    first_seq: int
    count: int


_TELEM_HDR = struct.Struct("<BBHIBBH")      # type, ver, seq, t_ms, range, odr, n
_AXES = struct.Struct("<hHHhHHhHH")


def parse_payload(p: bytes, supported_versions=(1, 2)):
    if len(p) < 2:
        raise ProtocolError("payload too short")
    mtype, ver = p[0], p[1]
    if ver not in supported_versions:
        raise ProtocolError(f"unsupported protocol version {ver}")

    if mtype == TELEMETRY:
        expected = _TELEM_HDR.size + (1 if ver >= 2 else 0) + _AXES.size
        if len(p) != expected:
            raise ProtocolError(f"telemetry v{ver} length {len(p)} != {expected}")
        _, _, seq, t_ms, rng, odr, n = _TELEM_HDR.unpack_from(p, 0)
        off = _TELEM_HDR.size
        flags = None
        if ver >= 2:
            flags = p[off]
            off += 1
        v = _AXES.unpack_from(p, off)
        axes = [AxisFeatures(v[i], v[i + 1], v[i + 2]) for i in (0, 3, 6)]
        if rng not in RANGE_G:
            raise ProtocolError("bad range code")
        return Telemetry(ver, seq, t_ms, rng, odr, n, flags, axes)
    if mtype == RSP_PONG and len(p) == 2:
        return Pong(ver)
    if mtype == RSP_INFO and len(p) == 8:
        major, minor, tp, devid, rxe = struct.unpack_from("<BBBBH", p, 2)
        return Info(ver, major, minor, tp, devid, rxe)
    if mtype == RSP_ACK and len(p) == 6:
        return Ack(ver, p[2], p[3], p[4], p[5])
    if mtype == RSP_DONE and len(p) == 6:
        first, count = struct.unpack_from("<HH", p, 2)
        return Done(ver, first, count)
    raise ProtocolError(f"unknown or malformed message type 0x{mtype:02x} len {len(p)}")


# ---------------------------------------------------------------- commands

def cmd_ping() -> bytes:
    return bytes([CMD_PING, CMD_PROTO_VERSION])


def cmd_get_info() -> bytes:
    return bytes([CMD_GET_INFO, CMD_PROTO_VERSION])


def cmd_set_config(range_code: int, odr_code: int) -> bytes:
    return bytes([CMD_SET_CONFIG, CMD_PROTO_VERSION, range_code, odr_code])


def cmd_start(windows: int) -> bytes:
    return bytes([CMD_START, CMD_PROTO_VERSION]) + struct.pack("<H", windows)


def cmd_quit() -> bytes:
    return bytes([CMD_QUIT, CMD_PROTO_VERSION])
