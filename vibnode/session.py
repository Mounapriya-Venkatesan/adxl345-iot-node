"""Drives one firmware process through the link emulator and a gateway.

Byte path:  node stdout -> uplink LinkEmulator -> 64-byte DMA chunks -> Gateway
            Gateway commands -> downlink LinkEmulator -> node stdin

An IdealDecoder reads the clean stream (before the link), which gives ground
truth: what the node really sent and where each frame sits in the stream.
"""
from __future__ import annotations

import bisect
import json
import os
import select
import subprocess
import time
from dataclasses import dataclass, field
from pathlib import Path

from . import protocol as P
from .gateway import Gateway
from .link import LinkEmulator

ROOT = Path(__file__).resolve().parent.parent
FIRMWARE_DIR = ROOT / "firmware"
FW_VERSIONS = ("1.0", "1.1")


def build_firmware() -> None:
    subprocess.run(["make", "-s", "-C", str(FIRMWARE_DIR)], check=True)


def firmware_binary(fw_version: str) -> Path:
    if fw_version not in FW_VERSIONS:
        raise ValueError(f"unknown firmware version {fw_version}")
    path = FIRMWARE_DIR / "build" / f"node_sim_v{fw_version.replace('.', '_')}"
    if not path.exists():
        build_firmware()
    return path


class NodeExited(Exception):
    pass


@dataclass
class FrameRecord:
    msg: object
    start: int      # offset of first byte in the clean uplink stream
    end: int        # offset of the 0x00 delimiter


class IdealDecoder:
    """Perfect receiver on the clean stream. Any error here is a firmware bug."""

    def __init__(self):
        self._buf = bytearray()
        self._offset = 0
        self._start = 0
        self.frames: list[FrameRecord] = []

    def feed(self, data: bytes) -> list[FrameRecord]:
        new = []
        for b in data:
            pos = self._offset
            self._offset += 1
            if b != 0:
                self._buf.append(b)
                continue
            raw = bytes(self._buf)
            self._buf.clear()
            start, self._start = self._start, pos + 1
            if raw:
                rec = FrameRecord(P.parse_payload(P.unframe(raw)), start, pos)
                self.frames.append(rec)
                new.append(rec)
        return new


@dataclass
class CommandRecord:
    name: str
    attempts: int
    ok: bool


@dataclass
class Session:
    fw_version: str
    gw_version: str
    sim: dict = field(default_factory=dict)
    uplink: LinkEmulator = field(default_factory=LinkEmulator)
    downlink: LinkEmulator = field(default_factory=LinkEmulator)
    publisher: object = None
    chunk: int = 64

    def __post_init__(self):
        args = [str(firmware_binary(self.fw_version))] + [f"{k}={v}" for k, v in self.sim.items()]
        self.proc = subprocess.Popen(args, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                     stderr=subprocess.PIPE, bufsize=0)
        self.gw = Gateway(self.gw_version, publisher=self.publisher)
        self.ideal = IdealDecoder()
        self.commands: list[CommandRecord] = []
        self.instrumentation: dict = {}

    # ------------------------------------------------------------ plumbing
    def _read(self, timeout: float):
        ready, _, _ = select.select([self.proc.stdout], [], [], max(timeout, 0.0))
        if not ready:
            return None
        data = os.read(self.proc.stdout.fileno(), 65536)
        if not data:
            raise NodeExited("node closed its UART")
        return data

    def _send(self, payload: bytes) -> None:
        self.proc.stdin.write(self.downlink.apply(P.frame(payload)))

    def pump_until(self, pred, timeout: float):
        """Read from the node until the ideal receiver sees a message matching
        pred (or timeout), then pass those bytes through the uplink to the gateway."""
        pending = bytearray()
        found = None
        deadline = time.monotonic() + timeout
        while found is None:
            data = self._read(deadline - time.monotonic())
            if data is None:
                break
            pending += data
            for rec in self.ideal.feed(data):
                if found is None and pred(rec.msg):
                    found = rec.msg
        wire = self.uplink.apply(bytes(pending))
        for i in range(0, len(wire), self.chunk):      # last chunk = idle-line flush
            self.gw.feed(wire[i:i + self.chunk])
        return found

    # ------------------------------------------------------------ commands
    def request(self, payload: bytes, expect: type, name: str, retries: int = 3,
                timeout: float = 0.3):
        """Send a command; resend until the gateway receives the expected reply."""
        for attempt in range(1, retries + 2):
            n_before = len(self.gw.responses)
            self._send(payload)
            self.pump_until(lambda m: isinstance(m, expect), timeout)
            for m in self.gw.responses[n_before:]:
                if isinstance(m, expect):
                    self.commands.append(CommandRecord(name, attempt, True))
                    return m
        self.commands.append(CommandRecord(name, retries + 1, False))
        return None

    def ping(self):
        return self.request(P.cmd_ping(), P.Pong, "PING")

    def info(self):
        return self.request(P.cmd_get_info(), P.Info, "GET_INFO")

    def configure(self, range_code: int, odr_code: int):
        return self.request(P.cmd_set_config(range_code, odr_code), P.Ack, "SET_CONFIG")

    def stream(self, windows: int, timeout: float = 120.0):
        """START is not resent (it is not idempotent). Returns the gateway's
        telemetry from this stream and the ideal receiver's Done message."""
        n_before = len(self.gw.telemetry)
        self._send(P.cmd_start(windows))
        done = self.pump_until(lambda m: isinstance(m, P.Done), timeout)
        return self.gw.telemetry[n_before:], done

    def close(self) -> dict:
        try:
            self.proc.stdin.write(P.frame(P.cmd_quit()))
            self.proc.stdin.close()
        except BrokenPipeError:
            pass
        self.proc.wait(timeout=10)
        err = self.proc.stderr.read().decode().strip().splitlines()
        self.instrumentation = json.loads(err[-1]) if err else {}
        return self.instrumentation

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        if self.proc.poll() is None:
            self.close()

    # ------------------------------------------------------------ ground truth
    def truth_telemetry(self) -> list[FrameRecord]:
        return [r for r in self.ideal.frames if isinstance(r.msg, P.Telemetry)]

    def link_metrics(self) -> dict:
        """Compare what the gateway accepted with what a perfect receiver could
        have recovered, given exactly which bytes the link damaged."""
        truth = self.truth_telemetry()
        damaged = sorted(self.uplink.damaged)

        def hit(lo: int, hi: int) -> bool:
            i = bisect.bisect_left(damaged, lo)
            return i < len(damaged) and damaged[i] <= hi

        recoverable = {r.msg.seq for r in truth if not hit(max(r.start - 1, 0), r.end)}
        truth_by_seq = {r.msg.seq: r.msg for r in truth}
        accepted = self.gw.telemetry
        accepted_seqs = {t.seq for t in accepted}
        false_accepts = sum(1 for t in accepted if truth_by_seq.get(t.seq) != t)
        if accepted_seqs:
            lo, hi = min(accepted_seqs), max(accepted_seqs)
            truth_lost_between = (hi - lo + 1) - len(accepted_seqs)
        else:
            truth_lost_between = 0
        return {
            "sent": len(truth),
            "damaged_bytes": len(damaged),
            "recoverable": len(recoverable),
            "accepted": len(accepted),
            "missed_recoverable": len(recoverable - accepted_seqs),
            "false_accepts": false_accepts,
            "seq_lost_reported": self.gw.stats.seq_lost,
            "seq_lost_actual": truth_lost_between,
            "framing_errors": self.gw.stats.framing_errors,
            "buffer_flushes": self.gw.stats.buffer_flushes,
        }
