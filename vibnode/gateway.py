"""Edge gateway: receives the node's serial stream, validates frames,
tracks sequence numbers and publishes telemetry as JSON (MQTT or any callable).

GATEWAY_VERSIONS:
  "1.0"  original gateway. Understands telemetry protocol v1 only, and on any
         bad frame flushes its whole receive buffer (defect D3, see
         docs/root_cause_analysis.md).
  "1.1"  understands protocol v1 and v2; on a bad frame it drops only that
         frame and resynchronises at the next 0x00 delimiter.
"""
from __future__ import annotations

import json
from dataclasses import dataclass, field
from typing import Callable

from . import protocol as P

GATEWAY_VERSIONS = ("1.0", "1.1")
MAX_FRAME_BYTES = 256


@dataclass
class GatewayStats:
    frames_ok: int = 0
    framing_errors: int = 0         # COBS / CRC failures
    rejected: int = 0               # valid CRC but unsupported version or bad layout
    buffer_flushes: int = 0
    seq_lost: int = 0               # frames missing according to sequence gaps
    seq_out_of_order: int = 0
    published: int = 0


@dataclass
class Gateway:
    version: str = "1.1"
    node_id: str = "node-01"
    publisher: Callable[[str, str], None] | None = None
    stats: GatewayStats = field(default_factory=GatewayStats)
    telemetry: list = field(default_factory=list)
    responses: list = field(default_factory=list)

    def __post_init__(self):
        if self.version not in GATEWAY_VERSIONS:
            raise ValueError(f"unknown gateway version {self.version}")
        self.supported = (1,) if self.version == "1.0" else (1, 2)
        self._buf = bytearray()
        self._last_seq: int | None = None

    @property
    def topic(self) -> str:
        return f"vibnode/{self.node_id}/telemetry"

    def feed(self, chunk: bytes) -> list:
        """Process one receive chunk (one UART DMA buffer). Returns new messages."""
        self._buf += chunk
        new = []
        while True:
            idx = self._buf.find(0)
            if idx < 0:
                if len(self._buf) > MAX_FRAME_BYTES:      # no delimiter for too long
                    self._buf.clear()
                    self.stats.buffer_flushes += 1
                break
            raw = bytes(self._buf[:idx])
            del self._buf[:idx + 1]
            if not raw:
                continue
            try:
                msg = P.parse_payload(P.unframe(raw), self.supported)
            except P.FramingError:
                self.stats.framing_errors += 1
                if self.version == "1.0":
                    self._buf.clear()        # v1.0: flush everything after a bad frame
                    self.stats.buffer_flushes += 1
                continue
            except P.ProtocolError:
                self.stats.rejected += 1
                if self.version == "1.0":
                    self._buf.clear()
                    self.stats.buffer_flushes += 1
                continue
            self.stats.frames_ok += 1
            new.append(msg)
            if isinstance(msg, P.Telemetry):
                self._on_telemetry(msg)
            else:
                self.responses.append(msg)
        return new

    def _on_telemetry(self, t: P.Telemetry) -> None:
        if self._last_seq is not None:
            gap = (t.seq - self._last_seq - 1) & 0xFFFF
            if gap < 0x8000:
                self.stats.seq_lost += gap
            else:
                self.stats.seq_out_of_order += 1
        self._last_seq = t.seq
        self.telemetry.append(t)
        if self.publisher is not None:
            self.publisher(self.topic, json.dumps(t.to_json_dict(self.node_id)))
            self.stats.published += 1


class MqttPublisher:
    """Publishes to an MQTT broker with QoS 1 (paho-mqtt)."""

    def __init__(self, host: str = "127.0.0.1", port: int = 1883, client_id: str = "vibnode-gw"):
        import paho.mqtt.client as mqtt
        self._client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id=client_id)
        self._client.connect(host, port)
        self._client.loop_start()
        self._pending = []

    def __call__(self, topic: str, payload: str) -> None:
        self._pending.append(self._client.publish(topic, payload, qos=1))

    def close(self, timeout: float = 5.0) -> None:
        for info in self._pending:
            info.wait_for_publish(timeout)
        self._client.loop_stop()
        self._client.disconnect()
