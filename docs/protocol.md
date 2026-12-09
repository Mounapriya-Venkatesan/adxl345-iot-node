# Serial Protocol (node ↔ gateway)

**Framing:** `COBS( payload || CRC16 ) || 0x00`

- CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF, no reflection), little-endian, over the payload.
- COBS removes every 0x00 from the frame, so 0x00 only ever appears as the delimiter. A receiver that
  loses sync discards bytes up to the next 0x00 and is back in sync on the following frame.
- All multi-byte fields are little-endian. Byte 0 is the message type, byte 1 the protocol version.

## Commands (gateway → node), version 1

| Type | Name | Payload after [type, ver] | Reply |
|---|---|---|---|
| 0x01 | PING | — | PONG |
| 0x02 | GET_INFO | — | INFO |
| 0x03 | SET_CONFIG | range_code u8 (0–3), odr_code u8 (0x06–0x0F) | ACK |
| 0x04 | START | windows u16 | TELEMETRY × n, then DONE |
| 0x05 | QUIT | — (simulator only) | — |

SET_CONFIG is idempotent, so the gateway may resend it (3 retries, 300 ms timeout). START is not
resent: a lost DONE must not start a second stream.

## Replies (node → gateway)

| Type | Name | Payload after [type, ver] |
|---|---|---|
| 0x81 | PONG | — |
| 0x82 | INFO | fw_major u8, fw_minor u8, telemetry_proto u8, devid u8, rx_crc_errors u16 |
| 0x83 | ACK | command u8, status u8 (0 OK, 1 INVALID_ARG, 2 SENSOR_FAULT), range_code u8, odr_code u8 |
| 0x84 | DONE | first_seq u16, count u16 |

## Telemetry (0x10)

| Field | v1 (fw 1.0) | v2 (fw 1.1) |
|---|---|---|
| type, ver | u8, u8 = 1 | u8, u8 = 2 |
| seq | u16 (wraps) | u16 |
| t_ms | u32, node time at window start | u32 |
| range_code, odr_code | u8, u8 | u8, u8 |
| n | u16 = 256 samples | u16 |
| flags | — | u8: bit0 SATURATED, bit1 OVERRUN |
| per axis X, Y, Z | mean i16 mg, rms u16 mg, peak u16 mg | same |
| **payload length** | **30 bytes** | **31 bytes** |

On the wire a v2 telemetry frame is 31 + 2 (CRC) + 1 (COBS) + 1 (delimiter) = **35 bytes**.

## Compatibility rule

The gateway accepts every telemetry version that has been released (1.1 accepts v1 and v2) and rejects
anything else as a protocol error, without affecting the frames around it. **Deployment order: update the
gateway before the nodes.** Gateway 1.0 rejects all v2 telemetry (TC-10, baseline).

## MQTT

Topic `vibnode/<node_id>/telemetry`, QoS 1, one JSON document per window (captured from TC-11's setup):

```json
{"node": "node-01", "proto": 2, "seq": 2, "t_ms": 640, "range_g": 2, "odr_hz": 800.0, "n": 256, "flags": [],
 "axes": {"x": {"mean_mg": 0, "rms_mg": 566, "peak_mg": 811},
          "y": {"mean_mg": 1, "rms_mg": 354, "peak_mg": 508},
          "z": {"mean_mg": 1000, "rms_mg": 565, "peak_mg": 802}}}
```
