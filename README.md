# ADXL345 IoT Vibration Node: Firmware, Gateway and System Integration Tests

A condition-monitoring sensor node built end to end and verified as a system. **C firmware** drives an
Analog Devices **ADXL345** accelerometer over SPI and computes vibration features. A **framed UART
protocol** carries them to a **Python edge gateway**, which publishes them to the cloud over **MQTT**.
An **automated integration and verification suite** with requirement-traced test cases, fault injection
and root-cause analysis checks the whole chain.

Testing release 1.0 found **3 defects and 1 missing requirement** (5/11 test cases passed). Release 1.1
fixes all four and passes **11/11**.

![CI](https://github.com/Mounapriya-Venkatesan/adxl345-iot-node/actions/workflows/ci.yml/badge.svg)

```
 ADXL345 model ──SPI──▶ Node firmware (C) ──UART──▶ Link fault injector ──▶ Gateway (Python) ──MQTT──▶ mosquitto ──▶ subscriber
 register-level        driver · features ·         bit errors · drops ·    COBS/CRC · seq tracking ·
 + interrupt load      COBS/CRC framing             forced corruption       JSON · retries
```

> **What is real and what is simulated.** The firmware, protocol, gateway, MQTT path and tests are real
> code that runs. The **hardware is modelled**: a register-level ADXL345 model and a host hardware
> abstraction layer (HAL) with SPI timing and interrupt load stand in for a board. The firmware only
> touches hardware through `firmware/include/hal.h`, so porting it means writing that one file for an MCU.

## Results

| Test case | Requirement | Release 1.0 | Release 1.1 |
|---|---|---|---|
| TC-01 Sensor bring-up and identification (incl. dead SPI bus) | SYS-01 | PASS | PASS |
| TC-02 Range / ODR configuration, invalid-command rejection (12 settings) | SYS-02 | PASS | PASS |
| TC-03 Static accuracy at ±2/4/8/16 g | SYS-03 | **FAIL** | PASS |
| TC-04 Dynamic accuracy at 800 Hz under interrupt load | SYS-04 | PASS | PASS |
| TC-05 Dynamic accuracy at 3200 Hz under interrupt load | SYS-04 | **FAIL** | PASS |
| TC-06 Clipping flagged in telemetry | SYS-05 | **FAIL** | PASS |
| TC-07 Link integrity, byte error rate 1e-3 | SYS-06/07 | **FAIL** | PASS |
| TC-08 Link integrity, byte error rate 1e-2 | SYS-06/07 | **FAIL** | PASS |
| TC-09 Command retry after corrupted command / reply | SYS-08 | PASS | PASS |
| TC-10 Gateway / firmware interoperability | SYS-09 | **FAIL** | PASS |
| TC-11 Cloud publish over MQTT (mosquitto, QoS 1) | SYS-10 | PASS | PASS |
| **Total** | | **5/11** | **11/11** |

Full output: [`docs/test_report.md`](docs/test_report.md). Requirements and pass/fail limits:
[`docs/test_plan.md`](docs/test_plan.md).

## What the tests found

Full write-ups, with isolation steps: [`docs/root_cause_analysis.md`](docs/root_cause_analysis.md).

**D1. Scale factor wrong above ±2 g.** The driver enables FULL_RES (constant 3.9 mg/LSB) but converted
counts with the 10-bit-mode factor. Readings were 2×/4×/8× too high at ±4/8/16 g and correct at the
default ±2 g, which is why the default-config test missed it.

![Range sweep](docs/figures/range_sweep.png)

**D2. Torn register reads at 3200 Hz.** Six single-byte SPI reads let the sensor update between the low
and high byte of an axis, so some samples were off by about 1 g (898 torn reads in 10 240 samples;
37/40 windows failed). It never happened at 800 Hz. The fix is the multiple-byte read the ADXL345
data sheet recommends: 0 torn reads, and 92% fewer samples skipped under load (1548 → 122).

![Torn reads](docs/figures/tearing_3200hz.png)

**D3. Gateway lost good frames after any bad frame.** On a CRC failure, gateway 1.0 flushed its whole
receive buffer and stayed out of sync for several frames. At a byte error rate of 1e-3 it delivered 47%
of the frames a perfect receiver could recover. Gateway 1.1 resynchronises at the next COBS delimiter
and delivers **100% of recoverable frames at every error rate tested, with 0 corrupted frames accepted**
across the 3000-frame sweep.

![Link sweep](docs/figures/link_sweep.png)

**R1. Clipping not reported.** Protocol v1 had no status field. v2 adds SATURATED/OVERRUN flags, which
also means **the gateway must be updated before the nodes** (TC-10: gateway 1.0 rejects all v2 telemetry).

**Open issue OI-1.** At 3200 Hz under load, 1.1 still skips about 1.2% of samples without flagging them.
Accuracy still meets the requirement. The planned fix is the ADXL345's 32-sample FIFO.

## Run it

Requirements: gcc, make, Python 3.10+, and optionally `mosquitto` for TC-11.

```bash
pip install -r requirements.txt
make -C firmware && make -C firmware test         # build both firmware releases, run C unit tests
python -m vibnode suite --fw 1.1 --gw 1.1         # 11/11
python -m vibnode suite --fw 1.0 --gw 1.0         # 5/11: reproduces the defects
python -m vibnode report                          # both releases + link sweep -> docs/
python -m pytest                                  # 33 tests, incl. end-to-end
```

Runs are seeded, so results repeat exactly. The whole suite takes a few seconds.

## Repository layout

```
firmware/
  include/  hal.h, adxl345.h, proto.h, vib_features.h
  src/      adxl345.c (SPI driver), proto.c (CRC-16, COBS), vib_features.c, main.c
  sim/      hal_sim.c (host HAL: SPI timing, interrupt load, UART on stdio), adxl345_model.c
  tests/    test_proto.c (C unit tests)
vibnode/
  protocol.py   message formats, COBS, CRC (mirrors proto.h)
  gateway.py    frame decoding, resync, sequence tracking, MQTT publisher
  link.py       serial-link fault injector with a damage log
  session.py    drives a firmware process; perfect-receiver ground truth
  testcases.py  TC-01..TC-11 with pass/fail limits
  report.py     report and figures
docs/           test plan, protocol spec, root-cause analysis, test report, figures, raw results
tests/          pytest: protocol, gateway, end-to-end
```

## Design notes

- **ADXL345 driver:** configures in standby, sets FULL_RES and range, sets BW_RATE, then measure mode.
  It polls DATA_READY in INT_SOURCE and burst-reads DATAX0..DATAZ1 (SPI address byte 0xF2). It checks
  DEVID = 0xE5 at boot and refuses to stream if the bus is dead.
- **Features:** mean (tilt/gravity), AC RMS and AC peak per axis over a 256-sample window. These are
  standard inputs to machine-condition alarms.
- **Protocol:** COBS framing with a 0x00 delimiter makes resynchronisation trivial. CRC-16/CCITT-FALSE
  is checked on both ends. Sequence numbers let the gateway count loss. Commands are retried only
  when idempotent. Details: [`docs/protocol.md`](docs/protocol.md).
- **Ground truth:** pass/fail never relies on the code under test judging itself. Expected values come
  from the scenario, from a perfect receiver on the clean byte stream, and from the link emulator's log
  of damaged bytes.

## License

MIT
