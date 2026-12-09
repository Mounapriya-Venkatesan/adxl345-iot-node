# System Integration and Verification Test Plan

**System under test:** ADXL345 vibration-monitoring node (firmware) + serial link + edge gateway + MQTT broker
**Releases:** baseline = firmware 1.0 / gateway 1.0; candidate = firmware 1.1 / gateway 1.1
**Automation:** `python -m vibnode suite --fw <ver> --gw <ver>`; every test case is scripted and has numeric pass/fail limits.

## 1. System overview

```
 ADXL345 model ──SPI──▶ Node firmware (C) ──UART──▶ Link fault injector ──▶ Gateway (Python) ──MQTT──▶ Broker ──▶ Subscriber
 (register level)       driver, features,          (bit errors, drops,      COBS/CRC decode,          (mosquitto)
                        COBS/CRC framing            forced corruption)       seq tracking, JSON
```

The firmware in `firmware/src` is the code that would run on a microcontroller. It only reaches hardware
through `hal.h`. For integration testing, `firmware/sim/hal_sim.c` implements that layer on a PC:

- **SPI** goes to a register-level ADXL345 model (DEVID, BW_RATE, POWER_CTL, DATA_FORMAT, INT_SOURCE,
  DATAX0–DATAZ1). Data registers update at the output data rate (ODR), DATA_READY and OVERRUN behave as in
  the data sheet, and the registers are held during a multiple-byte read.
- **Timing** runs on a virtual microsecond clock: 4 µs per SPI byte (2 MHz SCLK) plus 2 µs chip-select overhead.
- **Interrupt load** (the "loaded" condition): before each SPI transaction, with 10% probability the firmware
  is delayed by up to 250 µs, which models ISR time from a radio stack or an RTOS.
- **UART** is the process's stdin/stdout. The gateway reads it in 64-byte chunks, like a DMA receive buffer.

Ground truth comes from three independent sources: the scenario (what acceleration was applied), a perfect
receiver on the clean byte stream (what the node really sent), and the link emulator's damage log (which
bytes the link corrupted or dropped).

## 2. Requirements

| ID | Requirement | Verified by |
|---|---|---|
| SYS-01 | The node shall identify the sensor (DEVID = 0xE5) and report firmware and protocol versions on request. If the sensor does not answer, the node shall refuse configuration and streaming. | TC-01 |
| SYS-02 | The node shall apply and acknowledge every valid range (±2/4/8/16 g) and ODR setting, report it in telemetry, and reject invalid settings without changing its configuration. | TC-02 |
| SYS-03 | The reported mean (DC) acceleration shall be within ±20 mg of the applied value on every axis at every range. | TC-03 |
| SYS-04 | Under interrupt load, per-window AC RMS shall be within ±3% (or ±5 mg) and peak within ±5% (or ±20 mg) of the applied vibration at 800 Hz and 3200 Hz ODR. | TC-04, TC-05 |
| SYS-05 | The node shall flag every window in which the sensor output clipped, and shall not flag in-range windows. | TC-06 |
| SYS-06 | The gateway shall accept no corrupted frame, and shall deliver every frame that a perfect receiver could recover from the damaged stream. | TC-07, TC-08 |
| SYS-07 | The gateway's frame-loss count, from sequence numbers, shall equal the actual loss. | TC-07, TC-08 |
| SYS-08 | A configuration command shall succeed through retries when the command or its reply is corrupted, and shall be applied exactly once. | TC-09 |
| SYS-09 | The gateway shall decode telemetry from every released firmware version, and shall reject an unknown protocol version without losing the valid frames around it. | TC-10 |
| SYS-10 | Every accepted telemetry window shall be published to MQTT (QoS 1) as JSON, in sequence order, with values identical to the gateway's. | TC-11 |

## 3. Test cases

| TC | Setup | Procedure | Pass criteria |
|---|---|---|---|
| TC-01 | Quiet system; second run with the sensor bus returning 0x00 | PING, GET_INFO, stream 2 windows; then GET_INFO, SET_CONFIG, START on the faulty bus | DEVID 0xE5, version matches build; faulty bus: ACK = SENSOR_FAULT, 0 windows streamed |
| TC-02 | Quiet; static tilt | 12 settings (4 ranges × 100/800/3200 Hz), 3 windows each; then range code 4 and ODR code 0x10 | All ACK OK and echoed in telemetry; window length = 256/ODR ± 2%; invalid codes get INVALID_ARG and the config is unchanged |
| TC-03 | Quiet; tilt (500, −300, 812) mg + 30 mg vibration | 10 windows at each range, 800 Hz | Worst mean error ≤ 20 mg |
| TC-04 | **Loaded**; ±2 g; X 800, Y 500, Z 1000+800 mg at 97 Hz | 40 windows at 800 Hz | Every window within SYS-04 limits |
| TC-05 | **Loaded**; same amplitudes at 413 Hz | 40 windows at 3200 Hz, raw-sample trace recorded | Every window within SYS-04 limits |
| TC-06 | Quiet; Z 1 g + 1.5 g on ±2 g range; control run in range | 20 + 20 windows | 20/20 clipped windows flagged, 0/20 false flags |
| TC-07 | Byte error rate 1e-3, drops 2.5e-4, seed 21 | 300 windows at 3200 Hz | 0 corrupted frames accepted; 0 recoverable frames missed; reported loss = actual loss |
| TC-08 | Byte error rate 1e-2, drops 2.5e-3 | 300 windows | as TC-07 |
| TC-09 | Downlink: corrupt next frame; then uplink: corrupt next frame | SET_CONFIG twice, GET_INFO, stream 3 windows | Both commands succeed on attempt 2; ±4 g applied once; node CRC error counter = 1 |
| TC-10 | Gateway under test vs firmware 1.0 and 1.1; crafted frame with version 9 | 20 windows from each; then [valid, v9, valid, valid] in 64-byte chunks | 20/20 decoded from each; v9 rejected; 3/3 valid frames kept |
| TC-11 | mosquitto on a free local port; subscriber on `vibnode/+/telemetry` | 25 windows published by the gateway | 25/25 received in order; schema fields present; values match |

## 4. Entry and exit criteria

- **Entry:** firmware builds with `-Wall -Wextra -Werror -pedantic`; C unit tests (`make test`) pass.
- **Exit (release 1.1):** 11/11 test cases pass; the baseline still fails exactly the test cases tied to its
  documented defects (checked in CI by `tests/test_integration.py`).

## 5. Out of scope / limits of this setup

- No physical hardware: SPI timing, interrupt load and the ADXL345 are modelled. The HAL is the porting seam
  for a real MCU, and the same test suite would run against a board through a USB-UART adapter.
- Sensor noise, offset and sensitivity tolerances are not modelled beyond white noise and quantisation.
