# Root Cause Analysis: Release 1.0 Defects

Integration testing of release 1.0 (firmware 1.0 + gateway 1.0) passed 5 of 11 test cases. The six
failures trace to three defects and one missing requirement. Each was fixed in release 1.1, which passes
11 of 11. Both releases stay buildable, so every finding below can be reproduced with
`python -m vibnode suite --fw 1.0 --gw 1.0`.

---

## D1. Wrong scale factor at ±4/8/16 g (TC-03)

**Symptom.** Static accuracy was correct at ±2 g but 2×, 4× and 8× too high at ±4, ±8 and ±16 g
(applied 812 mg; reported 1624, 3248 and 6496 mg).

**Isolation.** The error was an exact power of two that doubled with each range step, and it affected all
three axes equally. That pointed to the counts-to-mg conversion, not the sensor reading.

**Root cause.** The driver sets `FULL_RES` in DATA_FORMAT. In full-resolution mode the ADXL345 keeps
3.9 mg/LSB at every range and adds bits instead. Firmware 1.0 used the 10-bit-mode scale factor
(3.9 mg/LSB doubled per range step), which is only correct when `FULL_RES` is clear. The bug was
invisible at the default ±2 g range, where both formulas agree.

**Fix (fw 1.1).** `adxl345_mg_per_lsb()` returns 3.9 mg/LSB whenever `FULL_RES` is set.
**Verification.** TC-03: 812 mg at all four ranges, worst axis error 1 mg (limit 20 mg).

**Lesson.** A test that only runs at the default configuration cannot find configuration-dependent bugs:
sweep every setting the product exposes.

---

## D2. Torn register reads at 3200 Hz (TC-05)

**Symptom.** At 800 Hz every window passed (TC-04). At 3200 Hz with interrupt load, 37 of 40 windows failed.
Peaks were about 1 g too high (Y-axis peak 965 mg against a true 500 mg), while the mean and most of
the waveform were right.

**Isolation.** The raw-sample trace showed isolated single-sample spikes of about ±1 g
(`docs/figures/tearing_3200hz.png`). 1 g in full-resolution mode is 256 counts, the weight of one step
in the high byte. The simulator's instrumentation counted **898 torn reads**: the low and high byte of one
axis came from different samples.

**Root cause.** Firmware 1.0 read the six data registers with six separate SPI transactions. If the sensor
updates its registers between reading DATAx0 and DATAx1, and the high byte changed between those two
samples, the result is off by a multiple of 256 counts. At 800 Hz (1250 µs between samples) the read
finishes long before the next update. At 3200 Hz (312 µs), one interrupt during the read is enough.
The ADXL345 data sheet recommends a multiple-byte read of all data registers to prevent exactly this:
the device holds the registers until the transfer ends.

**Fix (fw 1.1).** One 7-byte multiple-byte SPI read (`0xF2`: read + MB + DATAX0).
**Verification.** TC-05: 40/40 windows pass, 0 torn reads. As a side effect, the shorter bus time cut
skipped samples under load from 1548 to 122 per 10240.

**Lesson.** Timing-dependent defects only appear under realistic load at the highest data rate. The
interrupt-load model is what made this visible.

---

## D3. Gateway lost good frames after any bad frame (TC-07, TC-08)

**Symptom.** At a byte error rate of 1e-3, 287 of 300 frames were recoverable, but gateway 1.0 accepted
only 136 (47% of what a perfect receiver gets). At 1e-2 it delivered 16.5% of recoverable frames.
It never accepted a corrupted frame, and its loss counter was correct, so the problem was loss, not
integrity.

**Isolation.** The link emulator's damage log showed far more lost frames than damaged frames. One
damaged byte typically cost several consecutive good frames, and the gateway's buffer-flush counter rose
with every CRC failure.

**Root cause.** On a CRC or COBS failure, gateway 1.0 cleared its entire receive buffer, which also held
the start of the next good frames in that 64-byte chunk. The next chunk then began mid-frame, failed
again and flushed again, so the gateway stayed out of sync until a chunk happened to start on a frame
boundary.

**Fix (gw 1.1).** Drop only the bytes up to the failing frame's 0x00 delimiter and keep parsing. COBS
guarantees the next byte starts a new frame.
**Verification.** TC-07 and TC-08 pass. In the 6-point sweep (3000 frames), gateway 1.1 delivered 100% of
recoverable frames at every error rate and accepted 0 corrupted frames.
Gateway 1.0 missed 1071 recoverable frames in the same sweep.

---

## R1. Missing requirement: clipping not reported (TC-06)

Protocol v1 has no status field, so a clipped window (Z 2.5 g on a ±2 g range) was reported as valid data.
Its RMS and peak values were wrong without any warning. **Fix:** protocol v2 adds a flags byte (SATURATED,
OVERRUN). Firmware 1.1 sets SATURATED when any sample reaches the range limit. TC-06: 20/20 clipped windows
flagged, 0/20 false flags.

**Consequence (TC-10).** Gateway 1.0 cannot decode v2 telemetry. Gateway 1.1 decodes v1 and v2, so the
release must be rolled out **gateway first, then nodes**.

---

## Open issue OI-1: overruns under heavy load are not flagged

At 3200 Hz under interrupt load, firmware 1.1 still skips about 1.2% of samples (122 of 10 362 generated).
The OVERRUN flag caught none of them, because the overrun usually happens between the INT_SOURCE read
and the data read, and the data read clears it. Accuracy still meets SYS-04, so this is not a test failure,
but the flag is not reliable.

**Proposed fix (1.2).** Use the ADXL345's 32-sample FIFO in stream mode with a watermark interrupt. Read
FIFO_STATUS for the entry count, then burst-read the entries. That removes the per-sample timing deadline
and lets the firmware detect real overflow.
