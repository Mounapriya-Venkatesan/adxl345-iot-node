"""System integration and verification test cases, traced to the
requirements in docs/test_plan.md. Each test case drives the real firmware
binary, the link emulator and the gateway, then checks the results against
the requirement's pass/fail limits."""
from __future__ import annotations

import json
import math
import shutil
import socket
import struct
import subprocess
import time
from dataclasses import asdict, dataclass, field
from pathlib import Path

from . import protocol as P
from .gateway import Gateway, MqttPublisher
from .link import LinkEmulator
from .session import Session

# ------------------------------------------------------------------ scenarios
QUIET = {"preempt_p": 0.0, "preempt_max_us": 0}
LOADED = {"preempt_p": 0.10, "preempt_max_us": 250}     # 10% of SPI calls delayed up to 250 us

DYNAMIC = {"gx": 0, "gy": 0, "gz": 1000, "ax": 800, "ay": 500, "az": 800, "noise": 4}
STATIC_TILT = {"gx": 500, "gy": -300, "gz": 812, "ax": 30, "ay": 30, "az": 30, "f": 97, "noise": 4}
CLIPPING = {"gx": 0, "gy": 0, "gz": 1000, "ax": 200, "ay": 200, "az": 1500, "f": 97, "noise": 4}

ODR_800, ODR_3200, ODR_100 = 0x0D, 0x0F, 0x0A

# ------------------------------------------------------------------ limits
MEAN_TOL_MG = 20.0
RMS_TOL_PCT, RMS_TOL_MG = 3.0, 5.0
PEAK_TOL_PCT, PEAK_TOL_MG = 5.0, 20.0
QUANT_MG = 3.9


@dataclass
class TCResult:
    tc: str
    title: str
    requirements: list[str]
    passed: bool | None            # None = skipped
    checks: list[str] = field(default_factory=list)
    data: dict = field(default_factory=dict)

    @property
    def verdict(self) -> str:
        return "SKIP" if self.passed is None else ("PASS" if self.passed else "FAIL")


def expected_features(sim: dict) -> list[tuple[float, float, float]]:
    """(mean, rms, peak) per axis that a correct node should report."""
    out = []
    noise = sim.get("noise", 4.0)
    for a in "xyz":
        g, amp = sim.get("g" + a, 0.0), sim.get("a" + a, 0.0)
        rms = math.sqrt(amp ** 2 / 2 + noise ** 2 + QUANT_MG ** 2 / 12)
        out.append((g, rms, amp))
    return out


def window_errors(t: P.Telemetry, sim: dict, check_dynamic: bool = True) -> list[str]:
    errs = []
    for name, ax, (mean, rms, peak) in zip("xyz", t.axes, expected_features(sim)):
        if abs(ax.mean_mg - mean) > MEAN_TOL_MG:
            errs.append(f"{name} mean {ax.mean_mg} mg vs {mean:.0f}")
        if check_dynamic:
            if abs(ax.rms_mg - rms) > max(RMS_TOL_PCT / 100 * rms, RMS_TOL_MG):
                errs.append(f"{name} rms {ax.rms_mg} mg vs {rms:.0f}")
            if abs(ax.peak_mg - peak) > max(PEAK_TOL_PCT / 100 * peak, PEAK_TOL_MG):
                errs.append(f"{name} peak {ax.peak_mg} mg vs {peak:.0f}")
    return errs


# ------------------------------------------------------------------ test cases

def tc01_bringup(fw: str, gw: str, out: Path) -> TCResult:
    r = TCResult("TC-01", "Sensor bring-up and identification", ["SYS-01"], True)
    expect_proto = 1 if fw == "1.0" else 2
    with Session(fw, gw, sim=dict(QUIET)) as s:
        pong = s.ping()
        info = s.info()
        tel, done = s.stream(2)
        s.close()
    ok = pong is not None and info is not None and info.devid == 0xE5 \
        and (info.fw_major, info.fw_minor) == tuple(int(x) for x in fw.split(".")) \
        and info.telem_proto == expect_proto and len(tel) == 2
    r.checks.append(f"PING answered: {pong is not None}; DEVID 0x{info.devid:02X} "
                    f"(expect 0xE5); firmware {info.fw_major}.{info.fw_minor}; "
                    f"telemetry protocol v{info.telem_proto}; 2/2 windows: {len(tel) == 2}"
                    if info else "GET_INFO not answered")
    r.passed &= ok

    with Session(fw, gw, sim=dict(QUIET, devid=0x00)) as s:        # sensor absent / bus fault
        info = s.info()
        ack = s.configure(0, ODR_800)
        tel, done = s.stream(5)
        s.close()
    ok = info is not None and info.devid == 0x00 and ack is not None \
        and ack.status == P.ACK_SENSOR_FAULT and done is not None and done.count == 0 and not tel
    r.checks.append(f"Bus fault (DEVID reads 0x00): config refused with SENSOR_FAULT: "
                    f"{ack is not None and ack.status == P.ACK_SENSOR_FAULT}; "
                    f"streaming refused: {done is not None and done.count == 0 and not tel}")
    r.passed &= ok
    return r


def tc02_config(fw: str, gw: str, out: Path) -> TCResult:
    r = TCResult("TC-02", "Range / ODR configuration and invalid-command rejection", ["SYS-02"], True)
    combos = [(rc, oc) for rc in range(4) for oc in (ODR_100, ODR_800, ODR_3200)]
    bad = []
    with Session(fw, gw, sim=dict(QUIET, **STATIC_TILT)) as s:
        for rc, oc in combos:
            ack = s.configure(rc, oc)
            tel, _ = s.stream(3)
            exp_ms = 256 / P.ODR_CODES[oc] * 1000
            durations = [b.t_ms - a.t_ms for a, b in zip(tel, tel[1:])]
            ok = ack is not None and ack.status == P.ACK_OK and (ack.range_code, ack.odr_code) == (rc, oc) \
                and len(tel) == 3 and all((t.range_code, t.odr_code) == (rc, oc) for t in tel) \
                and all(abs(d - exp_ms) <= 0.02 * exp_ms + 1 for d in durations)
            if not ok:
                bad.append(f"+-{P.RANGE_G[rc]} g @ {P.ODR_CODES[oc]} Hz")
        ack_r = s.configure(4, ODR_800)
        ack_o = s.configure(0, 0x10)
        s.close()
    r.checks.append(f"{len(combos) - len(bad)}/{len(combos)} range x ODR settings acknowledged, "
                    f"reported in telemetry, and window length = 256 / ODR"
                    + (f"; failed: {', '.join(bad)}" if bad else ""))
    rej = all(a is not None and a.status == P.ACK_INVALID_ARG and (a.range_code, a.odr_code) == (3, ODR_3200)
              for a in (ack_r, ack_o))
    r.checks.append(f"Invalid range code 4 and ODR code 0x10 rejected, previous config kept: {rej}")
    r.passed = not bad and rej
    return r


def tc03_static_accuracy(fw: str, gw: str, out: Path) -> TCResult:
    r = TCResult("TC-03", "Static (DC) accuracy at +-2/4/8/16 g", ["SYS-03"], True)
    per_range = {}
    with Session(fw, gw, sim=dict(QUIET, **STATIC_TILT, seed=3)) as s:
        for rc in range(4):
            s.configure(rc, ODR_800)
            tel, _ = s.stream(10)
            worst = max(abs(ax.mean_mg - g) for t in tel for ax, (g, _, _) in
                        zip(t.axes, expected_features(STATIC_TILT)))
            mean_z = sum(t.axes[2].mean_mg for t in tel) / len(tel)
            per_range[P.RANGE_G[rc]] = {"worst_mean_error_mg": worst, "mean_z_mg": round(mean_z, 1)}
            ok = worst <= MEAN_TOL_MG
            r.passed &= ok
            r.checks.append(f"+-{P.RANGE_G[rc]:>2} g: Z mean {mean_z:7.1f} mg (applied 812); "
                            f"worst axis error {worst:.0f} mg (limit {MEAN_TOL_MG:.0f}) "
                            f"{'ok' if ok else 'FAIL'}")
        s.close()
    r.data["per_range"] = per_range
    return r


def _dynamic(tc: str, odr: int, freq: float, fw: str, gw: str, out: Path, trace: bool) -> TCResult:
    hz = P.ODR_CODES[odr]
    r = TCResult(tc, f"Dynamic accuracy at {hz} Hz under interrupt load", ["SYS-04"], True)
    sim = dict(LOADED, **DYNAMIC, f=freq, seed=11)
    if trace:
        sim["trace"] = str(out / f"trace_fw{fw}_{hz}hz.csv")
    with Session(fw, gw, sim=sim) as s:
        s.configure(0, odr)
        tel, _ = s.stream(40)
        inst = s.close()
    fails = [(t.seq, window_errors(t, sim)) for t in tel]
    fails = [(seq, e) for seq, e in fails if e]
    peak_err = [max(abs(ax.peak_mg - pk) for ax, (_, _, pk) in zip(t.axes, expected_features(sim)))
                for t in tel]
    r.passed = len(tel) == 40 and not fails
    r.checks.append(f"{40 - len(fails)}/40 windows within mean/RMS/peak limits"
                    + (f"; first failure: window {fails[0][0]}: {fails[0][1][0]}" if fails else ""))
    torn, read = inst.get("torn_reads", 0), inst.get("samples_read", 0)
    skipped = inst.get("samples_generated", 0) - read
    r.checks.append(f"Instrumentation: {read} samples read, {torn} torn register reads, "
                    f"{skipped} samples skipped by firmware, {inst.get('preemptions', 0)} preemptions")
    r.data.update(instrumentation=inst, failing_windows=len(fails), peak_error_mg=peak_err,
                  skipped_samples=skipped)
    return r


def tc04_dynamic_800(fw, gw, out):
    return _dynamic("TC-04", ODR_800, 97.0, fw, gw, out, trace=False)


def tc05_dynamic_3200(fw, gw, out):
    return _dynamic("TC-05", ODR_3200, 413.0, fw, gw, out, trace=True)


def tc06_saturation(fw: str, gw: str, out: Path) -> TCResult:
    r = TCResult("TC-06", "Saturation (clipping) flagged in telemetry", ["SYS-05"], True)
    with Session(fw, gw, sim=dict(QUIET, **CLIPPING)) as s:
        s.configure(0, ODR_800)
        clip, _ = s.stream(20)
        s.close()
    with Session(fw, gw, sim=dict(QUIET, **DYNAMIC, f=97)) as s:
        s.configure(0, ODR_800)
        clean, _ = s.stream(20)
        s.close()
    has_flags = all(t.flags is not None for t in clip + clean)
    n_clip = sum(t.saturated for t in clip)
    n_false = sum(t.saturated for t in clean)
    r.passed = has_flags and n_clip == len(clip) == 20 and n_false == 0
    if not has_flags:
        r.checks.append("Telemetry has no flags field (protocol v1): clipping cannot be reported")
    r.checks.append(f"Clipping input (Z 1 g + 1.5 g on +-2 g range): {n_clip}/20 windows flagged")
    r.checks.append(f"In-range input: {n_false}/20 windows falsely flagged")
    return r


def _link(tc: str, ber: float, fw: str, gw: str, out: Path) -> TCResult:
    r = TCResult(tc, f"Link integrity at byte error rate {ber:g}", ["SYS-06", "SYS-07"], True)
    up = LinkEmulator(byte_error_rate=ber, drop_rate=ber / 4, seed=21)
    with Session(fw, gw, sim=dict(QUIET, **DYNAMIC, f=413), uplink=up) as s:
        s.configure(0, ODR_3200)
        s.stream(300)
        s.close()
        m = s.link_metrics()
    r.data["link"] = m
    eff = m["accepted"] / m["recoverable"] if m["recoverable"] else 1.0
    r.checks.append(f"{m['sent']} frames sent, {m['damaged_bytes']} bytes damaged; perfect receiver "
                    f"could recover {m['recoverable']}; gateway accepted {m['accepted']} "
                    f"({eff:.1%} of recoverable)")
    r.checks.append(f"Corrupted frames accepted: {m['false_accepts']} (limit 0)")
    r.checks.append(f"Frames lost, by sequence gaps: reported {m['seq_lost_reported']}, "
                    f"actual {m['seq_lost_actual']}")
    r.passed = m["false_accepts"] == 0 and m["missed_recoverable"] == 0 \
        and m["seq_lost_reported"] == m["seq_lost_actual"]
    return r


def tc07_link_1e3(fw, gw, out):
    return _link("TC-07", 1e-3, fw, gw, out)


def tc08_link_1e2(fw, gw, out):
    return _link("TC-08", 1e-2, fw, gw, out)


def tc09_retry(fw: str, gw: str, out: Path) -> TCResult:
    r = TCResult("TC-09", "Command retry after a corrupted command or reply", ["SYS-08"], True)
    down, up = LinkEmulator(corrupt_next_frames=1), LinkEmulator()
    with Session(fw, gw, sim=dict(QUIET, **STATIC_TILT), uplink=up, downlink=down) as s:
        ack1 = s.configure(0, ODR_800)                  # first attempt corrupted on the way in
        up.corrupt_next_frames = 1
        ack2 = s.configure(1, ODR_800)                  # first reply corrupted on the way out
        info = s.info()
        tel, _ = s.stream(3)
        s.close()
        attempts = [c.attempts for c in s.commands if c.name == "SET_CONFIG"]
    ok1 = ack1 is not None and ack1.status == P.ACK_OK and attempts[0] == 2
    ok2 = ack2 is not None and ack2.status == P.ACK_OK and attempts[1] == 2
    applied = len(tel) == 3 and all(t.range_code == 1 for t in tel)
    r.checks.append(f"Corrupted command: node discarded it, gateway retried, ACK on attempt {attempts[0]}")
    r.checks.append(f"Corrupted ACK: gateway retried, ACK on attempt {attempts[1]}; "
                    f"setting applied once (+-4 g in telemetry): {applied}")
    r.checks.append(f"Node CRC error counter: {info.rx_errors if info else '?'} (expect 1)")
    r.passed = ok1 and ok2 and applied and info is not None and info.rx_errors == 1
    return r


def tc10_interop(fw: str, gw: str, out: Path) -> TCResult:
    """Uses the gateway under test against both firmware releases."""
    r = TCResult("TC-10", "Gateway / firmware interoperability", ["SYS-09"], True)
    for node_fw in ("1.0", "1.1"):
        with Session(node_fw, gw, sim=dict(QUIET, **STATIC_TILT)) as s:
            s.configure(0, ODR_800)
            tel, _ = s.stream(20)
            s.close()
            rej = s.gw.stats.rejected
        ok = len(tel) == 20
        r.passed &= ok
        r.checks.append(f"Gateway {gw} with firmware {node_fw} (telemetry v{1 if node_fw == '1.0' else 2}): "
                        f"{len(tel)}/20 windows decoded, {rej} rejected")
        if node_fw == "1.0":
            v1_frames = [rec.msg for rec in s.truth_telemetry()][:3]
    # Unknown protocol version in the middle of a valid stream
    payloads = [_telemetry_payload_v1(t) for t in v1_frames]
    unknown = bytearray(payloads[0])
    unknown[1] = 9
    stream = P.frame(payloads[0]) + P.frame(bytes(unknown)) + P.frame(payloads[1]) + P.frame(payloads[2])
    g = Gateway(gw)
    for i in range(0, len(stream), 64):
        g.feed(stream[i:i + 64])
    ok = g.stats.rejected == 1 and len(g.telemetry) == 3
    r.passed &= ok
    r.checks.append(f"Unknown protocol version 9 between valid frames: rejected {g.stats.rejected}, "
                    f"valid frames kept {len(g.telemetry)}/3")
    return r


def _telemetry_payload_v1(t: P.Telemetry) -> bytes:
    p = struct.pack("<BBHIBBH", P.TELEMETRY, 1, t.seq, t.t_ms, t.range_code, t.odr_code, t.n)
    for a in t.axes:
        p += struct.pack("<hHH", a.mean_mg, a.rms_mg, a.peak_mg)
    return p


def _free_port() -> int:
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        return sock.getsockname()[1]


def _wait_for_port(port: int, proc, timeout: float) -> bool:
    deadline = time.time() + timeout
    while time.time() < deadline:
        if proc.poll() is not None:
            return False
        with socket.socket() as sock:
            sock.settimeout(0.2)
            if sock.connect_ex(("127.0.0.1", port)) == 0:
                return True
        time.sleep(0.1)
    return False


def tc11_mqtt(fw: str, gw: str, out: Path) -> TCResult:
    r = TCResult("TC-11", "Cloud publish over MQTT", ["SYS-10"], None)
    broker = shutil.which("mosquitto")
    if not broker:
        r.checks.append("Skipped: mosquitto broker not installed")
        return r
    try:
        import paho.mqtt.client as mqtt
    except ImportError:
        r.checks.append("Skipped: paho-mqtt not installed")
        return r
    port = _free_port()
    # No config file: mosquitto 2.x then listens on localhost only, anonymous
    # (Ubuntu's AppArmor profile blocks config files outside /etc/mosquitto).
    proc = subprocess.Popen([broker, "-p", str(port)], stdout=subprocess.PIPE,
                            stderr=subprocess.STDOUT)
    try:
        if not _wait_for_port(port, proc, timeout=10.0):
            out_txt = proc.stdout.read().decode(errors="replace") if proc.poll() is not None else ""
            r.passed = False
            r.checks.append(f"MQTT broker did not start on port {port}: {out_txt.strip()[-300:] or 'no output'}")
            return r
        received = []
        sub = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id="tc11-sub")
        sub.on_message = lambda c, u, msg: received.append((msg.topic, json.loads(msg.payload)))
        sub.connect("127.0.0.1", port)
        sub.subscribe("vibnode/+/telemetry", qos=1)
        sub.loop_start()
        time.sleep(0.3)
        pub = MqttPublisher("127.0.0.1", port)
        with Session(fw, gw, sim=dict(QUIET, **DYNAMIC, f=97), publisher=pub) as s:
            s.configure(0, ODR_800)
            tel, _ = s.stream(25)
            s.close()
        pub.close()
        deadline = time.time() + 5
        while len(received) < len(tel) and time.time() < deadline:
            time.sleep(0.05)
        sub.loop_stop()
        sub.disconnect()
    finally:
        proc.terminate()
        proc.wait(timeout=5)
    seqs = [m["seq"] for _, m in received]
    keys_ok = all({"node", "proto", "seq", "t_ms", "range_g", "odr_hz", "flags", "axes"} <= m.keys()
                  for _, m in received)
    match = all(m["axes"]["z"]["rms_mg"] == t.axes[2].rms_mg and m["seq"] == t.seq
                for (_, m), t in zip(received, tel))
    r.passed = len(received) == len(tel) == 25 and seqs == sorted(seqs) and keys_ok and match
    r.checks.append(f"{len(received)}/{len(tel)} telemetry messages received by an MQTT subscriber "
                    f"(QoS 1, topic vibnode/node-01/telemetry), in sequence order: {seqs == sorted(seqs)}")
    r.checks.append(f"JSON schema fields present: {keys_ok}; values match gateway: {match}")
    return r


ALL_TESTS = [tc01_bringup, tc02_config, tc03_static_accuracy, tc04_dynamic_800, tc05_dynamic_3200,
             tc06_saturation, tc07_link_1e3, tc08_link_1e2, tc09_retry, tc10_interop, tc11_mqtt]


def run_suite(fw: str, gw: str, out: Path, only: list[str] | None = None, verbose=True) -> list[TCResult]:
    out.mkdir(parents=True, exist_ok=True)
    results = []
    for fn in ALL_TESTS:
        tc_id = "TC-" + fn.__name__[2:4]
        if only and tc_id not in only:
            continue
        t0 = time.time()
        res = fn(fw, gw, out)
        res.data["duration_s"] = round(time.time() - t0, 2)
        results.append(res)
        if verbose:
            print(f"  {res.tc} {res.verdict:4}  {res.title}")
            for c in res.checks:
                print(f"           - {c}")
    (out / "results.json").write_text(json.dumps(
        {"firmware": fw, "gateway": gw, "results": [asdict(x) | {"verdict": x.verdict} for x in results]},
        indent=2))
    return results
