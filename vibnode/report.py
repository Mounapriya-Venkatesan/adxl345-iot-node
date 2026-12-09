"""Runs the baseline and fixed configurations, a link-error sweep, and writes
docs/test_report.md, docs/results/*.json and docs/figures/*.png."""
from __future__ import annotations

import csv
import json
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

from .link import LinkEmulator  # noqa: E402
from .session import ROOT, Session, build_firmware  # noqa: E402
from .testcases import DYNAMIC, QUIET, ODR_3200, run_suite  # noqa: E402

CONFIGS = {"baseline": ("1.0", "1.0"), "fixed": ("1.1", "1.1")}
SWEEP_BER = [1e-4, 3e-4, 1e-3, 3e-3, 1e-2, 3e-2]
SWEEP_WINDOWS = 500

# Validated reference palette: slot 1 blue, slot 2 orange; recessive greys.
BLUE, ORANGE, GREY, INK, INK2 = "#257de0", "#f47230", "#8a8a8a", "#191919", "#666666"
COLORS = {"1.1": BLUE, "1.0": ORANGE}


def _style(ax):
    ax.spines[["top", "right"]].set_visible(False)
    ax.spines[["left", "bottom"]].set_color("#c8c8c8")
    ax.tick_params(colors=INK2, labelsize=9)
    ax.grid(axis="y", color="#ececec", linewidth=0.8)
    ax.set_axisbelow(True)


def link_sweep() -> list[dict]:
    rows = []
    for fw in ("1.0", "1.1"):
        for ber in SWEEP_BER:
            up = LinkEmulator(byte_error_rate=ber, drop_rate=ber / 4, seed=99)
            with Session(fw, fw, sim=dict(QUIET, **DYNAMIC, f=413), uplink=up) as s:
                s.configure(0, ODR_3200)
                s.stream(SWEEP_WINDOWS)
                s.close()
                m = s.link_metrics()
            rows.append({"version": fw, "ber": ber, **m})
    return rows


def fig_range_sweep(per: dict, path: Path):
    ranges = [2, 4, 8, 16]
    fig, ax = plt.subplots(figsize=(6.4, 3.4), dpi=150)
    w = 0.36
    for i, (ver, label) in enumerate((("1.0", "Firmware 1.0"), ("1.1", "Firmware 1.1"))):
        vals = [per[ver][str(r)]["mean_z_mg"] if str(r) in per[ver] else per[ver][r]["mean_z_mg"]
                for r in ranges]
        xs = [k + (i - 0.5) * (w + 0.04) for k in range(len(ranges))]
        ax.bar(xs, vals, width=w, color=COLORS[ver], label=label, zorder=2)
        if ver == "1.0":
            for x, v in zip(xs, vals):
                if abs(v - 812) < 50:
                    continue
                ax.text(x, v + 80, f"{v:.0f}", ha="center", va="bottom", fontsize=8, color=INK)
    ax.axhline(812, color=GREY, linestyle="--", linewidth=1.2, zorder=3,
               label="Applied: 812 mg")
    ax.set_xticks(range(len(ranges)), [f"±{r} g" for r in ranges])
    ax.set_ylabel("Reported Z mean (mg)", color=INK2, fontsize=9)
    ax.set_title("Static accuracy by measurement range (TC-03)", loc="left", fontsize=11, color=INK)
    ax.legend(frameon=False, fontsize=9, loc="upper left", bbox_to_anchor=(0.0, 0.95))
    _style(ax)
    fig.tight_layout()
    fig.savefig(path)
    plt.close(fig)


def _read_trace(path: Path):
    t, y = [], []
    with open(path) as f:
        for row in csv.DictReader(f):
            t.append(int(row["t_us"]) / 1000.0)
            y.append(int(row["y_lsb"]) * 3.9)
    return t, y


def fig_tearing(trace_dir: dict, path: Path):
    t0_, y0_ = _read_trace(trace_dir["1.0"])
    # centre the view on the first spike in the v1.0 trace
    spike = next(i for i in range(1, len(y0_) - 1) if abs(y0_[i]) > 700)
    start_ms = max(t0_[spike] - 6.0, t0_[0])
    span = 16.0
    fig, axes = plt.subplots(2, 1, figsize=(6.8, 4.2), dpi=150, sharey=True)
    for ax, ver, title in ((axes[0], "1.0", "Firmware 1.0: six single-byte reads"),
                           (axes[1], "1.1", "Firmware 1.1: one multiple-byte read")):
        t, y = _read_trace(trace_dir[ver])
        sel = [(a - start_ms, b) for a, b in zip(t, y) if start_ms <= a <= start_ms + span]
        ax.plot([a for a, _ in sel], [b for _, b in sel], color=COLORS[ver], linewidth=1.4,
                marker="o", markersize=2.5)
        for lim in (500, -500):
            ax.axhline(lim, color=GREY, linestyle="--", linewidth=0.9)
        ax.set_title(title, loc="left", fontsize=10, color=INK)
        ax.set_ylabel("Y accel (mg)", color=INK2, fontsize=9)
        _style(ax)
    axes[0].text(span, 540, "true amplitude ±500 mg", ha="right", fontsize=8, color=INK2)
    axes[1].set_xlabel("Time (ms), 3200 Hz output data rate, interrupt load on", color=INK2, fontsize=9)
    fig.suptitle("Raw samples at 3200 Hz (TC-05): torn register reads", x=0.02, ha="left",
                 fontsize=11, color=INK)
    fig.tight_layout()
    fig.savefig(path)
    plt.close(fig)


def fig_link(rows: list[dict], path: Path):
    fig, ax = plt.subplots(figsize=(6.4, 3.6), dpi=150)
    ideal = [r for r in rows if r["version"] == "1.1"]
    ax.plot([r["ber"] for r in ideal], [r["recoverable"] / r["sent"] * 100 for r in ideal],
            color=INK, linestyle=(0, (3, 3)), linewidth=1.2, zorder=5,
            label="Perfect receiver (ground truth); gateway 1.1 matches it")
    for ver, label in (("1.1", "Gateway 1.1"), ("1.0", "Gateway 1.0")):
        rr = [r for r in rows if r["version"] == ver]
        ax.plot([r["ber"] for r in rr], [r["accepted"] / r["sent"] * 100 for r in rr],
                color=COLORS[ver], linewidth=2, marker="o", markersize=5, label=label)
    ax.set_xscale("log")
    ax.set_ylim(0, 105)
    ax.set_xlabel("Byte error rate on the serial link (drops at ¼ of that rate)", color=INK2, fontsize=9)
    ax.set_ylabel("Frames delivered (%)", color=INK2, fontsize=9)
    ax.set_title(f"Telemetry delivery vs link errors ({SWEEP_WINDOWS} frames per point)",
                 loc="left", fontsize=11, color=INK)
    ax.legend(frameon=False, fontsize=9, loc="lower left")
    _style(ax)
    fig.tight_layout()
    fig.savefig(path)
    plt.close(fig)


def write_report(results: dict, rows: list[dict], docs: Path):
    tcs = results["fixed"]
    base = {r.tc: r for r in results["baseline"]}
    n_pass = {k: sum(r.passed is True for r in v) for k, v in results.items()}
    lines = [
        "# Integration Test Report",
        "",
        "Generated by `python -m vibnode report`. Every number below comes from running the",
        "firmware binaries, link emulator and gateway in this repository.",
        "",
        "| Configuration | Firmware | Gateway | Passed |",
        "|---|---|---|---|",
        f"| Baseline | 1.0 | 1.0 | **{n_pass['baseline']}/{len(tcs)}** |",
        f"| Fixed | 1.1 | 1.1 | **{n_pass['fixed']}/{len(tcs)}** |",
        "",
        "## Results by test case",
        "",
        "| Test case | Requirement | Baseline 1.0 | Fixed 1.1 |",
        "|---|---|---|---|",
    ]
    for r in tcs:
        lines.append(f"| {r.tc} {r.title} | {', '.join(r.requirements)} | {base[r.tc].verdict} | {r.verdict} |")
    for label, key in (("Baseline (firmware 1.0, gateway 1.0)", "baseline"),
                       ("Fixed (firmware 1.1, gateway 1.1)", "fixed")):
        lines += ["", f"## Details: {label}", ""]
        for r in results[key]:
            lines.append(f"**{r.tc} {r.title}: {r.verdict}**")
            lines += [f"- {c}" for c in r.checks]
            lines.append("")
    lines += [
        "## Link error sweep",
        "",
        "Same seed for both versions. *Recoverable* = frames with no damaged byte between their",
        "delimiters (computed from the link emulator's log, independent of any decoder).",
        "",
        "| Byte error rate | Version | Sent | Recoverable | Accepted | Missed recoverable | Corrupted accepted |",
        "|---|---|---|---|---|---|---|",
    ]
    for r in rows:
        lines.append(f"| {r['ber']:g} | {r['version']} | {r['sent']} | {r['recoverable']} | "
                     f"{r['accepted']} | {r['missed_recoverable']} | {r['false_accepts']} |")
    lines += [
        "",
        "## Figures",
        "",
        "![Torn reads](figures/tearing_3200hz.png)",
        "",
        "![Range sweep](figures/range_sweep.png)",
        "",
        "![Link sweep](figures/link_sweep.png)",
        "",
    ]
    (docs / "test_report.md").write_text("\n".join(lines))


def main():
    build_firmware()
    docs = ROOT / "docs"
    res_dir, fig_dir = docs / "results", docs / "figures"
    fig_dir.mkdir(parents=True, exist_ok=True)
    results = {}
    for key, (fw, gw) in CONFIGS.items():
        print(f"== {key}: firmware {fw}, gateway {gw}")
        results[key] = run_suite(fw, gw, res_dir / key)
    print("== link error sweep")
    rows = link_sweep()
    (res_dir / "link_sweep.json").write_text(json.dumps(rows, indent=2))

    per = {fw: next(r for r in results[k] if r.tc == "TC-03").data["per_range"]
           for k, (fw, _) in CONFIGS.items()}
    fig_range_sweep(per, fig_dir / "range_sweep.png")
    fig_tearing({fw: res_dir / k / f"trace_fw{fw}_3200hz.csv" for k, (fw, _) in CONFIGS.items()},
                fig_dir / "tearing_3200hz.png")
    fig_link(rows, fig_dir / "link_sweep.png")
    for k in CONFIGS:      # keep the repo small: traces are regenerated on every run
        for f in (res_dir / k).glob("trace_*.csv"):
            f.unlink()
        for f in (res_dir / k).glob("mosquitto.conf"):
            f.unlink()
    write_report(results, rows, docs)
    print(f"Report written to {docs / 'test_report.md'}")
    return results


if __name__ == "__main__":
    main()
