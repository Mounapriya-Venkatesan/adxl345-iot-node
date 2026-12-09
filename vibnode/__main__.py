"""Command line:
    python -m vibnode suite  --fw 1.1 --gw 1.1 [--only TC-05 TC-07] [--out results/]
    python -m vibnode report      # baseline + fixed + link sweep -> docs/
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

from .session import build_firmware
from .testcases import run_suite


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(prog="vibnode")
    sub = ap.add_subparsers(dest="cmd", required=True)
    s = sub.add_parser("suite", help="run the integration test suite")
    s.add_argument("--fw", default="1.1", choices=["1.0", "1.1"])
    s.add_argument("--gw", default="1.1", choices=["1.0", "1.1"])
    s.add_argument("--only", nargs="*")
    s.add_argument("--out", default="results")
    sub.add_parser("report", help="run all configurations and regenerate docs/")
    args = ap.parse_args(argv)

    if args.cmd == "suite":
        build_firmware()
        res = run_suite(args.fw, args.gw, Path(args.out), args.only)
        failed = [r for r in res if r.passed is False]
        print(f"{sum(r.passed is True for r in res)}/{len(res)} passed")
        return 1 if failed else 0
    from .report import main as report_main
    report_main()
    return 0


if __name__ == "__main__":
    sys.exit(main())
