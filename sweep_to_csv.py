#!/usr/bin/env python3
"""
sweep_to_csv.py: convert the harness's text output into the CSV that
sweep_heatmap.py reads (columns: trial,kp,ki,rmse).

Understands two line formats (anything else is skipped and counted):

  1) averaged (what the harness prints now):
     12) Kp: 0.100000, Ki: 0.010000, average rmse: 4.896108 deg over 39 trials
     -> trial column = "avg_over_39"

  2) per-trial (needed for the oracle + worst-case numbers):
     trial: broad_07, Kp: 0.100000, Ki: 0.010000, rmse: 4.120331 deg
     -> trial column = "broad_07"

  C printf for format 2, one line per (trial, Kp, Ki) run:
     printf("trial: %s, Kp: %f, Ki: %f, rmse: %f deg\\n", name, kp, ki, rmse);
  A diverged run can just print nan/inf: it's kept and counted as failed.

Usage:
    python3 tools/sweep_to_csv.py results.txt                 # writes results.csv
    python3 tools/sweep_to_csv.py results.txt -o sweep.csv
    ./harness | python3 tools/sweep_to_csv.py - -o sweep.csv  # read stdin
"""

import argparse
import csv
import math
import re
import sys
from pathlib import Path

NUM = r"([-+]?(?:nan|inf|infinity|\d+(?:\.\d*)?(?:[eE][-+]?\d+)?|\.\d+(?:[eE][-+]?\d+)?))"

AVG_RE = re.compile(
    rf"Kp:\s*{NUM}\s*,\s*Ki:\s*{NUM}\s*,\s*average\s+rmse:\s*{NUM}.*?over\s+(\d+)\s+trials",
    re.IGNORECASE)
TRIAL_RE = re.compile(
    rf"trial:\s*([^,\s]+)\s*,\s*Kp:\s*{NUM}\s*,\s*Ki:\s*{NUM}\s*,\s*rmse:\s*{NUM}",
    re.IGNORECASE)


def to_float(s):
    s = s.lower().lstrip("+")
    if "nan" in s:          # C can print "-nan"
        return math.nan
    return float(s)          # float() handles "inf", "-inf", "infinity"


def parse(lines):
    rows, skipped = [], []
    for n, line in enumerate(lines, 1):
        line = line.strip()
        if not line:
            continue
        m = TRIAL_RE.search(line)
        if m:
            rows.append((m.group(1), to_float(m.group(2)), to_float(m.group(3)), to_float(m.group(4))))
            continue
        m = AVG_RE.search(line)
        if m:
            rows.append((f"avg_over_{m.group(4)}", to_float(m.group(1)), to_float(m.group(2)), to_float(m.group(3))))
            continue
        skipped.append((n, line))
    return rows, skipped


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("input", help="harness output text file, or - for stdin")
    p.add_argument("-o", "--output", help="output CSV (default: input name with .csv)")
    args = p.parse_args()

    if args.input == "-":
        lines = sys.stdin.read().splitlines()
        out = Path(args.output or "sweep.csv")
    else:
        src = Path(args.input)
        lines = src.read_text().splitlines()
        out = Path(args.output) if args.output else src.with_suffix(".csv")

    rows, skipped = parse(lines)
    if not rows:
        sys.exit("error: no result lines recognised. Expected lines like\n"
                 "  1) Kp: 0.05, Ki: 0.001, average rmse: 3.1 deg over 39 trials\n"
                 "  trial: broad_01, Kp: 0.05, Ki: 0.001, rmse: 3.1 deg")

    # duplicate (trial, kp, ki) means the harness printed a run twice; keep the last, but say so
    seen = {}
    for r in rows:
        key = r[:3]
        if key in seen:
            print(f"warning: duplicate row for trial={r[0]} kp={r[1]:g} ki={r[2]:g}; keeping the last one",
                  file=sys.stderr)
        seen[key] = r
    rows = list(seen.values())

    with out.open("w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["trial", "kp", "ki", "rmse"])
        for t, kp, ki, rmse in rows:
            w.writerow([t, repr(kp), repr(ki), "nan" if math.isnan(rmse) else repr(rmse)])

    trials = sorted({r[0] for r in rows})
    kps = sorted({r[1] for r in rows})
    kis = sorted({r[2] for r in rows})
    failed = sum(1 for r in rows if not math.isfinite(r[3]))
    print(f"wrote {out}: {len(rows)} rows | {len(trials)} trial(s) | "
          f"{len(kps)} Kp x {len(kis)} Ki values | {failed} failed")

    expected = len(trials) * len(kps) * len(kis)
    if len(rows) != expected:
        print(f"warning: {expected - len(rows)} (trial, Kp, Ki) combinations are missing; "
              f"the grid isn't complete", file=sys.stderr)
    if skipped:
        print(f"note: skipped {len(skipped)} unrecognised line(s), first: line {skipped[0][0]}: "
              f"{skipped[0][1][:70]!r}", file=sys.stderr)
    if all(t.startswith("avg_over_") for t in trials):
        print("note: these are already-averaged results (one row per Kp/Ki pair). The mean heat map and\n"
              "      best fixed tuning are correct, but the oracle and worst case need per-trial lines\n"
              "      (see format 2 in this script's header).", file=sys.stderr)


if __name__ == "__main__":
    main()
