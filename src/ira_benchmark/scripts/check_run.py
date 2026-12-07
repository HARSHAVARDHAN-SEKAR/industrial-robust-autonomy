#!/usr/bin/env python3
"""Assert that a recorded run actually did something.

CI used to check only that a metrics JSON had been written. That passes for a
robot which never moves, and it did: three separate stalls shipped green --
a safety/planner threshold gap, a path-index stall that made the robot orbit
its start corner, and coverage lanes planned tighter than the local planner
would drive. Every one of them produced a perfectly well-formed metrics file.

A smoke test that cannot fail is not a test. These checks are deliberately
loose; they are here to catch "the robot did not move", not to police
performance.

Usage:
    check_run.py results/                 # newest JSON in the directory
    check_run.py results/run.json
    check_run.py results/ --min-distance 5.0
"""

from __future__ import annotations

import argparse
import glob
import json
import os
import sys


def newest_json(path: str) -> str:
    """Resolve a directory to the most recently modified JSON inside it."""
    if os.path.isfile(path):
        return path
    candidates = glob.glob(os.path.join(path, "*.json"))
    if not candidates:
        sys.exit(f"check_run: no metrics JSON found in {path}")
    return max(candidates, key=os.path.getmtime)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("path", help="metrics JSON, or a directory holding them")
    ap.add_argument(
        "--min-distance", type=float, default=5.0,
        help="metres the robot must have travelled (default: 5.0)")
    ap.add_argument(
        "--min-coverage", type=float, default=1.0,
        help="percent of the floor that must be covered (default: 1.0)")
    args = ap.parse_args()

    src = newest_json(args.path)
    with open(src, "r", encoding="utf-8") as fh:
        m = json.load(fh)

    print(f"check_run: {src}")
    for key in ("distance_travelled_m", "mission_seconds", "final_coverage_percent",
                "overlap_percent", "collisions", "ate_rmse_m"):
        if key in m:
            print(f"  {key:<28} {m[key]}")

    failures: list[str] = []

    distance = float(m.get("distance_travelled_m", 0.0))
    seconds = float(m.get("mission_seconds", 0.0)) or 1.0
    if distance < args.min_distance:
        failures.append(
            f"robot travelled {distance:.2f} m in {seconds:.0f} s "
            f"({distance / seconds:.3f} m/s) -- under the {args.min_distance:.1f} m "
            f"floor. It is stalled, however healthy the other numbers look.")

    coverage = float(m.get("final_coverage_percent", 0.0))
    if coverage < args.min_coverage:
        failures.append(
            f"covered {coverage:.2f}% of the floor, under the "
            f"{args.min_coverage:.1f}% floor.")

    # Bounded by construction: each cell contributes at most one overlap event.
    # A value above 100 means the accounting regressed to counting re-marks.
    overlap = float(m.get("overlap_percent", 0.0))
    if overlap > 100.0:
        failures.append(
            f"overlap_percent is {overlap:.1f}, which is impossible: it is the "
            f"share of covered cells visited more than once and cannot exceed "
            f"100. The overlap accounting has regressed to counting re-marks.")

    collisions = float(m.get("collisions", 0))
    if collisions > 0:
        failures.append(f"{collisions:.0f} collisions occurred.")

    if failures:
        print("\ncheck_run: FAILED")
        for f in failures:
            print(f"  - {f}")
        return 1

    print(f"\ncheck_run: OK  ({distance:.1f} m, {coverage:.1f}% covered)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
