#!/usr/bin/env python3
"""Recreate the frozen synthetic observations from the Python reference."""
import argparse
import csv
import io
import json
import math
from pathlib import Path

from two_link_reference import Params, trajectory

ROOT = Path(__file__).resolve().parents[1]
DATA = ROOT / "data" / "calibration"
HEADER = ("time_s", "q1_rad", "q2_rad", "w1_rad_s", "w2_rad_s")
STATE_TOLERANCE = 1e-10  # Absolute: radians for q, radians/second for w.


def mismatch_details(committed, regenerated):
    """Return structural and numeric failures; state tolerance has no relative part."""
    old = list(csv.reader(io.StringIO(committed)))
    new = list(csv.reader(io.StringIO(regenerated)))
    details = []
    first = None
    maxima = [0.0] * len(HEADER)

    def fail(row, column, reason, old_value, new_value):
        nonlocal first
        if first is None:
            first = (row, column, reason, old_value, new_value)

    old_header = old[0] if old else []
    new_header = new[0] if new else []
    if old_header != list(HEADER) or new_header != list(HEADER):
        details.append(f"header mismatch: committed={old_header!r}; regenerated={new_header!r}")
        fail(1, "header", "header mismatch", old_header, new_header)
    old_data, new_data = old[1:], new[1:]
    if len(old_data) != len(new_data):
        details.append(f"row-count mismatch: committed={len(old_data)}; regenerated={len(new_data)}")
        fail(min(len(old_data), len(new_data)) + 2, "row", "row-count mismatch",
             old_data[-1] if old_data else "<missing>",
             new_data[-1] if new_data else "<missing>")

    for row_number, (old_row, new_row) in enumerate(zip(old_data, new_data), start=2):
        if len(old_row) != len(HEADER) or len(new_row) != len(HEADER):
            details.append(f"CSV row {row_number} column-count mismatch: committed={len(old_row)}; regenerated={len(new_row)}")
            fail(row_number, "column count", "malformed row", len(old_row), len(new_row))
        for column, name in enumerate(HEADER):
            old_value = old_row[column] if column < len(old_row) else "<missing>"
            new_value = new_row[column] if column < len(new_row) else "<missing>"
            try:
                old_number, new_number = float(old_value), float(new_value)
            except ValueError:
                fail(row_number, name, "non-numeric value", old_value, new_value)
                continue
            if not math.isfinite(old_number) or not math.isfinite(new_number):
                fail(row_number, name, "non-finite value", old_value, new_value)
                continue
            difference = abs(old_number - new_number)
            maxima[column] = max(maxima[column], difference)
            if column == 0 and difference != 0:
                details.append(f"time-grid mismatch at CSV row {row_number}")
                fail(row_number, name, "time-grid mismatch", old_value, new_value)
            elif row_number == 2 and difference != 0:
                details.append(f"initial-state mismatch at CSV row {row_number}, column {name}")
                fail(row_number, name, "initial-state mismatch", old_value, new_value)
            elif column != 0 and difference > STATE_TOLERANCE:
                fail(row_number, name, f"difference exceeds {STATE_TOLERANCE:g} absolute tolerance",
                     old_value, new_value)

    if first:
        row, name, reason, old_value, new_value = first
        details.insert(0, f"first failure: CSV row {row}, column {name}: {reason}; committed={old_value!r}; regenerated={new_value!r}")
        details.append("max absolute numeric difference per column: " + ", ".join(
            f"{name}={value:.17g}" for name, value in zip(HEADER, maxima)))
    return details


def check_file(path, regenerated):
    if not path.exists():
        return ["committed file missing"]
    return mismatch_details(path.read_text(), regenerated)


def expected_files():
    manifest = json.loads((DATA / "manifest.json").read_text())
    p = Params(**manifest["physical"], **manifest["truth"])
    duration = manifest["duration_s"]
    ref_steps = round(duration / manifest["reference_dt_s"])
    stride = round(manifest["observation_dt_s"] / manifest["reference_dt_s"])
    assert ref_steps * manifest["reference_dt_s"] == duration
    assert stride * manifest["reference_dt_s"] == manifest["observation_dt_s"]
    for split in ("training", "held_out"):
        for name, initial in manifest[split].items():
            stream = io.StringIO(newline="")
            writer = csv.writer(stream, lineterminator="\n")
            writer.writerow(HEADER)
            for index, state in enumerate(trajectory(p, initial, duration, ref_steps)):
                if index % stride == 0:
                    writer.writerow([format(index * manifest["reference_dt_s"], ".17g"),
                                     *(format(v, ".17g") for v in state)])
            yield DATA / split / (name + ".csv"), stream.getvalue()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--check", action="store_true", help="check CSV structure and state values within 1e-10 absolute tolerance")
    args = parser.parse_args()
    count = 0
    mismatches = 0
    expected_paths = set()
    for path, content in expected_files():
        expected_paths.add(path)
        if args.check:
            details = check_file(path, content)
            if details:
                print(f"data mismatch: {path.relative_to(ROOT)}")
                for detail in details:
                    print(f"  {detail}")
                mismatches += 1
        else:
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text(content)
        count += 1
    if args.check:
        actual_paths = set((DATA / "training").glob("*.csv")) | set((DATA / "held_out").glob("*.csv"))
        for path in sorted(actual_paths - expected_paths):
            print(f"data mismatch: unexpected file {path.relative_to(ROOT)}")
            mismatches += 1
    if mismatches:
        raise SystemExit(f"found {mismatches} calibration data mismatches")
    print(f"{'verified' if args.check else 'generated'} {count} synthetic motions")


if __name__ == "__main__":
    main()
