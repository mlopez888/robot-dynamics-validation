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


def mismatch_details(committed, regenerated):
    """Describe a text mismatch without changing the byte-for-byte check."""
    old = list(csv.reader(io.StringIO(committed)))
    new = list(csv.reader(io.StringIO(regenerated)))
    details = []
    old_header = old[0] if old else []
    new_header = new[0] if new else []
    if old_header != new_header:
        details.append(f"header mismatch: committed={old_header!r}; regenerated={new_header!r}")
    old_data, new_data = old[1:], new[1:]
    if len(old_data) != len(new_data):
        details.append(f"row-count mismatch: committed={len(old_data)}; regenerated={len(new_data)}")

    first = None
    maxima = [0.0] * len(HEADER)
    for row_number in range(max(len(old), len(new))):
        old_row = old[row_number] if row_number < len(old) else []
        new_row = new[row_number] if row_number < len(new) else []
        for column in range(max(len(old_row), len(new_row))):
            old_value = old_row[column] if column < len(old_row) else "<missing>"
            new_value = new_row[column] if column < len(new_row) else "<missing>"
            if first is None and old_value != new_value:
                name = HEADER[column] if column < len(HEADER) else str(column + 1)
                first = (row_number + 1, name, old_value, new_value)
            if row_number and column < len(HEADER) and old_value != "<missing>" and new_value != "<missing>":
                try:
                    difference = abs(float(old_value) - float(new_value))
                except ValueError:
                    maxima[column] = math.nan
                else:
                    if not math.isfinite(difference):
                        maxima[column] = math.nan
                    elif not math.isnan(maxima[column]):
                        maxima[column] = max(maxima[column], difference)

    if first:
        row, name, old_value, new_value = first
        details.append(f"first difference: CSV row {row}, column {name}: committed={old_value!r}; regenerated={new_value!r}")
    else:
        details.append("CSV cells match; only text formatting or line endings differ")

    if old_data and new_data:
        if [row[0] if row else "<missing>" for row in old_data] != [row[0] if row else "<missing>" for row in new_data]:
            details.append("time-grid mismatch")
        if old_data[0][1:] != new_data[0][1:]:
            details.append(f"initial-state mismatch: committed={old_data[0][1:]!r}; regenerated={new_data[0][1:]!r}")
    details.append("max absolute numeric difference per column: " + ", ".join(
        f"{name}={value:.17g}" for name, value in zip(HEADER, maxima)))
    return details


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
    parser.add_argument("--check", action="store_true", help="compare committed data byte for byte")
    args = parser.parse_args()
    count = 0
    mismatches = 0
    for path, content in expected_files():
        if args.check:
            if not path.exists():
                print(f"data mismatch: {path.relative_to(ROOT)}: committed file missing")
                mismatches += 1
            else:
                committed = path.read_text()
                if committed != content:
                    print(f"data mismatch: {path.relative_to(ROOT)}")
                    for detail in mismatch_details(committed, content):
                        print(f"  {detail}")
                    mismatches += 1
        else:
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text(content)
        count += 1
    if mismatches:
        raise SystemExit(f"{mismatches} of {count} synthetic motions differ")
    print(f"{'verified' if args.check else 'generated'} {count} synthetic motions")


if __name__ == "__main__":
    main()
