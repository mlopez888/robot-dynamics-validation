#!/usr/bin/env python3
"""Recreate the frozen synthetic observations from the Python reference."""
import argparse
import csv
import io
import json
from pathlib import Path

from two_link_reference import Params, trajectory

ROOT = Path(__file__).resolve().parents[1]
DATA = ROOT / "data" / "calibration"
HEADER = ("time_s", "q1_rad", "q2_rad", "w1_rad_s", "w2_rad_s")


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
    for path, content in expected_files():
        if args.check:
            if not path.exists() or path.read_text() != content:
                raise SystemExit(f"data mismatch: {path}")
        else:
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text(content)
        count += 1
    print(f"{'verified' if args.check else 'generated'} {count} synthetic motions")


if __name__ == "__main__":
    main()
