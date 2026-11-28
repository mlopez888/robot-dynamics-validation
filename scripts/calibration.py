"""Milestone 4 data loading and calibration utilities (Python standard library)."""
import csv
from dataclasses import dataclass
import json
import math
from pathlib import Path

HEADER = ["time_s", "q1_rad", "q2_rad", "w1_rad_s", "w2_rad_s"]
PHYSICAL = ("m1", "m2", "l1", "l2", "r1", "r2", "i1", "i2", "g")
ROOT = Path(__file__).resolve().parents[1] / "data" / "calibration"


@dataclass(frozen=True)
class Motion:
    name: str
    split: str
    initial: tuple
    rows: tuple


def finite_number(value, label):
    try:
        result = float(value)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"invalid {label}") from exc
    if not math.isfinite(result):
        raise ValueError(f"nonfinite {label}")
    return result


def load_manifest(path=ROOT / "manifest.json"):
    data = json.loads(Path(path).read_text())
    if data.get("format_version") != 1 or set(data["physical"]) != set(PHYSICAL):
        raise ValueError("invalid manifest format or physical parameters")
    if set(data["truth"]) != {"b1", "b2"} or set(data["bounds"]) != {"lower", "upper"}:
        raise ValueError("invalid damping or bounds fields")
    for field in PHYSICAL:
        data["physical"][field] = finite_number(data["physical"][field], field)
    for field in ("b1", "b2"):
        data["truth"][field] = finite_number(data["truth"][field], field)
    lo, hi = (finite_number(data["bounds"][x], x) for x in ("lower", "upper"))
    if lo != 0 or hi != 0.5 or not all(lo <= v <= hi for v in data["truth"].values()):
        raise ValueError("invalid damping bounds or truth")
    for field in ("duration_s", "observation_dt_s", "reference_dt_s", "prediction_dt_s"):
        data[field] = finite_number(data[field], field)
        if data[field] <= 0:
            raise ValueError(f"nonpositive {field}")
    if not data["training"] or not data["held_out"] or set(data["training"]) & set(data["held_out"]):
        raise ValueError("invalid motion split")
    for split in ("training", "held_out"):
        for name, initial in data[split].items():
            if not name.isidentifier() or len(initial) != 4:
                raise ValueError("invalid motion name or initial state")
            data[split][name] = tuple(finite_number(x, name) for x in initial)
    count = round(data["duration_s"] / data["observation_dt_s"])
    if abs(count * data["observation_dt_s"] - data["duration_s"]) > 1e-12:
        raise ValueError("observation times do not divide duration")
    return data


def load_motion(path, name, split, initial, manifest):
    with Path(path).open(newline="") as stream:
        reader = csv.DictReader(stream, strict=True)
        if reader.fieldnames != HEADER:
            raise ValueError(f"invalid CSV header: {path}")
        rows = []
        for record in reader:
            if None in record or any(value is None for value in record.values()):
                raise ValueError(f"malformed CSV row: {path}")
            rows.append(tuple(finite_number(record[field], field) for field in HEADER))
    expected = round(manifest["duration_s"] / manifest["observation_dt_s"]) + 1
    if len(rows) != expected:
        raise ValueError(f"wrong number of samples: {path}")
    for index, row in enumerate(rows):
        if abs(row[0] - index * manifest["observation_dt_s"]) > 1e-12:
            raise ValueError(f"invalid time grid: {path}")
    if any(abs(rows[0][i+1] - initial[i]) > 1e-12 for i in range(4)):
        raise ValueError(f"initial state mismatch: {path}")
    return Motion(name, split, tuple(initial), tuple(rows))


def load_split(manifest, split, root=ROOT):
    if split not in ("training", "held_out"):
        raise ValueError("unknown split")
    return tuple(load_motion(Path(root) / split / (name + ".csv"), name, split,
                             initial, manifest)
                 for name, initial in manifest[split].items())
