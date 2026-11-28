"""Milestone 4 data loading and calibration utilities (Python standard library)."""
import csv
from dataclasses import dataclass
import json
import math
from pathlib import Path
import subprocess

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


def predict(executable, manifest, motion, b1, b2):
    lo, hi = manifest["bounds"]["lower"], manifest["bounds"]["upper"]
    if not all(math.isfinite(x) and lo <= x <= hi for x in (b1, b2)):
        raise ValueError("damping outside fitted bounds")
    duration = manifest["duration_s"]
    dt = manifest["prediction_dt_s"]
    count = round(duration / dt)
    stride = round(manifest["observation_dt_s"] / dt)
    if abs(count*dt-duration) > 1e-12 or abs(stride*dt-manifest["observation_dt_s"]) > 1e-12:
        raise ValueError("prediction grid does not align with observations")
    params = [manifest["physical"][key] for key in PHYSICAL]
    args = [str(executable), "rk4", *(str(x) for x in (*params, b1, b2,
            *motion.initial, dt, count))]
    result = subprocess.run(args, capture_output=True, text=True, check=True)
    reader = csv.DictReader(result.stdout.splitlines())
    if reader.fieldnames != HEADER:
        raise ValueError("unexpected C++ CSV header")
    rows = []
    for record in reader:
        if None in record or any(v is None for v in record.values()):
            raise ValueError("malformed C++ CSV row")
        rows.append(tuple(finite_number(record[key], key) for key in HEADER))
    if len(rows) != count+1:
        raise ValueError("wrong C++ trajectory length")
    selected = tuple(rows[::stride])
    if len(selected) != len(motion.rows):
        raise ValueError("prediction/observation length mismatch")
    for prediction, observation in zip(selected, motion.rows):
        if abs(prediction[0]-observation[0]) > 1e-12:
            raise ValueError("prediction/observation time mismatch")
    return selected


def residuals(predicted, observed):
    if len(predicted) != len(observed):
        raise ValueError("residual length mismatch")
    return tuple(tuple(a-b for a,b in zip(p[1:],o[1:]))
                 for p,o in zip(predicted[1:],observed[1:]))


def metrics(executable, manifest, motions, b1, b2):
    values = [row for motion in motions
              for row in residuals(predict(executable,manifest,motion,b1,b2),motion.rows)]
    if not values:
        raise ValueError("no residuals")
    angle = [x for row in values for x in row[:2]]
    speed = [x for row in values for x in row[2:]]
    return (math.sqrt(sum(x*x for x in angle)/len(angle)),
            math.sqrt(sum(x*x for x in speed)/len(speed)))
