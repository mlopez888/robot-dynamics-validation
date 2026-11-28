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
    p = data["physical"]
    if (min(p["m1"],p["m2"],p["l1"],p["l2"]) <= 0 or
        min(p["r1"],p["r2"],p["i1"],p["i2"],p["g"]) < 0 or
        p["r1"] > p["l1"] or p["r2"] > p["l2"] or
        p["i1"]+p["m1"]*p["r1"]**2 <= 0 or
        p["i2"]+p["m2"]*p["r2"]**2 <= 0):
        raise ValueError("invalid fixed physical parameters")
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
    for finer in ("reference_dt_s","prediction_dt_s"):
        steps = round(data["duration_s"] / data[finer])
        stride = round(data["observation_dt_s"] / data[finer])
        if (abs(steps*data[finer]-data["duration_s"]) > 1e-12 or
            abs(stride*data[finer]-data["observation_dt_s"]) > 1e-12):
            raise ValueError(f"{finer} does not align with observations")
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


def training_objective(executable, manifest, motions, b1, b2):
    if not motions or any(motion.split != "training" for motion in motions):
        raise ValueError("objective accepts training motions only")
    squares = []
    for motion in motions:
        predicted = predict(executable, manifest, motion, b1, b2)
        for row in residuals(predicted, motion.rows):
            squares.extend((row[0]**2, row[1]**2,
                            (0.1*row[2])**2, (0.1*row[3])**2))
    return sum(squares) / len(squares)


def golden_minimum(function, lower, upper, iterations=32):
    if not math.isfinite(lower) or not math.isfinite(upper) or lower >= upper:
        raise ValueError("invalid optimization interval")
    ratio = (math.sqrt(5)-1)/2
    left, right = lower, upper
    x = right-ratio*(right-left)
    y = left+ratio*(right-left)
    fx, fy = function(x), function(y)
    for _ in range(iterations):
        if fx <= fy:
            right, y, fy = y, x, fx
            x = right-ratio*(right-left)
            fx = function(x)
        else:
            left, x, fx = x, y, fy
            y = left+ratio*(right-left)
            fy = function(y)
    candidates = ((lower,function(lower)), (upper,function(upper)),
                  (x,fx), (y,fy))
    return min(candidates, key=lambda pair: (pair[1],pair[0]))[0]


def fit(executable, manifest, training):
    if not training or any(m.split != "training" for m in training):
        raise ValueError("fit accepts training motions only")
    lower, upper = manifest["bounds"]["lower"], manifest["bounds"]["upper"]
    b1, b2 = 0.25, 0.25
    for _ in range(6):
        b1 = golden_minimum(lambda v: training_objective(executable,manifest,training,v,b2),lower,upper)
        b2 = golden_minimum(lambda v: training_objective(executable,manifest,training,b1,v),lower,upper)
    # Refine the correlated two-parameter valley using a bounded, deterministic
    # finite-difference Newton step. Every candidate is scored on training only.
    h = 0.0001
    objective = lambda x,y: training_objective(executable,manifest,training,x,y)
    for _ in range(12):
        if not (lower+h <= b1 <= upper-h and lower+h <= b2 <= upper-h):
            break
        f = objective(b1,b2)
        xp,xm = objective(b1+h,b2),objective(b1-h,b2)
        yp,ym = objective(b1,b2+h),objective(b1,b2-h)
        xypp, xypm = objective(b1+h,b2+h),objective(b1+h,b2-h)
        xymp, xymm = objective(b1-h,b2+h),objective(b1-h,b2-h)
        gx,gy = (xp-xm)/(2*h),(yp-ym)/(2*h)
        hxx,hyy = (xp-2*f+xm)/(h*h),(yp-2*f+ym)/(h*h)
        hxy = (xypp-xypm-xymp+xymm)/(4*h*h)
        determinant = hxx*hyy-hxy*hxy
        if determinant <= 0 or not math.isfinite(determinant):
            break
        dx = -(hyy*gx-hxy*gy)/determinant
        dy = -(-hxy*gx+hxx*gy)/determinant
        improved = False
        for scale in (1,0.5,0.25,0.125,0.0625):
            x = min(upper,max(lower,b1+scale*dx))
            y = min(upper,max(lower,b2+scale*dy))
            if objective(x,y) < f:
                b1,b2 = x,y
                improved = True
                break
        if not improved:
            break
    return b1, b2, training_objective(executable,manifest,training,b1,b2)
