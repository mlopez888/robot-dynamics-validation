#!/usr/bin/env python3
"""Independent trajectory, refinement, and energy checks for the two-link CLI."""
import argparse
import csv
import io
import math
import subprocess

from two_link_reference import Params, energy, trajectory


CASES = (
    ("coupled", Params(), (0.3, -0.7, 0.4, -0.2)),
    ("gravity", Params(m1=1.4, m2=0.7, l1=0.8, l2=0.6, r1=0.35,
                       r2=0.25, i1=0.09, i2=0.03), (0.8, 0.4, 0.0, 0.0)),
    ("damped", Params(m1=0.9, m2=1.3, l1=1.1, l2=0.9, r1=0.45,
                      r2=0.4, i1=0.08, i2=0.11, b1=0.18, b2=0.09),
     (-0.5, 0.9, 0.7, -0.4)),
)


def cpp(exe, p, initial, method, duration, steps):
    fields = (p.m1, p.m2, p.l1, p.l2, p.r1, p.r2, p.i1, p.i2,
              p.g, p.b1, p.b2, *initial, duration / steps, steps)
    args = [exe, method, *(str(x) for x in fields)]
    result = subprocess.run(args, text=True, capture_output=True, check=True)
    reader = csv.DictReader(io.StringIO(result.stdout))
    assert reader.fieldnames == ["time_s", "q1_rad", "q2_rad", "w1_rad_s", "w2_rad_s"]
    rows = [(float(r["time_s"]), *(float(r[k]) for k in reader.fieldnames[1:]))
            for r in reader]
    assert len(rows) == steps + 1 and abs(rows[-1][0] - duration) < 1e-12
    return rows


def errors(a, b):
    return max(abs(a[i] - b[i]) for i in (0, 1)), max(abs(a[i] - b[i]) for i in (2, 3))


def comparison(exe):
    print("comparison: case,method,max_angle_error_rad,max_speed_error_rad_s")
    for name, p, initial in CASES:
        reference = list(trajectory(p, initial, 1.0, 2000))
        finer_final = list(trajectory(p, initial, 1.0, 4000))[-1]
        ref_angle, ref_speed = errors(reference[-1], finer_final)
        print(f"reference_refinement,{name},{ref_angle:.9e},{ref_speed:.9e}")
        assert ref_angle < 1e-8 and ref_speed < 1e-8
        for method in ("euler", "rk4"):
            rows = cpp(exe, p, initial, method, 1.0, 200)
            pairs = [errors(row[1:], reference[i*10]) for i, row in enumerate(rows)]
            ea, ew = (max(x[j] for x in pairs) for j in range(2))
            print(f"{name},{method},{ea:.9e},{ew:.9e}")
            assert ea < (0.06 if method == "euler" else 2e-6)
            assert ew < (0.2 if method == "euler" else 2e-5)


def convergence(exe):
    p = CASES[0][1]
    initial = CASES[0][2]
    reference = list(trajectory(p, initial, 1.0, 4000))[-1]
    print("convergence: method,dt_s,final_angle_error_rad,final_speed_error_rad_s")
    for method in ("euler", "rk4"):
        values = []
        for steps in (25, 50, 100, 200):
            ea, ew = errors(cpp(exe, p, initial, method, 1.0, steps)[-1][1:], reference)
            values.append((ea, ew))
            print(f"{method},{1/steps:.5f},{ea:.9e},{ew:.9e}")
        # End-state component maxima need not be strictly monotone, but the
        # finest step must improve substantially over the coarsest.
        assert values[-1][0] < values[0][0] / (4 if method == "euler" else 100)
        assert values[-1][1] < values[0][1] / (4 if method == "euler" else 100)


def energy_study(exe):
    initial = (0.5, -0.7, 0.6, -0.3)
    base = Params()
    print("energy: method,damping,dt_s,energy_change_J,max_abs_drift_J,work_residual_J")
    for method in ("euler", "rk4"):
        for p, label in ((base, "zero"), (Params(b1=0.2, b2=0.1), "positive")):
            rows = cpp(exe, p, initial, method, 2.0, 400)
            energies = [energy(p, row[1:]) for row in rows]
            powers = [p.b1*row[3]**2+p.b2*row[4]**2 for row in rows]
            work = sum(0.5*(powers[i]+powers[i+1])*(rows[i+1][0]-rows[i][0])
                       for i in range(len(rows)-1))
            change = energies[-1]-energies[0]
            drift = max(abs(e-energies[0]) for e in energies)
            residual = change+work
            print(f"{method},{label},0.005,{change:.9e},{drift:.9e},{residual:.9e}")
            if label == "zero":
                assert drift < (0.2 if method == "euler" else 1e-5)
            else:
                assert change < -0.01
                assert abs(residual) < (0.2 if method == "euler" else 1e-4)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("executable", help="path to the built two_link CLI")
    parser.add_argument("--study", choices=("all", "comparison", "convergence", "energy"), default="all")
    args = parser.parse_args()
    if args.study in ("all", "comparison"):
        comparison(args.executable)
    if args.study in ("all", "convergence"):
        convergence(args.executable)
    if args.study in ("all", "energy"):
        energy_study(args.executable)


if __name__ == "__main__":
    main()
