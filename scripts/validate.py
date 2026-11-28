#!/usr/bin/env python3
"""Independent linear-pendulum reference and end-time refinement sweep."""
import csv
import io
import math
import subprocess
import sys


def run(executable, method, dt):
    steps = round(2.0 / dt)
    proc = subprocess.run(
        [executable, method, "1", "1", "9.81", "0", "0.0001", "0", str(dt), str(steps)],
        check=True, text=True, capture_output=True,
    )
    rows = list(csv.DictReader(io.StringIO(proc.stdout)))
    assert len(rows) == steps + 1
    assert abs(float(rows[-1]["time_s"]) - 2.0) < 1e-12
    return float(rows[-1]["theta_rad"]), float(rows[-1]["omega_rad_s"])


def main(executable):
    # Linearized solution: theta=A cos(sqrt(g/L)t), omega=-A sqrt(g/L) sin(...).
    # A=1e-4 rad bounds nonlinear angular deviation by O(A^3).
    freq = math.sqrt(9.81)
    reference = (1e-4 * math.cos(2 * freq), -1e-4 * freq * math.sin(2 * freq))
    print("method,dt_s,abs_theta_error_rad,abs_omega_error_rad_s")
    errors = {}
    for method in ("euler", "rk4"):
        errors[method] = []
        for dt in (0.2, 0.1, 0.05, 0.025):
            theta, omega = run(executable, method, dt)
            et, ew = abs(theta-reference[0]), abs(omega-reference[1])
            errors[method].append(ew)
            print(f"{method},{dt},{et:.12e},{ew:.12e}")
        assert errors[method][-1] < errors[method][0], method
    assert all(a > b for a, b in zip(errors["euler"], errors["euler"][1:]))
    assert all(a > b for a, b in zip(errors["rk4"], errors["rk4"][1:]))
    assert errors["rk4"][-1] < 1e-9
    assert errors["euler"][-1] < 1e-5


if __name__ == "__main__":
    main(sys.argv[1])
