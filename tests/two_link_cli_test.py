"""Check the two-link CLI contract, without using a physics reference."""
import csv
import io
import subprocess
import sys

exe = sys.argv[1]
base = [exe, "rk4", "1", "1", "1", "1", "0.5", "0.5", "0.08333333333333333",
        "0.08333333333333333", "9.81", "0.02", "0.02", "0.3", "-0.2", "0", "0", "0.01"]
first = subprocess.run(base + ["3"], capture_output=True, text=True, check=True)
second = subprocess.run(base + ["3"], capture_output=True, text=True, check=True)
assert first.stdout == second.stdout
rows = list(csv.DictReader(io.StringIO(first.stdout)))
assert len(rows) == 4
assert list(rows[0]) == ["time_s", "q1_rad", "q2_rad", "w1_rad_s", "w2_rad_s"]
assert float(rows[0]["time_s"]) == 0
assert float(rows[0]["q1_rad"]) == 0.3
assert float(rows[0]["q2_rad"]) == -0.2
assert abs(float(rows[-1]["time_s"]) - 0.03) < 1e-15
assert len(list(csv.DictReader(io.StringIO(subprocess.run(base + ["0"],
    capture_output=True, text=True, check=True).stdout)))) == 1
for args in (base + ["-1"], base + ["1.5"], base[:2] + ["0"] + base[3:] + ["1"],
             base[:1] + ["bogus"] + base[2:] + ["1"]):
    p = subprocess.run(args, capture_output=True, text=True)
    assert p.returncode == 2 and not p.stdout and p.stderr.startswith("error:"), args
print("two_link_cli_test passed")
