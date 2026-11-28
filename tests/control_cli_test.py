"""Check controlled CSV schema, torque reporting, determinism, and rejection."""
import csv
import io
import subprocess
import sys

exe=sys.argv[1]
base=[exe,"rk4","1","1","1","1","0.5","0.5","0.08333333333333333",
      "0.08333333333333333","9.81","0.02","0.02","0","0","0","0",
      "20","20","5","5","0.5","0.3","0.2","-0.1","0","0","0","0.01"]
def run(args):
    return subprocess.run(args,capture_output=True,text=True)

a,b=run(base+["3"]),run(base+["3"])
assert a.returncode==b.returncode==0 and a.stdout==b.stdout
rows=list(csv.DictReader(io.StringIO(a.stdout)))
assert len(rows)==4
assert list(rows[0])==["time_s","q1_ref_rad","q2_ref_rad","w1_ref_rad_s",
                       "w2_ref_rad_s","q1_rad","q2_rad","w1_rad_s","w2_rad_s",
                       "e1_rad","e2_rad","tau1_nm","tau2_nm"]
assert float(rows[0]["tau1_nm"])==0.5
assert float(rows[0]["tau2_nm"])==-0.3
assert abs(float(rows[-1]["time_s"])-.03)<1e-15
assert all(abs(float(row["tau1_nm"]))<=.5 and abs(float(row["tau2_nm"]))<=.3
           for row in rows)
assert len(list(csv.DictReader(io.StringIO(run(base+["0"]).stdout))))==1
for args in (base+["-1"],base+["1.5"],base[:1]+["bad"]+base[2:]+["1"],
             base[:21]+["-1"]+base[22:]+["1"],base[:28]+["0"]+["1"]):
    p=run(args)
    assert p.returncode==2 and not p.stdout and p.stderr.startswith("error:"),args
print("control_cli_test passed")
