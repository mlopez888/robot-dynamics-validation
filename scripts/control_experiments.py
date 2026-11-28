#!/usr/bin/env python3
"""Reproducible unsaturated and saturated tracking runs."""
import argparse
import csv
import io
import json
import math
import subprocess


def command(exe, limits, steps=400):
    # Unit-link model with viscous damping; 2 s, h=0.005 s.
    fields=(1,1,1,1,.5,.5,1/12,1/12,9.81,.02,.02,
            0,0,0,0,20,20,5,5,*limits,.2,-.1,.1,.08,2,.005,steps)
    return [exe,"rk4",*(str(value) for value in fields)]


def run(exe, limits, steps=400):
    output=subprocess.run(command(exe,limits,steps),capture_output=True,text=True,check=True).stdout
    reader=csv.DictReader(io.StringIO(output))
    rows=[{key:float(value) for key,value in row.items()} for row in reader]
    assert len(rows)==steps+1
    return rows


def summarize(rows, limits):
    # Exclude the identical initial-condition error from both comparisons.
    samples=rows[1:]
    errors=[row[key] for row in samples for key in ("e1_rad","e2_rad")]
    rms=math.sqrt(sum(x*x for x in errors)/len(errors))
    maximum=[max(abs(row[key]) for row in rows) for key in ("tau1_nm","tau2_nm")]
    fraction=[sum(abs(abs(row[key])-limit)<1e-10 for row in rows)/len(rows)
              for key,limit in zip(("tau1_nm","tau2_nm"),limits)]
    final=rows[-1]
    return {"angle_rmse_rad":rms,"max_abs_tau1_nm":maximum[0],
            "max_abs_tau2_nm":maximum[1],"limit_fraction_joint1":fraction[0],
            "limit_fraction_joint2":fraction[1],
            "final_abs_e1_rad":abs(final["e1_rad"]),
            "final_abs_e2_rad":abs(final["e2_rad"])}


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument("executable")
    args=parser.parse_args()
    generous=(100,100)
    tight=(.5,.3)
    free=summarize(run(args.executable,generous),generous)
    limited=summarize(run(args.executable,tight),tight)
    print(json.dumps({"unsaturated":free,"saturated":limited},indent=2,sort_keys=True))
    assert free["angle_rmse_rad"] < limited["angle_rmse_rad"]
    assert free["max_abs_tau1_nm"] < generous[0]
    assert free["max_abs_tau2_nm"] < generous[1]
    assert limited["max_abs_tau1_nm"] <= tight[0]+1e-12
    assert limited["max_abs_tau2_nm"] <= tight[1]+1e-12
    assert limited["limit_fraction_joint1"] > .1
    assert limited["limit_fraction_joint2"] > .1


if __name__=="__main__":
    main()
