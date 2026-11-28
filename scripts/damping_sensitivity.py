#!/usr/bin/env python3
"""Probe local training sensitivity and a deliberately uninformative rest motion."""
import argparse

from calibration import Motion, load_manifest, load_split, training_objective


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("executable")
    args = parser.parse_args()
    manifest = load_manifest()
    training = load_split(manifest,"training")
    b1,b2 = manifest["truth"]["b1"],manifest["truth"]["b2"]
    baseline = training_objective(args.executable,manifest,training,b1,b2)
    print("case,b1_kg_m2_s,b2_kg_m2_s,objective_rad2")
    print(f"training_truth,{b1:.6f},{b2:.6f},{baseline:.12e}")
    for name,x,y in (("b1_minus",b1-0.02,b2),("b1_plus",b1+0.02,b2),
                     ("b2_minus",b1,b2-0.02),("b2_plus",b1,b2+0.02)):
        value=training_objective(args.executable,manifest,training,x,y)
        print(f"{name},{x:.6f},{y:.6f},{value:.12e}")
        assert value > baseline + 1e-8
    # At the downward rest equilibrium every velocity is zero, hence both
    # damping torques vanish for every admissible coefficient pair.
    dt=manifest["observation_dt_s"]
    count=round(manifest["duration_s"]/dt)
    rows=tuple((i*dt,0,0,0,0) for i in range(count+1))
    rest=(Motion("rest","training",(0,0,0,0),rows),)
    for x,y in ((0,0),(b1,b2),(0.5,0.5)):
        value=training_objective(args.executable,manifest,rest,x,y)
        print(f"rest,{x:.6f},{y:.6f},{value:.12e}")
        assert value == 0


if __name__ == "__main__":
    main()
