#!/usr/bin/env python3
"""Fit on frozen training motions, then score unseen held-out motions."""
import argparse
import json

from calibration import fit, load_manifest, load_split, metrics


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("executable", help="path to built two_link CLI")
    args = parser.parse_args()
    manifest = load_manifest()
    training = load_split(manifest, "training")
    b1, b2, objective = fit(args.executable, manifest, training)
    train_angle, train_speed = metrics(args.executable, manifest, training, b1, b2)
    # Do not open held-out observations until parameter selection has ended.
    held_out = load_split(manifest, "held_out")
    held_angle, held_speed = metrics(args.executable, manifest, held_out, b1, b2)
    result = {
        "fitted_b1_kg_m2_s": b1, "fitted_b2_kg_m2_s": b2,
        "truth_b1_kg_m2_s": manifest["truth"]["b1"],
        "truth_b2_kg_m2_s": manifest["truth"]["b2"],
        "training_objective_rad2": objective,
        "training_angle_rmse_rad": train_angle,
        "training_speed_rmse_rad_s": train_speed,
        "held_out_angle_rmse_rad": held_angle,
        "held_out_speed_rmse_rad_s": held_speed,
    }
    print(json.dumps(result, indent=2, sort_keys=True))


if __name__ == "__main__":
    main()
