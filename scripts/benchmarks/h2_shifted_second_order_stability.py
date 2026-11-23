#!/usr/bin/env python3
"""Check Model D fit stability under wider natural-frequency bounds.

Every fit uses only the six calibration profiles for that calf. The five
held-out profiles are evaluated only after optimization and are never used to
select parameters or optimizer seeds.
"""
import glob
import json
import math
import os
import sys

import numpy as np
import scipy
import scipy.optimize

_THIS_DIR = os.path.dirname(os.path.abspath(__file__))
if _THIS_DIR not in sys.path:
    sys.path.insert(0, _THIS_DIR)

from h2_evaluate_fair_baselines import SCRIPTS_ROOT, simulate_2nd_order
from h2_shifted_second_order_ablation import delay_one, load


CALIBRATION_KEYS = ["sine_f0.5", "sine_f1.5", "step_pos", "step_neg"]
HELD_OUT_KEYS = ["sine_f1.0", "sine_f3.0", "gait_replay"]
SEEDS = [1, 7, 21, 42, 100]
BOUNDS = {
    "upper_50": [(5.0, 50.0), (0.2, 2.5)],
    "upper_100": [(5.0, 100.0), (0.2, 2.5)],
}


def fit_calibration(calibration, bounds, seed):
    def objective(parameters):
        total = 0.0
        for trial in calibration:
            delayed_command = delay_one(trial["u"])
            error = trial["y"] - simulate_2nd_order(parameters, delayed_command)
            total += float(np.mean(error**2))
        return total

    result = scipy.optimize.differential_evolution(
        objective,
        bounds=bounds,
        strategy="best1bin",
        maxiter=1000,
        popsize=15,
        tol=0.01,
        mutation=(0.5, 1.0),
        recombination=0.7,
        seed=seed,
        polish=True,
        init="latinhypercube",
        updating="immediate",
        workers=1,
    )
    return result


def evaluate_held_out(held_out, parameters):
    per_profile = {}
    for trial in held_out:
        predicted = simulate_2nd_order(parameters, delay_one(trial["u"]))
        per_profile[trial["file"]] = float(
            math.degrees(np.mean(np.abs(trial["y"] - predicted)))
        )
    return per_profile


def summarize(replicates):
    natural_frequencies = [row["omega_n_rad_s"] for row in replicates]
    damping_ratios = [row["zeta"] for row in replicates]
    held_out_mae = [row["held_out_mean_mae_deg"] for row in replicates]
    return {
        "omega_n_rad_s": {
            "mean": float(np.mean(natural_frequencies)),
            "sd": float(np.std(natural_frequencies, ddof=1)),
            "min": float(np.min(natural_frequencies)),
            "max": float(np.max(natural_frequencies)),
        },
        "zeta": {
            "mean": float(np.mean(damping_ratios)),
            "sd": float(np.std(damping_ratios, ddof=1)),
            "min": float(np.min(damping_ratios)),
            "max": float(np.max(damping_ratios)),
        },
        "held_out_mean_mae_deg": {
            "mean": float(np.mean(held_out_mae)),
            "sd_across_optimizer_seeds": float(np.std(held_out_mae, ddof=1)),
            "min": float(np.min(held_out_mae)),
            "max": float(np.max(held_out_mae)),
        },
    }


def main():
    benchmark_dir = os.path.join(SCRIPTS_ROOT, "h1_benchmark")
    report = {
        "method": {
            "model": "one-sample-delayed second-order observer (Model D)",
            "calibration_profiles": CALIBRATION_KEYS,
            "held_out_profiles": HELD_OUT_KEYS,
            "held_out_role": "evaluation only; not used for fitting or seed selection",
            "seeds": SEEDS,
            "natural_frequency_bounds_rad_s": {"upper_50": [5, 50], "upper_100": [5, 100]},
            "zeta_bounds": [0.2, 2.5],
            "scipy_version": scipy.__version__,
            "optimizer": {
                "name": "scipy.optimize.differential_evolution",
                "strategy": "best1bin",
                "maxiter": 1000,
                "popsize": 15,
                "tol": 0.01,
                "mutation": [0.5, 1.0],
                "recombination": 0.7,
                "init": "latinhypercube",
                "polish": True,
                "updating": "immediate",
                "workers": 1,
            },
        },
        "by_calf": {},
    }

    for calf in ["FL", "FR", "BL", "BR"]:
        files = sorted(glob.glob(os.path.join(benchmark_dir, f"h1_hw_{calf}_calf_*.jsonl")))
        calibration = load(
            [path for path in files if any(key in path for key in CALIBRATION_KEYS)], calf
        )
        held_out = load(
            [path for path in files if any(key in path for key in HELD_OUT_KEYS)], calf
        )
        if len(calibration) != 6 or len(held_out) != 5:
            raise RuntimeError(
                f"{calf}: expected 6 calibration and 5 held-out profiles; "
                f"found {len(calibration)} and {len(held_out)}"
            )

        calf_report = {}
        for bound_name, bounds in BOUNDS.items():
            replicates = []
            for seed in SEEDS:
                result = fit_calibration(calibration, bounds, seed)
                parameters = [float(value) for value in result.x]
                profile_mae = evaluate_held_out(held_out, parameters)
                replicate = {
                    "seed": seed,
                    "omega_n_rad_s": parameters[0],
                    "zeta": parameters[1],
                    "calibration_objective_sum_mse_rad2": float(result.fun),
                    "optimizer_nfev": int(result.nfev),
                    "optimizer_success": bool(result.success),
                    "held_out_mae_deg_by_profile": profile_mae,
                    "held_out_mean_mae_deg": float(np.mean(list(profile_mae.values()))),
                }
                replicates.append(replicate)
            calf_report[bound_name] = {
                "summary_across_optimizer_seeds": summarize(replicates),
                "replicates": replicates,
            }
        report["by_calf"][calf] = calf_report
        print(calf)
        for bound_name in BOUNDS:
            print(bound_name, calf_report[bound_name]["summary_across_optimizer_seeds"])

    output_path = os.path.join(
        SCRIPTS_ROOT, "results", "h2", "h2_shifted_second_order_stability.json"
    )
    with open(output_path, "w", encoding="utf-8") as output:
        json.dump(report, output, indent=2)
    print("saved", output_path)


if __name__ == "__main__":
    main()
