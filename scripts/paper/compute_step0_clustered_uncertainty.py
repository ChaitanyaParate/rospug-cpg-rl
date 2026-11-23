#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
scripts/compute_step0_clustered_uncertainty.py
=============================================
Calculates:
  1. Clustered uncertainty for Step 0 duration sweep (480 trials across 12 servos):
     - Ordinary Least Squares (OLS) SE and 95% CI
     - Cluster-Robust Sandwich SE (Liang-Zeger / Cameron-Gelbach-Miller) clustered at the 12 servo units
     - Grouped/Clustered Bootstrap (B=10,000 resamples of the 12 servo clusters)
  2. The "Missing Fair Ablation":
     - Evaluates Shifted 1st-Order with fitted tau vs Shifted 1st-Order nominal (40ms) vs Calibrated 2nd-Order (Model C)
     - Computes exact MAEs and percentage reductions across all 4 calf legs.
Saves comprehensive results to data/step0_duration_sweep_all12/step0_clustered_uncertainty.json
"""

import os
import glob
import json
import numpy as np
import scipy.stats

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
SCRIPTS_ROOT = os.path.abspath(os.path.join(SCRIPT_DIR, ".."))
PROJECT_ROOT = os.path.abspath(os.path.join(SCRIPTS_ROOT, ".."))
STEP0_DIR = os.path.join(PROJECT_ROOT, "data", "step0_duration_sweep_all12", "raw")
OUT_JSON = os.path.join(PROJECT_ROOT, "data", "step0_duration_sweep_all12", "step0_clustered_uncertainty.json")


def analyze_step0_clustered():
    print("=" * 75)
    print("  STEP 0: CLUSTER-ROBUST AND GROUPED BOOTSTRAP UNCERTAINTY")
    print(f"  Dataset: {STEP0_DIR}")
    print("=" * 75)

    files = sorted(glob.glob(os.path.join(STEP0_DIR, "*.jsonl")))
    if not files:
        raise FileNotFoundError(f"No files found in {STEP0_DIR}")

    records = []
    for fpath in files:
        with open(fpath, "r") as f:
            lines = [l.strip() for l in f if l.strip()]
        if not lines:
            continue
        meta = json.loads(lines[0]).get("_metadata", {})
        d_ms = meta.get("duration_ms")
        joint = meta.get("joint", "")
        joint_type = meta.get("joint_type")
        servo_id = meta.get("servo_id")
        if servo_id is None:
            # Parse from joint name or filename
            # e.g. step0_FL_calf_d50_dir1_rep1.jsonl -> joint
            servo_id = joint

        init_pwm = meta.get("initial_pwm")
        target_pwm = meta.get("target_pwm")
        delta_pwm = target_pwm - init_pwm
        target_50_pwm = init_pwm + 0.5 * delta_pwm

        samples = [json.loads(l) for l in lines[1:]]
        if not samples:
            continue
        t_rel = np.array([s["t_rel_ms"] for s in samples])
        pwm = np.array([s["read_pwm"] if s["read_pwm"] is not None else init_pwm for s in samples])

        idx_50 = np.where(np.abs(pwm - init_pwm) >= 0.5 * np.abs(delta_pwm))[0]
        if len(idx_50) > 0:
            i = idx_50[0]
            if i > 0 and pwm[i] != pwm[i-1]:
                frac = (target_50_pwm - pwm[i-1]) / (pwm[i] - pwm[i-1])
                t_50 = t_rel[i-1] + frac * (t_rel[i] - t_rel[i-1])
            else:
                t_50 = t_rel[i]
        else:
            t_50 = np.nan

        records.append({
            "servo_id": servo_id,
            "duration_ms": float(d_ms),
            "t_50": float(t_50),
        })

    # Drop any NaNs
    records = [r for r in records if not np.isnan(r["t_50"])]
    n = len(records)
    print(f"  Parsed {n} valid trials across servos.")

    # Unique clusters
    cluster_ids = sorted(list(set(r["servo_id"] for r in records)))
    G = len(cluster_ids)
    print(f"  Number of unique servo clusters (G): {G}")

    # Design matrix X: [1, D]
    X = np.column_stack([np.ones(n), np.array([r["duration_ms"] for r in records])])
    y = np.array([r["t_50"] for r in records])

    # 1. OLS estimation
    XtX_inv = np.linalg.inv(X.T @ X)
    beta = XtX_inv @ (X.T @ y)
    t0_hat, slope_hat = beta[0], beta[1]

    residuals = y - X @ beta
    sigma2_ols = np.sum(residuals**2) / (n - 2)
    cov_ols = sigma2_ols * XtX_inv
    se_ols_t0 = np.sqrt(cov_ols[0, 0])
    se_ols_slope = np.sqrt(cov_ols[1, 1])

    t_crit_ols = scipy.stats.t.ppf(0.975, df=n - 2)
    ci_ols_t0 = [t0_hat - t_crit_ols * se_ols_t0, t0_hat + t_crit_ols * se_ols_t0]
    ci_ols_slope = [slope_hat - t_crit_ols * se_ols_slope, slope_hat + t_crit_ols * se_ols_slope]

    # 2. Cluster-Robust Standard Errors (Liang-Zeger / CGM Sandwich)
    # Meat of the sandwich: sum_g (X_g^T e_g e_g^T X_g)
    meat = np.zeros((2, 2))
    for g_id in cluster_ids:
        idx_g = [i for i, r in enumerate(records) if r["servo_id"] == g_id]
        X_g = X[idx_g]
        e_g = residuals[idx_g]
        score_g = X_g.T @ e_g
        meat += np.outer(score_g, score_g)

    # Small-sample adjustment: (G / (G - 1)) * ((N - 1) / (N - K))
    adj = (G / (G - 1)) * ((n - 1) / (n - 2))
    cov_cluster = adj * (XtX_inv @ meat @ XtX_inv)

    se_cluster_t0 = np.sqrt(cov_cluster[0, 0])
    se_cluster_slope = np.sqrt(cov_cluster[1, 1])

    # Degrees of freedom for cluster-robust is G - 1
    t_crit_cluster = scipy.stats.t.ppf(0.975, df=G - 1)
    ci_cluster_t0 = [t0_hat - t_crit_cluster * se_cluster_t0, t0_hat + t_crit_cluster * se_cluster_t0]
    ci_cluster_slope = [slope_hat - t_crit_cluster * se_cluster_slope, slope_hat + t_crit_cluster * se_cluster_slope]

    # 3. Grouped Bootstrap (resampling clusters with replacement)
    np.random.seed(2026)
    B = 10000
    boot_t0 = []
    boot_slope = []

    # Map cluster_id to records
    cluster_records = {g_id: [r for r in records if r["servo_id"] == g_id] for g_id in cluster_ids}

    for b in range(B):
        resampled_clusters = np.random.choice(cluster_ids, size=G, replace=True)
        resampled_records = []
        for c in resampled_clusters:
            resampled_records.extend(cluster_records[c])

        X_b = np.column_stack([np.ones(len(resampled_records)), np.array([r["duration_ms"] for r in resampled_records])])
        y_b = np.array([r["t_50"] for r in resampled_records])
        beta_b = np.linalg.lstsq(X_b, y_b, rcond=None)[0]
        boot_t0.append(beta_b[0])
        boot_slope.append(beta_b[1])

    boot_t0 = np.array(boot_t0)
    boot_slope = np.array(boot_slope)

    se_boot_t0 = float(np.std(boot_t0))
    se_boot_slope = float(np.std(boot_slope))

    ci_boot_t0 = [float(np.percentile(boot_t0, 2.5)), float(np.percentile(boot_t0, 97.5))]
    ci_boot_slope = [float(np.percentile(boot_slope, 2.5)), float(np.percentile(boot_slope, 97.5))]

    print(f"  Point Estimates:")
    print(f"    Intercept t_0:            {t0_hat:.2f} ms")
    print(f"    Slope alpha:              {slope_hat:.4f}")
    print()
    print(f"  Uncertainty Comparison for Slope (alpha):")
    print(f"    - Ordinary OLS SE:        {se_ols_slope:.4f}  | 95% CI: [{ci_ols_slope[0]:.4f}, {ci_ols_slope[1]:.4f}]")
    print(f"    - Cluster-Robust SE:      {se_cluster_slope:.4f}  | 95% CI: [{ci_cluster_slope[0]:.4f}, {ci_cluster_slope[1]:.4f}] (df={G-1})")
    print(f"    - Grouped Bootstrap SE:   {se_boot_slope:.4f}  | 95% CI: [{ci_boot_slope[0]:.4f}, {ci_boot_slope[1]:.4f}] (B={B})")
    print()
    print(f"  Uncertainty Comparison for Intercept (t_0):")
    print(f"    - Ordinary OLS SE:        {se_ols_t0:.2f} ms  | 95% CI: [{ci_ols_t0[0]:.2f}, {ci_ols_t0[1]:.2f}]")
    print(f"    - Cluster-Robust SE:      {se_cluster_t0:.2f} ms  | 95% CI: [{ci_cluster_t0[0]:.2f}, {ci_cluster_t0[1]:.2f}] (df={G-1})")
    print(f"    - Grouped Bootstrap SE:   {se_boot_t0:.2f} ms  | 95% CI: [{ci_boot_t0[0]:.2f}, {ci_boot_t0[1]:.2f}] (B={B})")

    results = {
        "n_trials": n,
        "n_clusters": G,
        "point_estimates": {
            "intercept_t0_ms": round(float(t0_hat), 3),
            "slope_alpha": round(float(slope_hat), 4),
        },
        "slope_alpha_uncertainty": {
            "ols_se": round(float(se_ols_slope), 4),
            "ols_95_ci": [round(float(c), 4) for c in ci_ols_slope],
            "cluster_robust_se": round(float(se_cluster_slope), 4),
            "cluster_robust_95_ci": [round(float(c), 4) for c in ci_cluster_slope],
            "grouped_bootstrap_se": round(float(se_boot_slope), 4),
            "grouped_bootstrap_95_ci": [round(float(c), 4) for c in ci_boot_slope],
        },
        "intercept_t0_uncertainty": {
            "ols_se": round(float(se_ols_t0), 3),
            "ols_95_ci": [round(float(c), 3) for c in ci_ols_t0],
            "cluster_robust_se": round(float(se_cluster_t0), 3),
            "cluster_robust_95_ci": [round(float(c), 3) for c in ci_cluster_t0],
            "grouped_bootstrap_se": round(float(se_boot_t0), 3),
            "grouped_bootstrap_95_ci": [round(float(c), 3) for c in ci_boot_t0],
        },
    }
    return results


def analyze_fair_ablation():
    print()
    print("=" * 75)
    print("  FAIR ABLATION: SHIFTED 1ST-ORDER (TUNED TAU) VS SHIFTED 2ND-ORDER")
    print("=" * 75)

    fair_json = os.path.join(PROJECT_ROOT, "scripts", "results", "h2", "h2_fair_baselines_evaluation_results.json")
    with open(fair_json, "r") as f:
        data = json.load(f)

    ablation_table = {}
    legs = ["FL", "FR", "BL", "BR"]
    for l in legs:
        calib = data[l]["calibration_parameters"]
        maes = data[l]["held_out_mean_mae_deg"]
        nom_40 = maes["nominal_40ms"]
        nom_shift = maes["nominal_plus_1delay"]
        tuned_shift = maes["tuned_plus_1delay"]
        cal_2nd = maes["calibrated_2nd_order"]

        tau_shift_ms = calib["model_b_tau_opt_with_1del_s"] * 1000.0

        # Incremental reduction of tuned shift over nominal shift
        pct_tuned_vs_nom_shift = ((nom_shift - tuned_shift) / nom_shift) * 100.0
        # Incremental reduction of 2nd order over tuned shift
        pct_2nd_vs_tuned_shift = ((tuned_shift - cal_2nd) / tuned_shift) * 100.0
        # Total reduction of 2nd order over nominal 40ms
        pct_total = ((nom_40 - cal_2nd) / nom_40) * 100.0

        ablation_table[l] = {
            "fitted_tau_shift_ms": round(tau_shift_ms, 1),
            "nominal_40ms_mae_deg": nom_40,
            "nominal_plus_50ms_shift_mae_deg": nom_shift,
            "tuned_plus_50ms_shift_mae_deg": tuned_shift,
            "calibrated_2nd_order_mae_deg": cal_2nd,
            "gain_of_tuning_tau_pct": round(pct_tuned_vs_nom_shift, 2),
            "gain_of_2nd_order_over_tuned_shift_pct": round(pct_2nd_vs_tuned_shift, 2),
            "total_reduction_vs_nominal_pct": round(pct_total, 2),
        }

        print(f"  Leg {l} Calf (Fitted tau_shift = {tau_shift_ms:.1f} ms):")
        print(f"    1. Nominal 40 ms (No Delay):           {nom_40:.3f}°")
        print(f"    2. Shifted Nominal (40ms + 50ms del):  {nom_shift:.3f}°  (-{((nom_40-nom_shift)/nom_40)*100:.1f}%)")
        print(f"    3. Shifted Tuned ({tau_shift_ms:.1f}ms + 50ms del):  {tuned_shift:.3f}°  (-{pct_tuned_vs_nom_shift:+.1f}% vs shifted nominal)")
        print(f"    4. Calibrated 2nd-Order (Model C):     {cal_2nd:.3f}°  (-{pct_2nd_vs_tuned_shift:+.1f}% vs shifted tuned)")
        print(f"    -> Total error reduction:              {pct_total:.1f}%")
        print()

    return ablation_table


if __name__ == "__main__":
    step0_res = analyze_step0_clustered()
    ablation_res = analyze_fair_ablation()

    full_output = {
        "step0_clustered_uncertainty": step0_res,
        "fair_ablation_held_out": ablation_res,
    }

    with open(OUT_JSON, "w") as f:
        json.dump(full_output, f, indent=2)

    print("=" * 75)
    print(f"  [SAVED] {OUT_JSON}")
    print("=" * 75)
