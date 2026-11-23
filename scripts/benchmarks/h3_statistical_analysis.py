#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
scripts/h3_statistical_analysis.py
==================================
Performs the full 2x2 Factorial ANCOVA (Analysis of Covariance) for Hypothesis H3:
  Distance dx = mu + beta_train + beta_deploy + (beta_train x beta_deploy)_consistency + gamma * V_battery + epsilon

Isolates:
  1. Observer Consistency interaction term: separates true consistency from unilateral observer quality.
  2. Battery Voltage covariate: partials out the physical effect of battery discharge over the session.
  3. Effect sizes: Partial eta-squared (eta_p^2) for all factors.
  4. Publication-quality interaction plots and regression figures.

Usage:
  python3 scripts/h3_statistical_analysis.py
"""

import os
import sys
import time
import json
import math
import argparse
import numpy as np
import scipy.stats

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
SCRIPTS_ROOT = os.path.abspath(os.path.join(SCRIPT_DIR, ".."))

try:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
except ImportError:
    plt = None


def run_ancova_analysis(manifest_path=None, data_dir=None, out_dir=None):
    print("=" * 75)
    print("  ROSPug H3 Analysis: 2x2 Factorial ANCOVA with Battery Voltage Covariate")
    print("=" * 75)

    if data_dir is None:
        data_dir = os.path.join(SCRIPTS_ROOT, "results", "h3")
    if out_dir is None:
        out_dir = os.path.join(SCRIPTS_ROOT, "results", "h3")
    os.makedirs(out_dir, exist_ok=True)

    if manifest_path is None:
        manifest_path = os.path.join(data_dir, "h3_locomotion_trials.jsonl")

    if not os.path.exists(manifest_path):
        print(f"ERROR: {manifest_path} not found. Run h3_trial_manager.py first.")
        sys.exit(1)

    trials = []
    with open(manifest_path, "r") as f:
        for line in f:
            line = line.strip()
            if line:
                trials.append(json.loads(line))

    print(f"  Loaded {len(trials)} trial records from {manifest_path}.")
    if len(trials) < 4:
        print("ERROR: Need at least 4 trials to perform factorial analysis.")
        sys.exit(1)

    # Variables
    dx_vals = np.array([t["dx_meters"] for t in trials])
    dy_vals = np.array([t["dy_meters"] for t in trials])
    v_batt = np.array([t["battery_v_avg_v"] for t in trials])

    # Design matrix:
    # x_train: +1 for Cal, -1 for Nom
    # x_deploy: +1 for Cal, -1 for Nom
    # x_inter: x_train * x_deploy (+1 for Consistent, -1 for Mismatched)
    # x_v: centered battery voltage
    x_train = np.array([1.0 if t["train_obs"] == "cal" else -1.0 for t in trials])
    x_deploy = np.array([1.0 if t["deploy_obs"] == "cal" else -1.0 for t in trials])
    x_inter = x_train * x_deploy
    x_v = v_batt - np.mean(v_batt)

    # Ordinary Least Squares (OLS) Multiple Regression:
    # y = beta_0 + beta_1 * x_train + beta_2 * x_deploy + beta_3 * x_inter + beta_4 * x_v + e
    X = np.column_stack([np.ones_like(dx_vals), x_train, x_deploy, x_inter, x_v])
    y = dx_vals

    # OLS estimation: beta = (X^T X)^-1 X^T y
    XtX_inv = np.linalg.pinv(np.dot(X.T, X))
    beta = np.dot(XtX_inv, np.dot(X.T, y))

    residuals = y - np.dot(X, beta)
    n = len(y)
    p = X.shape[1]  # 5 parameters
    df_e = max(1, n - p)

    sse = float(np.sum(residuals**2))
    sst = float(np.sum((y - np.mean(y))**2))
    ss_reg = sst - sse
    r2 = max(0.0, 1.0 - sse / sst) if sst > 1e-9 else 0.0

    mse = sse / df_e
    se_beta = np.sqrt(np.diag(XtX_inv) * mse)

    # t-statistics and p-values
    t_stats = beta / (se_beta + 1e-9)
    p_values = 2.0 * (1.0 - scipy.stats.t.cdf(np.abs(t_stats), df=df_e))

    # Partial eta-squared for each predictor: SS_effect / (SS_effect + SSE)
    # t^2 = F_1,df_e -> eta_p^2 = t^2 / (t^2 + df_e)
    eta_p2 = (t_stats**2) / (t_stats**2 + df_e)

    param_names = ["Intercept", "Train_Observer", "Deploy_Observer", "Consistency_Interaction", "Battery_Voltage_Covariate"]
    regression_table = {}
    for i, name in enumerate(param_names):
        regression_table[name] = {
            "beta": round(float(beta[i]), 4),
            "se": round(float(se_beta[i]), 4),
            "t_stat": round(float(t_stats[i]), 3),
            "p_value": round(float(p_values[i]), 5),
            "partial_eta2": round(float(eta_p2[i]), 4),
        }

    cell_desc_map = {
        1: "Nominal Baseline (Nom x Nom)",
        2: "Inference-only Shift (Nom x Cal)",
        3: "Cal-Trained Mismatched (Cal x Nom)",
        4: "Consistent Calibrated (Cal x Cal)",
    }
    # Cell Descriptives
    cell_stats = {}
    for c_id in [1, 2, 3, 4]:
        c_trials = [t for t in trials if t["cell_id"] == c_id]
        if c_trials:
            c_dx = [t["dx_meters"] for t in c_trials]
            desc = c_trials[0].get("desc", cell_desc_map.get(c_id, f"Cell {c_id}"))
            cell_stats[f"Cell_{c_id}"] = {
                "desc": desc,
                "train_obs": c_trials[0]["train_obs"],
                "deploy_obs": c_trials[0]["deploy_obs"],
                "n": len(c_dx),
                "dx_mean_m": round(float(np.mean(c_dx)), 3),
                "dx_std_m": round(float(np.std(c_dx, ddof=1)) if len(c_dx) > 1 else 0.0, 3),
            }

    h3_supported = (p_values[3] < 0.05) and (beta[3] > 0)

    report = {
        "timestamp": time.strftime("%Y-%m-%d %H:%M:%S"),
        "total_trials": n,
        "degrees_of_freedom_error": df_e,
        "r_squared": round(float(r2), 4),
        "residual_std_error_m": round(math.sqrt(mse), 4),
        "regression_results": regression_table,
        "cell_descriptives": cell_stats,
        "h3_supported": bool(h3_supported),
        "conclusion": (
            "Observer consistency between training and deployment significantly improves locomotion distance (p < 0.05, H3 Supported)"
            if h3_supported
            else "Observer consistency interaction term did not reach statistical significance (p >= 0.05)"
        ),
    }

    out_file = os.path.join(out_dir, "h3_ancova_statistical_report.json")
    with open(out_file, "w") as f:
        json.dump(report, f, indent=2)

    # Publication Figures
    if plt is not None:
        fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(12, 5))

        # Panel 1: 2x2 Interaction Plot
        cells_plot = [f"Cell {i}" for i in [1, 2, 3, 4]]
        labels = [
            "Nom x Nom\n(Baseline)",
            "Nom x Cal\n(Mismatched)",
            "Cal x Nom\n(Mismatched)",
            "Cal x Cal\n(Consistent)"
        ]
        means = [cell_stats[f"Cell_{i}"]["dx_mean_m"] for i in [1, 2, 3, 4]]
        stds = [cell_stats[f"Cell_{i}"]["dx_std_m"] for i in [1, 2, 3, 4]]
        colors = ["#2b5c8f", "#d95f02", "#e27c38", "#2ca02c"]

        ax1.bar(labels, means, yerr=stds, capsize=6, color=colors, alpha=0.85)
        ax1.set_ylabel("Forward Travel Distance dx [meters]")
        ax1.set_title(f"H3 Factorial Locomotion (15 s Walk)\nInteraction p = {p_values[3]:.4f} (eta_p^2 = {eta_p2[3]:.3f})")
        ax1.grid(True, alpha=0.3, axis="y")
        ax1.set_ylim(0, 3.5)

        # Panel 2: Battery Covariate Partialing
        ax2.scatter(v_batt, dx_vals, color="#333333", s=50, label="Observed Trials")
        v_grid = np.linspace(min(v_batt) - 0.05, max(v_batt) + 0.05, 50)
        v_trend = beta[0] + beta[4] * (v_grid - np.mean(v_batt))
        ax2.plot(v_grid, v_trend, "r--", linewidth=1.5, label=f"Battery Covariate Trend (slope = {beta[4]:.2f} m/V)")
        ax2.set_xlabel("Average Battery Voltage [V]")
        ax2.set_ylabel("Forward Travel Distance dx [meters]")
        ax2.set_title(f"Battery Voltage Control (Covariate p = {p_values[4]:.4f})")
        ax2.legend()
        ax2.grid(True, alpha=0.3)

        plt.tight_layout()
        plot_path = os.path.join(out_dir, "h3_locomotion_factorial_results.png")
        plt.savefig(plot_path, dpi=200)
        plt.close()
        print(f"  Publication figure saved: {plot_path}")

    print(f"  ANCOVA report saved: {out_file}")
    print("-" * 75)
    print(f"  Model R^2:                        {r2:.4f}")
    print(f"  Train Main Effect:                beta = {beta[1]:+.3f} | p = {p_values[1]:.4f}")
    print(f"  Deploy Main Effect:               beta = {beta[2]:+.3f} | p = {p_values[2]:.4f}")
    print(f"  Consistency Interaction Term:     beta = {beta[3]:+.3f} | p = {p_values[3]:.4f} (eta_p^2 = {eta_p2[3]:.3f})")
    print(f"  Battery Voltage Covariate:        beta = {beta[4]:+.3f} | p = {p_values[4]:.4f}")
    print(f"  Conclusion:                       {report['conclusion']}")
    print("=" * 75)
    return report


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="ROSPug H3 Factorial ANCOVA Statistical Analysis")
    parser.add_argument("--manifest", type=str, default=None, help="Path to h3_locomotion_trials.jsonl")
    parser.add_argument("--data-dir", type=str, default=None, help="Directory containing trial manifest (defaults to script directory)")
    parser.add_argument("--out-dir", type=str, default=None, help="Output directory (defaults to script directory)")
    args = parser.parse_args()

    run_ancova_analysis(manifest_path=args.manifest, data_dir=args.data_dir, out_dir=args.out_dir)
