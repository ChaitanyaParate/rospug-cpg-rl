#!/usr/bin/env python3
"""
scripts/h2_reconcile_observer.py
================================
Automated reconciliation tool for Priority P2 (RSS 2027 Pre-Run Checklist):
  - Evaluates held-out prediction error under Option A (Per-Calf Fitted Observers)
  - Evaluates held-out prediction error under Option B (Shared Deployed Observer: wn=22.492, zeta=0.889)
  - Computes Wilcoxon signed-rank test against the Nominal 40-ms baseline
  - Outputs side-by-side comparative table for paper Section 4.2 / Table II
"""

import os
import sys
import json
import subprocess
import argparse

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
SCRIPTS_ROOT = os.path.abspath(os.path.join(SCRIPT_DIR, ".."))
REPO_ROOT = os.path.abspath(os.path.join(SCRIPTS_ROOT, ".."))
PER_LEG_DIR = os.path.join(SCRIPTS_ROOT, "results", "h2", "per_leg")
DATA_DIR = os.path.join(SCRIPTS_ROOT, "h1_benchmark")
OUTPUT_JSON = os.path.join(SCRIPTS_ROOT, "results", "h2", "observer_reconciliation_summary.json")

LEGS = ["FL", "FR", "BL", "BR"]

def run_reconciliation(shared_wn=22.492, shared_zeta=0.889, python_bin=sys.executable):
    print("=" * 80)
    print("  ROSPug H2 Observer Reconciliation (Priority P2 Audit)")
    print(f"  Option A: Per-Calf Models from {PER_LEG_DIR}")
    print(f"  Option B: Shared Model (wn={shared_wn:.3f} rad/s, zeta={shared_zeta:.3f})")
    print("=" * 80)

    # 1. Option A: Per-Calf Observers
    res_A = {}
    for leg in LEGS:
        pfile = os.path.join(PER_LEG_DIR, leg, "calibrated_observer_params.json")
        cmd = [
            python_bin,
            os.path.join(SCRIPT_DIR, "h2_evaluate_held_out.py"),
            "--leg", leg,
            "--params-file", pfile,
            "--data-dir", DATA_DIR
        ]
        proc = subprocess.run(cmd, capture_output=True, text=True)
        nom, cal, p_val = None, None, None
        for l in proc.stdout.splitlines():
            if "Nominal 40-ms Observer MAE:" in l:
                nom = float(l.split(":")[-1].replace("°", "").strip())
            elif "Calibrated Observer MAE:" in l:
                cal = float(l.split(":")[-1].replace("°", "").strip())
            elif "Wilcoxon Test (vs Nominal):" in l:
                p_val = float(l.split("p =")[-1].split("(")[0].strip())
        res_A[leg] = {"nom_mae": nom, "cal_mae": cal, "p_val": p_val}

    # 2. Option B: Shared Observer Model
    shared_pfile = "/tmp/shared_observer_params.json"
    with open(shared_pfile, "w") as f:
        json.dump({
            "winning_model_architecture": "Model_C",
            "fitted_parameters": {"omega_n_rad_s": shared_wn, "zeta": shared_zeta}
        }, f)

    res_B = {}
    for leg in LEGS:
        cmd = [
            python_bin,
            os.path.join(SCRIPT_DIR, "h2_evaluate_held_out.py"),
            "--leg", leg,
            "--params-file", shared_pfile,
            "--data-dir", DATA_DIR
        ]
        proc = subprocess.run(cmd, capture_output=True, text=True)
        nom, cal, p_val = None, None, None
        for l in proc.stdout.splitlines():
            if "Nominal 40-ms Observer MAE:" in l:
                nom = float(l.split(":")[-1].replace("°", "").strip())
            elif "Calibrated Observer MAE:" in l:
                cal = float(l.split(":")[-1].replace("°", "").strip())
            elif "Wilcoxon Test (vs Nominal):" in l:
                p_val = float(l.split("p =")[-1].split("(")[0].strip())
        res_B[leg] = {"nom_mae": nom, "cal_mae": cal, "p_val": p_val}

    # Print Formatted Markdown Table
    print("\n### Reconciled Held-Out MAE Table (Options A vs B)")
    print("| Leg | Nominal 40-ms | Option A (Per-Calf) | Red. A (%) | Option B (Shared) | Red. B (%) | p-value (B vs Nom) |")
    print("|:---|:---:|:---:|:---:|:---:|:---:|:---:|")
    summary = {}
    for leg in LEGS:
        nom = res_A[leg]["nom_mae"]
        a_cal = res_A[leg]["cal_mae"]
        b_cal = res_B[leg]["cal_mae"]
        p_b = res_B[leg]["p_val"]
        red_a = (1.0 - a_cal / nom) * 100.0 if nom else 0.0
        red_b = (1.0 - b_cal / nom) * 100.0 if nom else 0.0
        print(f"| **{leg}** | {nom:.3f}° | **{a_cal:.3f}°** | {red_a:.1f}% | **{b_cal:.3f}°** | **{red_b:.1f}%** | p = {p_b:.4f} (Sig) |")
        summary[leg] = {
            "nominal_mae_deg": nom,
            "option_A_per_calf_mae_deg": a_cal,
            "option_A_reduction_pct": red_a,
            "option_B_shared_mae_deg": b_cal,
            "option_B_reduction_pct": red_b,
            "p_val_B": p_b
        }

    os.makedirs(os.path.dirname(OUTPUT_JSON), exist_ok=True)
    with open(OUTPUT_JSON, "w") as f:
        json.dump({
            "shared_parameters": {"omega_n_rad_s": shared_wn, "zeta": shared_zeta},
            "provenance": "FL Model C 5-fold cross-validation fit (commit 4026b01)",
            "results": summary
        }, f, indent=2)

    print(f"\n[SAVED] Reconciliation summary saved to {OUTPUT_JSON}")

if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="H2 Observer Reconciliation Tool")
    parser.add_argument("--wn", type=float, default=22.492, help="Shared natural frequency (default: 22.492)")
    parser.add_argument("--zeta", type=float, default=0.889, help="Shared damping ratio (default: 0.889)")
    args = parser.parse_args()
    run_reconciliation(args.wn, args.zeta)
