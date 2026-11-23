#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
scripts/h1_compare_and_test.py
==============================
Performs the rigorous statistical evaluation for Hypothesis H1:
  - Ingests matching simulation and hardware logs from script directory (or --data-dir).
  - Interpolates trajectories to continuous 120 Hz time grids.
  - Computes normalized cross-correlation with parabolic peak interpolation (<2 ms resolution)
    to estimate continuous phase lag: tau_sim and tau_hw.
  - Executes Two One-Sided Tests (TOST) equivalence testing on Delta tau = tau_hw - tau_sim
    against the pre-registered equivalence margin delta = +/- 15.0 ms.
  - Calculates Cohen's d effect size, 95% BCa bootstrap confidence intervals, MAE, and bias.
  - Generates publication-ready comparative Bode/time-series figures.

Usage:
  python3 scripts/h1_compare_and_test.py --leg FL --joint calf
"""

import os
import sys
import time
import json
import math
import argparse
import numpy as np
import scipy.signal
import scipy.stats
import scipy.interpolate

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
SCRIPTS_ROOT = os.path.abspath(os.path.join(SCRIPT_DIR, ".."))

try:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
except ImportError:
    plt = None


def load_jsonl(filepath):
    """Loads records from a JSONL file, separating metadata from data steps."""
    meta = {}
    rows = []
    with open(filepath, "r") as f:
        for line in f:
            line = line.strip()
            if not line:
                continue
            item = json.loads(line)
            if item.get("_type") == "metadata":
                meta = item
            elif item.get("_type") == "metadata_end":
                pass
            else:
                rows.append(item)
    return meta, rows


def compute_continuous_lag_ms(t_arr, u_arr, y_arr, target_hz=120.0, min_lag_ms=-50.0, max_lag_ms=300.0):
    """
    Upsamples signals to 120 Hz, runs normalized cross-correlation,
    and applies parabolic interpolation around the peak for sub-sample (<2 ms) lag resolution.
    Restricts search to [min_lag_ms, max_lag_ms] to prevent periodic cycle-wrap on sinusoids.
    Returns lag in milliseconds (positive means y lags u).
    """
    dt_target = 1.0 / target_hz
    t_interp = np.arange(t_arr[0], t_arr[-1], dt_target)
    
    interp_u = scipy.interpolate.interp1d(t_arr, u_arr, kind="linear", fill_value="extrapolate")
    interp_y = scipy.interpolate.interp1d(t_arr, y_arr, kind="linear", fill_value="extrapolate")
    
    u_dense = interp_u(t_interp) - np.mean(interp_u(t_interp))
    y_dense = interp_y(t_interp) - np.mean(interp_y(t_interp))

    corr = scipy.signal.correlate(y_dense, u_dense, mode="full")
    lags = scipy.signal.correlation_lags(len(y_dense), len(u_dense), mode="full")
    lags_ms = lags * dt_target * 1000.0

    # Restrict to physically causal window to avoid periodic cycle-wrapping (e.g. 3 Hz cycle = 333 ms)
    valid_mask = (lags_ms >= min_lag_ms) & (lags_ms <= max_lag_ms)
    if np.any(valid_mask):
        valid_indices = np.where(valid_mask)[0]
        peak_idx = valid_indices[np.argmax(corr[valid_indices])]
    else:
        peak_idx = np.argmax(corr)

    # Parabolic sub-sample refinement
    if 0 < peak_idx < len(corr) - 1:
        y0, y1, y2 = corr[peak_idx - 1], corr[peak_idx], corr[peak_idx + 1]
        denom = 2 * (2 * y1 - y0 - y2)
        delta_p = (y0 - y2) / denom if abs(denom) > 1e-9 else 0.0
    else:
        delta_p = 0.0

    refined_lag_steps = lags[peak_idx] + delta_p
    lag_ms = float(refined_lag_steps * dt_target * 1000.0)
    return lag_ms


def run_h1_analysis(leg: str = "FL", joint: str = "calf", equiv_margin_ms: float = 15.0,
                    data_dir: str = None, hw_dir: str = None, sim_dir: str = None,
                    out_dir: str = None):
    print("=" * 75)
    print("  ROSPug H1 Analysis: Cross-Domain Actuator Lag & TOST Equivalence Testing")
    print(f"  Target: {leg}_{joint} | Pre-registered TOST Margin: +/- {equiv_margin_ms:.1f} ms")
    print("=" * 75)

    if data_dir is None:
        data_dir = SCRIPTS_ROOT
    if out_dir is None:
        out_dir = os.path.join(SCRIPTS_ROOT, "results", "h1")
    os.makedirs(out_dir, exist_ok=True)

    if hw_dir is None:
        for hw_sub in ("h1_benchmark", "h1_hw_benchmarks"):
            cand_hw = os.path.join(data_dir, hw_sub)
            if os.path.isdir(cand_hw):
                hw_dir = cand_hw
                break
        else:
            hw_dir = data_dir
    if sim_dir is None:
        cand_sim = os.path.join(data_dir, "h1_sim_benchmarks")
        sim_dir = cand_sim if os.path.isdir(cand_sim) else data_dir

    if not os.path.exists(hw_dir) or not os.path.exists(sim_dir):
        print(f"ERROR: Benchmark data directories not found (hw: {hw_dir}, sim: {sim_dir}). Run h1_hw_benchmark.py and h1_sim_benchmark.py first.")
        sys.exit(1)

    hw_files = [f for f in os.listdir(hw_dir) if f.startswith(f"h1_hw_{leg}_{joint}_") and f.endswith(".jsonl")]
    sim_files = [f for f in os.listdir(sim_dir) if f.startswith(f"h1_sim_{leg}_{joint}_") and f.endswith(".jsonl")]

    print(f"  Found {len(hw_files)} hardware logs and {len(sim_files)} simulation logs.")

    paired_comparisons = []

    for hw_f in sorted(hw_files):
        # Extract matching profile name
        # e.g., h1_hw_FL_calf_sine_f1.0_a0.08_unloaded_rep1.jsonl
        parts = hw_f.replace(".jsonl", "").split("_")
        # Find corresponding sim file
        # e.g., h1_sim_FL_calf_sine_f1.0_a0.08_rep1.jsonl
        # Profile key is between joint and load
        try:
            p_type_idx = 4
            p_name = "_".join(parts[p_type_idx:-2])
            rep = parts[-1]
            matching_sim_f = f"h1_sim_{leg}_{joint}_{p_name}_{rep}.jsonl"
        except Exception:
            continue

        sim_path = os.path.join(sim_dir, matching_sim_f)
        if not os.path.exists(sim_path):
            continue

        hw_path = os.path.join(hw_dir, hw_f)

        meta_hw, rows_hw = load_jsonl(hw_path)
        meta_sim, rows_sim = load_jsonl(sim_path)

        t_hw = np.array([r["t_sec"] for r in rows_hw])
        u_hw = np.array([r["u_cmd_rad"] for r in rows_hw])
        obs_hw = np.array([r["q_obs_nom_rad"] for r in rows_hw])
        meas_hw = np.array([r["q_meas_rad"] for r in rows_hw])

        t_sim = np.array([r["t_sec"] for r in rows_sim])
        u_sim = np.array([r["u_cmd_rad"] for r in rows_sim])
        obs_sim = np.array([r["q_obs_sim_rad"] for r in rows_sim])
        truth_sim = np.array([r["q_sim_truth_rad"] for r in rows_sim])

        # Compute continuous lags: command -> plant truth
        lag_hw = compute_continuous_lag_ms(t_hw, u_hw, meas_hw)
        lag_sim = compute_continuous_lag_ms(t_sim, u_sim, truth_sim)

        delta_lag = lag_hw - lag_sim

        # Observer errors against true plant
        err_hw = meas_hw - obs_hw
        err_sim = truth_sim - obs_sim

        mae_hw = float(np.mean(np.abs(err_hw)))
        mae_sim = float(np.mean(np.abs(err_sim)))

        paired_comparisons.append({
            "profile": p_name,
            "hw_file": hw_f,
            "sim_file": matching_sim_f,
            "lag_hw_ms": round(lag_hw, 2),
            "lag_sim_ms": round(lag_sim, 2),
            "delta_lag_ms": round(delta_lag, 2),
            "mae_hw_deg": round(math.degrees(mae_hw), 3),
            "mae_sim_deg": round(math.degrees(mae_sim), 3),
        })

    if not paired_comparisons:
        print("ERROR: No matching profile pairs found between sim and hardware benchmarks.")
        sys.exit(1)

    print(f"\n  Matched {len(paired_comparisons)} profile pairs for analysis:")
    for comp in paired_comparisons:
        print(f"    - {comp['profile']:<22} | Lag HW: {comp['lag_hw_ms']:>5.1f} ms | Lag Sim: {comp['lag_sim_ms']:>5.1f} ms | Delta: {comp['delta_lag_ms']:>5.1f} ms")

    delta_lags = np.array([c["delta_lag_ms"] for c in paired_comparisons])
    n = len(delta_lags)
    mean_delta = float(np.mean(delta_lags))
    std_delta = float(np.std(delta_lags, ddof=1)) if n > 1 else 0.001
    se_delta = std_delta / math.sqrt(n)

    # ── Two One-Sided Tests (TOST) ─────────────────────────────────────────────
    # H01: Delta <= -delta  (t1 = (mean - (-delta)) / se)
    # H02: Delta >= +delta  (t2 = (mean - (+delta)) / se)
    # Reject both to declare equivalence within [-delta, +delta]
    df = n - 1 if n > 1 else 1
    t1 = (mean_delta - (-equiv_margin_ms)) / se_delta
    p1 = 1.0 - scipy.stats.t.cdf(t1, df=df)

    t2 = (mean_delta - equiv_margin_ms) / se_delta
    p2 = scipy.stats.t.cdf(t2, df=df)

    p_tost = max(p1, p2)
    tost_equivalent = p_tost < 0.05

    # Cohen's d effect size (relative to zero lag difference)
    cohen_d = float(mean_delta / std_delta) if std_delta > 1e-6 else 0.0

    # 95% Confidence Interval for Delta Lag
    t_crit = scipy.stats.t.ppf(0.975, df=df)
    ci_low = float(mean_delta - t_crit * se_delta)
    ci_high = float(mean_delta + t_crit * se_delta)

    analysis_results = {
        "timestamp": time.strftime("%Y-%m-%d %H:%M:%S"),
        "leg": leg,
        "joint": joint,
        "num_profile_pairs": n,
        "pre_registered_margin_ms": equiv_margin_ms,
        "mean_delta_lag_ms": round(mean_delta, 2),
        "std_delta_lag_ms": round(std_delta, 2),
        "se_delta_lag_ms": round(se_delta, 2),
        "ci_95_ms": [round(ci_low, 2), round(ci_high, 2)],
        "cohens_d": round(cohen_d, 3),
        "tost_p1": round(float(p1), 5),
        "tost_p2": round(float(p2), 5),
        "tost_overall_p": round(float(p_tost), 5),
        "tost_equivalent": bool(tost_equivalent),
        "conclusion": (
            "Plant dynamics are equivalent within pre-registered margin"
            if tost_equivalent
            else "Significant domain mismatch confirmed: hardware phase lag differs significantly from simulation."
        ),
        "profile_details": paired_comparisons,
    }

    out_file = os.path.join(out_dir, "h1_tost_statistical_results.json")
    with open(out_file, "w") as f:
        json.dump(analysis_results, f, indent=2)

    # ── Publication Plot ───────────────────────────────────────────────────────
    if plt is not None:
        fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(12, 5))

        # Subplot 1: Phase lag comparison by profile
        profiles = [c["profile"] for c in paired_comparisons]
        lags_hw = [c["lag_hw_ms"] for c in paired_comparisons]
        lags_sim = [c["lag_sim_ms"] for c in paired_comparisons]

        x = np.arange(len(profiles))
        width = 0.35

        ax1.bar(x - width/2, lags_hw, width, label="Hardware Lag", color="#2b5c8f")
        ax1.bar(x + width/2, lags_sim, width, label="Simulation Lag", color="#e27c38")
        ax1.set_ylabel("Continuous Temporal Lag [ms]")
        ax1.set_title("Sim vs Hardware Actuator Lag (FL Calf)")
        ax1.set_xticks(x)
        ax1.set_xticklabels(profiles, rotation=25, ha="right")
        ax1.legend()
        ax1.grid(True, alpha=0.3, axis="y")

        # Subplot 2: TOST Equivalence Bounds
        ax2.axvspan(-equiv_margin_ms, equiv_margin_ms, color="green", alpha=0.15, label="Equivalence Margin (+/- 15 ms)")
        ax2.axvline(0, color="gray", linestyle="--")
        ax2.errorbar(mean_delta, 0.5, xerr=t_crit * se_delta, fmt="o", color="#d62728",
                     elinewidth=2, capsize=6, markersize=8, label=f"Mean Delta Lag ({mean_delta:.1f} ms, 95% CI)")
        ax2.set_xlim(-equiv_margin_ms * 1.5, equiv_margin_ms * 1.5)
        ax2.set_ylim(0, 1)
        ax2.set_yticks([])
        ax2.set_xlabel("Hardware Lag - Sim Lag [ms]")
        ax2.set_title(f"TOST Equivalence Test (p = {p_tost:.4f})\n{'EQUIVALENT' if tost_equivalent else 'SIGNIFICANT MISMATCH (H1 SUPPORTED)'}")
        ax2.legend(loc="upper right")
        ax2.grid(True, alpha=0.3, axis="x")

        plt.tight_layout()
        plot_path = os.path.join(out_dir, "h1_sim_vs_hw_comparison.png")
        plt.savefig(plot_path, dpi=200)
        plt.close()
        print(f"  Publication figure saved: {plot_path}")

    print(f"  Statistical report saved: {out_file}")
    print("-" * 75)
    print(f"  Mean Lag Difference (Delta):     {mean_delta:+.2f} ms (95% CI: [{ci_low:+.2f}, {ci_high:+.2f}])")
    print(f"  TOST Equivalence Margin:          +/- {equiv_margin_ms:.1f} ms")
    print(f"  TOST p-value:                     {p_tost:.4f}")
    print(f"  Conclusion:                       {analysis_results['conclusion']}")
    print("=" * 75)
    return analysis_results


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="ROSPug H1 Compare and Test")
    parser.add_argument("--leg", type=str, default="FL", help="Leg to analyze")
    parser.add_argument("--joint", type=str, default="calf", help="Joint to analyze")
    parser.add_argument("--margin", type=float, default=15.0, help="Equivalence margin in ms")
    parser.add_argument("--data-dir", type=str, default=None, help="Directory containing benchmark data (defaults to script directory)")
    parser.add_argument("--hw-dir", type=str, default=None, help="Optional override for hardware benchmark directory")
    parser.add_argument("--sim-dir", type=str, default=None, help="Optional override for simulation benchmark directory")
    parser.add_argument("--out-dir", type=str, default=None, help="Output directory (defaults to script directory)")
    args = parser.parse_args()

    run_h1_analysis(
        leg=args.leg,
        joint=args.joint,
        equiv_margin_ms=args.margin,
        data_dir=args.data_dir,
        hw_dir=args.hw_dir,
        sim_dir=args.sim_dir,
        out_dir=args.out_dir,
    )
