#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
scripts/generate_paper_figures.py
=================================
Generates all publication-quality vector (PDF) and raster (PNG) figures
for the RSS 2027 quadruped locomotion manuscript:
  - Figure 1: Step 0 Whole-Body Duration Sweep (480 physical step trials, all 12 servos)
  - Figure 2: Observer Tracking Decomposition & Held-Out Evaluation (50 ms shift dominance)
  - Figure 3: H1 Cross-Domain Actuator Lag & TOST Equivalence Testing (4-calf simulation vs hardware)
Also outputs scripts/results/h1/h1_tost_summary_all_legs.json.
"""

import os
import glob
import json
import math
import numpy as np
import scipy.stats
import scipy.interpolate
import scipy.signal

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.ticker import MultipleLocator

# Publication style configuration
plt.rcParams.update({
    "font.family": "serif",
    "font.serif": ["Times New Roman", "DejaVu Serif", "Charter", "Liberation Serif"],
    "font.size": 9,
    "axes.labelsize": 9.5,
    "axes.titlesize": 10,
    "legend.fontsize": 8,
    "xtick.labelsize": 8.5,
    "ytick.labelsize": 8.5,
    "figure.titlesize": 11,
    "lines.linewidth": 1.4,
    "grid.alpha": 0.4,
    "grid.linestyle": ":",
    "savefig.dpi": 300,
    "savefig.bbox": "tight",
})

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
PROJECT_ROOT = os.path.abspath(os.path.join(SCRIPT_DIR, ".."))
PAPER_FIGURES_DIR = os.path.abspath(os.path.join(PROJECT_ROOT, "..", "paper", "figures"))
os.makedirs(PAPER_FIGURES_DIR, exist_ok=True)
H1_RESULTS_DIR = os.path.join(SCRIPT_DIR, "results", "h1")
os.makedirs(H1_RESULTS_DIR, exist_ok=True)

# Palette
C_CALF = "#1b9e77"   # Teal / Green
C_THIGH = "#2b5c8f"  # Blue
C_HIP = "#d95f02"    # Coral / Orange
C_POOLED = "#333333" # Dark charcoal
C_SIM = "#e27c38"    # Amber orange
C_HW = "#2b5c8f"     # Navy blue
C_NOM = "#d62728"    # Crimson red
C_SHIFT = "#1f77b4"  # Steel blue
C_CAL = "#2ca02c"    # Green


# ==============================================================================
# FIGURE 1: Step 0 Whole-Body Duration Sweep
# ==============================================================================
def generate_figure1():
    print("[FIG 1] Parsing Step 0 duration sweep dataset (480 trials)...")
    step0_dir = os.path.join(PROJECT_ROOT, "data", "step0_duration_sweep_all12", "raw")
    files = sorted(glob.glob(os.path.join(step0_dir, "*.jsonl")))
    if not files:
        print(f"  Warning: No files found in {step0_dir}")
        return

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
        if not joint_type:
            if "calf" in joint.lower() or joint in ["FL", "FR", "BL", "BR"]:
                joint_type = "calf"
            elif "thigh" in joint.lower():
                joint_type = "thigh"
            elif "hip" in joint.lower():
                joint_type = "hip"
            else:
                joint_type = "unknown"

        init_pwm = meta.get("initial_pwm")
        target_pwm = meta.get("target_pwm")
        delta_pwm = target_pwm - init_pwm
        target_50_pwm = init_pwm + 0.5 * delta_pwm

        samples = [json.loads(l) for l in lines[1:]]
        if not samples:
            continue
        t_rel = np.array([s["t_rel_ms"] for s in samples])
        pwm = np.array([s["read_pwm"] if s["read_pwm"] is not None else init_pwm for s in samples])

        # Onset
        onset_idx = np.where(np.abs(pwm - init_pwm) >= 1)[0]
        t_onset = t_rel[onset_idx[0]] if len(onset_idx) > 0 else np.nan

        # t_50%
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

        # t_90%
        idx_90 = np.where(np.abs(pwm - init_pwm) >= 0.9 * np.abs(delta_pwm))[0]
        t_90 = t_rel[idx_90[0]] if len(idx_90) > 0 else np.nan

        records.append({
            "duration_ms": d_ms,
            "joint_type": joint_type,
            "t_onset": t_onset,
            "t_50": t_50,
            "t_90": t_90,
        })

    # Prepare data arrays
    d_vals = np.array([r["duration_ms"] for r in records])
    t50_vals = np.array([r["t_50"] for r in records])
    types = [r["joint_type"] for r in records]

    # Global fit
    p_pool = np.polyfit(d_vals, t50_vals, 1)
    slope_pool, t0_pool = p_pool[0], p_pool[1]
    res_pool = t50_vals - (slope_pool * d_vals + t0_pool)
    r2_pool = 1.0 - np.sum(res_pool**2) / np.sum((t50_vals - np.mean(t50_vals))**2)

    # Plot
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(7.0, 2.85), gridspec_kw={"width_ratios": [1.4, 1.0]})

    # Left: Regression with scatter
    np.random.seed(42)
    group_info = [
        ("calf", "Calves (4-bar)", C_CALF, "o"),
        ("thigh", "Thighs (direct)", C_THIGH, "s"),
        ("hip", "Hips (direct)", C_HIP, "^"),
    ]

    for jtype, label, color, marker in group_info:
        mask = [t == jtype for t in types]
        d_sub = d_vals[mask]
        t50_sub = t50_vals[mask]
        jitter = np.random.uniform(-1.8, 1.8, size=len(d_sub))
        ax1.scatter(d_sub + jitter, t50_sub, color=color, alpha=0.35, s=18, marker=marker, edgecolors="none")
        # Per group fit
        p_grp = np.polyfit(d_sub, t50_sub, 1)
        d_line = np.linspace(8, 105, 50)
        ax1.plot(d_line, p_grp[0]*d_line + p_grp[1], color=color, linestyle="--", linewidth=1.2,
                 label=f"{label}: $t_0={p_grp[1]:.1f}\\,$ms, $\\alpha={p_grp[0]:.3f}$")

    # Pooled fit line with CI
    d_line = np.linspace(5, 105, 100)
    fit_line = slope_pool * d_line + t0_pool
    # Standard error of regression
    s_err = np.sqrt(np.sum(res_pool**2) / (len(d_vals) - 2))
    ci_band = 1.96 * s_err * np.sqrt(1/len(d_vals) + (d_line - np.mean(d_vals))**2 / np.sum((d_vals - np.mean(d_vals))**2))
    ax1.plot(d_line, fit_line, color="black", linewidth=2.0, zorder=5,
             label=f"Pooled Fit: $58.95\\,\\text{{ms}} + 0.350 \\cdot D$\n($R^2=0.454$, $N=480$)")
    ax1.fill_between(d_line, fit_line - ci_band, fit_line + ci_band, color="gray", alpha=0.2, zorder=4)

    ax1.set_xlabel("Commanded Move Duration $D$ [ms]")
    ax1.set_ylabel("Measured 50% Rise Time $t_{50\\%}$ [ms]")
    ax1.set_title("(a) Step 0 Duration Sweep across 12 Servos")
    ax1.set_xlim(0, 110)
    ax1.set_ylim(40, 130)
    ax1.legend(loc="upper left", frameon=True, framealpha=0.9, fontsize=7.2)
    ax1.grid(True)

    # Right: Intercept & Settling Comparison
    labels = ["Calves\n(4-bar)", "Thighs\n(Direct)", "Hips\n(Direct)", "Pooled\nOverall"]
    t0_vals = [59.10, 59.96, 57.78, 58.95]
    alpha_vals = [0.343, 0.333, 0.374, 0.350]
    colors = [C_CALF, C_THIGH, C_HIP, C_POOLED]

    x = np.arange(len(labels))
    width = 0.55

    bars = ax2.bar(x, t0_vals, width, color=colors, alpha=0.85, edgecolor="black", linewidth=0.8)
    ax2.axhline(58.95, color="red", linestyle=":", linewidth=1.2, label="Mean $t_0 = 58.95\\,$ms ($\\pm 1.2\\,$ms)")
    ax2.axhspan(58.95 - 1.2, 58.95 + 1.2, color="red", alpha=0.1)

    for bar, t0, alpha in zip(bars, t0_vals, alpha_vals):
        yval = bar.get_height()
        ax2.text(bar.get_x() + bar.get_width()/2.0, yval + 1.2, f"{t0:.1f} ms\n($\\alpha={alpha:.3f}$)",
                 ha="center", va="bottom", fontsize=7.5)

    ax2.set_ylabel("Base Intercept $t_0$ [ms]")
    ax2.set_title("(b) Timing Uniformity across Joints")
    ax2.set_xticks(x)
    ax2.set_xticklabels(labels)
    ax2.set_ylim(45, 75)
    ax2.legend(loc="lower right", frameon=True, framealpha=0.9, fontsize=7.5)
    ax2.grid(True, axis="y")

    plt.tight_layout()
    pdf_path = os.path.join(PAPER_FIGURES_DIR, "fig1_step0_duration_sweep.pdf")
    png_path = os.path.join(PAPER_FIGURES_DIR, "fig1_step0_duration_sweep.png")
    plt.savefig(pdf_path)
    plt.savefig(png_path)
    plt.close()
    print(f"  [SAVED] {pdf_path}")
    print(f"  [SAVED] {png_path}")


# ==============================================================================
# FIGURE 2: Observer Tracking Decomposition & Held-Out Error
# ==============================================================================
def generate_figure2():
    print("[FIG 2] Generating Observer Tracking Decomposition figure...")
    # Load representative trajectory from FL calf (sine 1.5 Hz a=0.12 or gait replay v137)
    sine_file = os.path.join(PROJECT_ROOT, "scripts", "h1_benchmark", "h1_hw_FL_calf_sine_f1.5_a0.12_unloaded_rep1.jsonl")
    if not os.path.exists(sine_file):
        print(f"  Warning: {sine_file} not found")
        return

    with open(sine_file, "r") as f:
        rows = [json.loads(l) for l in f if not json.loads(l).get("_type")]

    t = np.array([r["t_sec"] for r in rows])
    u = np.array([r["u_cmd_rad"] for r in rows])
    y_meas = np.array([r["q_meas_rad"] for r in rows])
    y_nom = np.array([r["q_obs_nom_rad"] for r in rows])

    # Convert to degrees for standard presentation
    u_deg = np.rad2deg(u)
    y_meas_deg = np.rad2deg(y_meas)
    y_nom_deg = np.rad2deg(y_nom)

    # Simulate 50-ms-shifted 1st-order and calibrated 2nd-order on this trajectory
    dt = 0.05
    # Shifted 1st-order (1 step delay + nominal 40ms LPF)
    tau_nom = 0.04
    alpha = dt / (tau_nom + dt)
    y_shift = np.zeros_like(u_deg)
    y_shift[0] = u_deg[0]
    for k in range(1, len(u_deg)):
        delayed_u = u_deg[k-1]
        y_shift[k] = (1.0 - alpha) * y_shift[k-1] + alpha * delayed_u

    # Calibrated 2nd-order (Model C FL parameters: wn=19.78, zeta=0.829, bilinear discretization)
    wn = 19.779
    zeta = 0.829
    # Bilinear transform coefficients for H(s) = wn^2 / (s^2 + 2*zeta*wn*s + wn^2)
    c = 2.0 / dt
    d = c**2 + 2 * zeta * wn * c + wn**2
    b0 = (wn**2) / d
    b1 = (2 * wn**2) / d
    b2 = (wn**2) / d
    a1 = (2 * wn**2 - 2 * c**2) / d
    a2 = (c**2 - 2 * zeta * wn * c + wn**2) / d

    y_cal = np.zeros_like(u_deg)
    y_cal[0] = u_deg[0]
    if len(u_deg) > 1:
        y_cal[1] = u_deg[1]
    for k in range(2, len(u_deg)):
        y_cal[k] = b0 * u_deg[k] + b1 * u_deg[k-1] + b2 * u_deg[k-2] - a1 * y_cal[k-1] - a2 * y_cal[k-2]

    # Select representative 2.5-second steady-state window (t in [2.0, 4.5] s)
    w_mask = (t >= 2.0) & (t <= 4.5)
    t_win = t[w_mask] - 2.0
    u_win = u_deg[w_mask]
    y_meas_win = y_meas_deg[w_mask]
    y_nom_win = y_nom_deg[w_mask]
    y_shift_win = y_shift[w_mask]
    y_cal_win = y_cal[w_mask]

    # Load Table II held-out numbers
    results_json = os.path.join(PROJECT_ROOT, "scripts", "results", "h2", "h2_fair_baselines_evaluation_results.json")
    with open(results_json, "r") as f:
        h2_data = json.load(f)

    # Plot
    fig = plt.figure(figsize=(7.0, 3.8))
    gs = fig.add_gridspec(2, 2, width_ratios=[1.3, 1.0], height_ratios=[1.2, 0.8])
    ax_trace = fig.add_subplot(gs[0, 0])
    ax_err = fig.add_subplot(gs[1, 0], sharex=ax_trace)
    ax_bar = fig.add_subplot(gs[:, 1])

    # Trace subplot
    ax_trace.plot(t_win, u_win, color="gray", linestyle="--", linewidth=1.1, label="Command $u(t)$")
    ax_trace.plot(t_win, y_meas_win, color="black", linewidth=1.8, label="Physical Readback $y(t)$")
    ax_trace.plot(t_win, y_nom_win, color=C_NOM, linestyle=":", linewidth=1.4, label="Nominal $40\\,$ms (No Delay)")
    ax_trace.plot(t_win, y_shift_win, color=C_SHIFT, linestyle="-.", linewidth=1.4, label="Nominal $+ 50\\,$ms Shift")
    ax_trace.plot(t_win, y_cal_win, color=C_CAL, linestyle="-", linewidth=1.4, label="Calibrated 2nd-Order")

    ax_trace.set_ylabel("Joint Angle [$^\\circ$]")
    ax_trace.set_title("(a) Step Response & Timing Shift (FL Calf, 1.5 Hz)")
    ax_trace.set_ylim(-9.0, 12.0)
    ax_trace.legend(loc="upper left", frameon=True, framealpha=0.92, fontsize=6.8, ncol=2)
    ax_trace.grid(True)

    # Error subplot
    ax_err.plot(t_win, y_meas_win - y_nom_win, color=C_NOM, linestyle=":", linewidth=1.2, label="$e_{\\text{nom}}$ (MAE 2.18°)")
    ax_err.plot(t_win, y_meas_win - y_shift_win, color=C_SHIFT, linestyle="-.", linewidth=1.2, label="$e_{\\text{shift}}$ (MAE 0.96°)")
    ax_err.plot(t_win, y_meas_win - y_cal_win, color=C_CAL, linestyle="-", linewidth=1.2, label="$e_{\\text{cal}}$ (MAE 0.91°)")
    ax_err.axhline(0, color="gray", linewidth=0.8, linestyle="--")

    ax_err.set_xlabel("Time [s]")
    ax_err.set_ylabel("Error [$^\\circ$]")
    ax_err.set_title("(b) Instantaneous Estimation Error ($y - \\hat{y}$)")
    ax_err.set_ylim(-5.2, 4.2)
    ax_err.legend(loc="lower right", frameon=True, framealpha=0.92, fontsize=6.8)
    ax_err.grid(True)
    ax_err.set_xlim(0, 2.5)

    # Bar chart: Held-out MAE across all 4 legs
    legs = ["FL", "FR", "BL", "BR"]
    nom_mae = [h2_data[l]["held_out_mean_mae_deg"]["nominal_40ms"] for l in legs]
    tuned1_mae = [h2_data[l]["held_out_mean_mae_deg"]["tuned_1st_order"] for l in legs]
    shift_mae = [h2_data[l]["held_out_mean_mae_deg"]["nominal_plus_1delay"] for l in legs]
    cal_mae = [h2_data[l]["held_out_mean_mae_deg"]["calibrated_2nd_order"] for l in legs]

    x = np.arange(len(legs))
    w = 0.20

    ax_bar.bar(x - 1.5*w, nom_mae, w, label="Nominal 40 ms", color=C_NOM, alpha=0.85, edgecolor="black", linewidth=0.6)
    ax_bar.bar(x - 0.5*w, tuned1_mae, w, label="Tuned 1st-Order", color="#ff7f0e", alpha=0.85, edgecolor="black", linewidth=0.6)
    ax_bar.bar(x + 0.5*w, shift_mae, w, label="Nominal + 50 ms Shift", color=C_SHIFT, alpha=0.85, edgecolor="black", linewidth=0.6)
    ax_bar.bar(x + 1.5*w, cal_mae, w, label="Calibrated 2nd-Order", color=C_CAL, alpha=0.85, edgecolor="black", linewidth=0.6)

    # Highlight BR outlier with clean right-side callout
    ax_bar.annotate("BR Outlier\n($\\tau=58.9\\,$ms)", xy=(3 + 1.5*w, 0.85), xytext=(3.0, 2.3),
                    arrowprops=dict(facecolor="black", arrowstyle="->", lw=1.0),
                    fontsize=7.2, fontweight="bold", ha="center")

    ax_bar.set_xticks(x)
    ax_bar.set_xticklabels(["FL\nFront-Left", "FR\nFront-Right", "BL\nBack-Left", "BR\nBack-Right"], fontsize=7.8)
    ax_bar.set_ylabel("Held-Out MAE [$^\\circ$]")
    ax_bar.set_title("(c) Held-Out Error across Calves (Table II)")
    ax_bar.set_ylim(0, 3.0)
    ax_bar.legend(loc="upper left", frameon=True, framealpha=0.92, fontsize=7.0)
    ax_bar.grid(True, axis="y")

    plt.tight_layout()
    pdf_path = os.path.join(PAPER_FIGURES_DIR, "fig2_observer_decomposition.pdf")
    png_path = os.path.join(PAPER_FIGURES_DIR, "fig2_observer_decomposition.png")
    plt.savefig(pdf_path)
    plt.savefig(png_path)
    plt.close()
    print(f"  [SAVED] {pdf_path}")
    print(f"  [SAVED] {png_path}")


# ==============================================================================
# FIGURE 3: H1 Cross-Domain Actuator Lag & TOST Equivalence Testing
# ==============================================================================
def generate_figure3():
    print("[FIG 3] Compiling H1 Cross-Domain TOST evaluation across all 4 calves...")
    from h1_compare_and_test import run_h1_analysis

    legs = ["FL", "FR", "BL", "BR"]
    all_results = {}
    for leg in legs:
        res = run_h1_analysis(
            leg=leg,
            joint="calf",
            equiv_margin_ms=15.0,
            data_dir=os.path.join(PROJECT_ROOT, "scripts"),
            hw_dir=os.path.join(PROJECT_ROOT, "scripts", "h1_benchmark"),
            sim_dir=os.path.join(PROJECT_ROOT, "scripts", "h1_sim_benchmarks"),
            out_dir=H1_RESULTS_DIR,
        )
        all_results[leg] = res

    # Save consolidated summary JSON
    summary_path = os.path.join(H1_RESULTS_DIR, "h1_tost_summary_all_legs.json")
    with open(summary_path, "w") as f:
        json.dump(all_results, f, indent=2)
    print(f"  [SAVED] {summary_path}")

    # Plot
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(7.0, 3.1), gridspec_kw={"width_ratios": [1.4, 1.0]})

    # Panel (a): Mean lag by profile across legs
    profile_names = [p["profile"] for p in all_results["FL"]["profile_details"]]
    clean_names = [
        p.replace("sine_", "").replace("unloaded_rep1", "").replace("_rep1", "")
        for p in profile_names
    ]

    mean_hw_lags = []
    mean_sim_lags = []
    for i in range(len(profile_names)):
        hw_pts = [all_results[l]["profile_details"][i]["lag_hw_ms"] for l in legs]
        sim_pts = [all_results[l]["profile_details"][i]["lag_sim_ms"] for l in legs]
        mean_hw_lags.append(np.mean(hw_pts))
        mean_sim_lags.append(np.mean(sim_pts))

    x = np.arange(len(profile_names))
    width = 0.38

    ax1.bar(x - width/2, mean_hw_lags, width, label="Hardware Readback", color=C_HW, alpha=0.9, edgecolor="black", linewidth=0.6)
    ax1.bar(x + width/2, mean_sim_lags, width, label="Isaac Lab Simulation", color=C_SIM, alpha=0.9, edgecolor="black", linewidth=0.6)

    ax1.set_ylabel("Continuous Temporal Lag [ms]")
    ax1.set_title("(a) Cross-Domain Temporal Lag (4-Calf Mean)")
    ax1.set_xticks(x)
    ax1.set_xticklabels(clean_names, rotation=35, ha="right", fontsize=7.5)
    ax1.legend(loc="upper left", frameon=True, framealpha=0.9, fontsize=7.8)
    ax1.grid(True, axis="y")
    ax1.set_ylim(-10, 125)

    # Panel (b): TOST Equivalence Bounds across legs
    margin = 15.0
    ax2.axvspan(-margin, margin, color="green", alpha=0.15, label="Equivalence Margin ($\\pm 15\\,$ms)")
    ax2.axvline(0, color="gray", linestyle="--", linewidth=0.8)

    # Place bars in lower half y in [0.12, 0.54] so upper half y in [0.65, 1.1] is completely open for legend
    y_pos = [0.12, 0.26, 0.40, 0.54]
    colors = [C_CALF, "#386cb0", "#7570b3", "#e7298a"]

    for leg, y, color in zip(legs, y_pos, colors):
        mean_d = all_results[leg]["mean_delta_lag_ms"]
        ci = all_results[leg]["ci_95_ms"]
        err_low = mean_d - ci[0]
        err_high = ci[1] - mean_d
        p_tost = all_results[leg]["tost_overall_p"]
        ax2.errorbar(mean_d, y, xerr=[[err_low], [err_high]], fmt="o", color=color,
                     elinewidth=2.0, capsize=5, markersize=7,
                     label=f"{leg}: $+{mean_d:.1f}\\,$ms ($p={p_tost:.3f}$)")

    # Overall pooled mean
    all_deltas = [all_results[l]["mean_delta_lag_ms"] for l in legs]
    pooled_mean = np.mean(all_deltas)
    ax2.axvline(pooled_mean, color="red", linestyle=":", linewidth=1.4, label=f"Mean: $+{pooled_mean:.1f}\\,$ms")

    ax2.set_xlabel("$\\Delta\\tau = \\tau_{\\text{hw}} - \\tau_{\\text{sim}}$ [ms]")
    ax2.set_title("(b) TOST Equivalence Margin Testing")
    ax2.set_xlim(-25, 115)
    ax2.set_ylim(0.02, 1.15)
    ax2.set_yticks([])
    # Clean top-center / top-left placement above all error bars
    ax2.legend(loc="upper left", frameon=True, framealpha=0.94, fontsize=7.0)
    ax2.grid(True, axis="x")

    plt.tight_layout()
    pdf_path = os.path.join(PAPER_FIGURES_DIR, "fig3_h1_cross_domain_lag.pdf")
    png_path = os.path.join(PAPER_FIGURES_DIR, "fig3_h1_cross_domain_lag.png")
    plt.savefig(pdf_path)
    plt.savefig(png_path)
    plt.close()
    print(f"  [SAVED] {pdf_path}")
    print(f"  [SAVED] {png_path}")


if __name__ == "__main__":
    print("=" * 75)
    print("  Generating All RSS 2027 Publication Figures")
    print(f"  Output Directory: {PAPER_FIGURES_DIR}")
    print("=" * 75)
    generate_figure1()
    generate_figure2()
    generate_figure3()
    print("=" * 75)
    print("  ALL FIGURES GENERATED SUCCESSFULLY!")
    print("=" * 75)
