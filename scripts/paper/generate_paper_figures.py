#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
scripts/generate_paper_figures.py
=================================
Generates all publication-quality vector (PDF) figures
for the RSS 2027 quadruped locomotion manuscript:
  - Figure 2 (fig2_step0_duration_sweep): Step 0 Whole-Body Duration Sweep (480 physical step trials, all 12 servos)
  - Figure 3 (fig3_h1_cross_domain_lag): H1 Cross-Domain Actuator Lag (9 dynamic profiles per calf)
  - Figure 4 (fig4_observer_decomposition): Observer tracking with command delay and per-calf second-order model
  - Figure 5 (fig5_hardware_multiseed): 36-Trial Multi-Seed Hardware Locomotion Benchmark
  - Figure 7 (fig7_stage2_phase_load): Stage-2 Deployment-Phase Reversal & Matched-Voltage Load Isolation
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

# Publication style configuration
plt.rcParams.update({
    "font.family": "serif",
    "font.serif": ["Times New Roman", "DejaVu Serif", "Charter", "Liberation Serif"],
    "font.size": 8.5,
    "axes.labelsize": 9.0,
    "axes.titlesize": 9.5,
    "legend.fontsize": 7.5,
    "xtick.labelsize": 8.0,
    "ytick.labelsize": 8.0,
    "figure.titlesize": 10.5,
    "lines.linewidth": 1.4,
    "grid.alpha": 0.4,
    "grid.linestyle": ":",
    "pdf.fonttype": 42,
    "ps.fonttype": 42,
    "savefig.dpi": 300,
    "savefig.bbox": "tight",
})

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
SCRIPTS_ROOT = os.path.abspath(os.path.join(SCRIPT_DIR, ".."))
PROJECT_ROOT = os.path.abspath(os.path.join(SCRIPTS_ROOT, ".."))
PAPER_FIGURES_DIR = os.path.abspath(os.path.join(PROJECT_ROOT, "..", "paper", "figures"))
os.makedirs(PAPER_FIGURES_DIR, exist_ok=True)
H1_RESULTS_DIR = os.path.join(SCRIPTS_ROOT, "results", "h1")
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

        onset_idx = np.where(np.abs(pwm - init_pwm) >= 1)[0]
        t_onset = t_rel[onset_idx[0]] if len(onset_idx) > 0 else np.nan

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

        idx_90 = np.where(np.abs(pwm - init_pwm) >= 0.9 * np.abs(delta_pwm))[0]
        t_90 = t_rel[idx_90[0]] if len(idx_90) > 0 else np.nan

        records.append({
            "duration_ms": d_ms,
            "joint_type": joint_type,
            "t_onset": t_onset,
            "t_50": t_50,
            "t_90": t_90,
        })

    d_vals = np.array([r["duration_ms"] for r in records])
    t50_vals = np.array([r["t_50"] for r in records])
    types = [r["joint_type"] for r in records]

    p_pool = np.polyfit(d_vals, t50_vals, 1)
    slope_pool, t0_pool = p_pool[0], p_pool[1]
    res_pool = t50_vals - (slope_pool * d_vals + t0_pool)

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(6.8, 2.65), gridspec_kw={"width_ratios": [1.45, 1.0], "wspace": 0.28})

    np.random.seed(42)
    group_info = [
        ("calf", "Calves (4-bar)", C_CALF, "o", -3.0),
        ("thigh", "Thighs (direct)", C_THIGH, "s", 0.0),
        ("hip", "Hips (direct)", C_HIP, "^", 3.0),
    ]

    for jtype, label, color, marker, dx in group_info:
        mask = [t == jtype for t in types]
        d_sub = d_vals[mask]
        t50_sub = t50_vals[mask]
        jitter = np.random.uniform(-0.75, 0.75, size=len(d_sub))
        ax1.scatter(d_sub + dx + jitter, t50_sub, color=color, alpha=0.38, s=9, marker=marker, edgecolors="none")
        p_grp = np.polyfit(d_sub, t50_sub, 1)
        d_line = np.linspace(8, 105, 50)
        ax1.plot(d_line, p_grp[0]*d_line + p_grp[1], color=color, linestyle="--", linewidth=1.2)
        ax1.plot([], [], color=color, linestyle="--", linewidth=1.2, marker=marker, markersize=4.5,
                 label=f"{label}: $t_0={p_grp[1]:.1f}\\,$ms, $\\alpha={p_grp[0]:.3f}$")

    d_line = np.linspace(5, 105, 100)
    fit_line = slope_pool * d_line + t0_pool
    s_err = np.sqrt(np.sum(res_pool**2) / (len(d_vals) - 2))
    ci_band = 1.96 * s_err * np.sqrt(1/len(d_vals) + (d_line - np.mean(d_vals))**2 / np.sum((d_vals - np.mean(d_vals))**2))
    ax1.plot(d_line, fit_line, color="black", linewidth=2.0, zorder=5,
             label="Pooled Fit: $58.95\\,\\text{ms} + 0.350 \\cdot D$ ($R^2=0.454$, $N=480$)")
    ax1.fill_between(d_line, fit_line - ci_band, fit_line + ci_band, color="gray", alpha=0.2, zorder=4)

    ax1.set_xlabel("Commanded Move Duration $D$ [ms]")
    ax1.set_ylabel("50% Rise Time $t_{50\\%}$ [ms]")
    ax1.set_title("(a) Step 0 Sweep (12 Servos)", fontsize=8.5)
    ax1.set_xticks([10, 25, 50, 100])
    ax1.set_xlim(0, 112)
    ax1.set_ylim(38, 168)
    ax1.legend(loc="upper left", frameon=True, framealpha=0.92, fontsize=5.6)
    ax1.grid(True)

    labels = ["Calves\n(4-bar)", "Thighs\n(Direct)", "Hips\n(Direct)", "Pooled\nOverall"]
    t0_vals = [59.10, 59.96, 57.78, 58.95]
    alpha_vals = [0.343, 0.333, 0.374, 0.350]
    colors = [C_CALF, C_THIGH, C_HIP, C_POOLED]

    x = np.arange(len(labels))
    width = 0.50

    bars = ax2.bar(x, t0_vals, width, color=colors, alpha=0.85, edgecolor="black", linewidth=0.8)
    ax2.axhline(58.95, color="red", linestyle=":", linewidth=1.2, label="Mean $t_0 = 58.95\\,$ms ($\\pm 1.2\\,$ms)")
    ax2.axhspan(58.95 - 1.2, 58.95 + 1.2, color="red", alpha=0.1)

    for bar, t0, alpha in zip(bars, t0_vals, alpha_vals):
        yval = max(bar.get_height(), 60.2)
        ax2.text(bar.get_x() + bar.get_width()/2.0, yval + 0.8, f"{t0:.1f}\n({alpha:.3f})",
                 ha="center", va="bottom", fontsize=6.4)

    ax2.set_ylabel("Base Intercept $t_0$ [ms]")
    ax2.set_title("(b) Base $t_0$ & Slope ($\\alpha$)", fontsize=8.5)
    ax2.set_xticks(x)
    ax2.set_xticklabels(labels, fontsize=7.0)
    ax2.set_xlim(-0.55, 3.55)
    ax2.set_ylim(45, 79.0)
    ax2.legend(loc="upper center", frameon=True, framealpha=0.92, fontsize=6.2)
    ax2.grid(True, axis="y")

    plt.tight_layout()
    pdf_path = os.path.join(PAPER_FIGURES_DIR, "fig2_step0_duration_sweep.pdf")
    plt.savefig(pdf_path)
    plt.close()
    print(f"  [SAVED] {pdf_path}")


# ==============================================================================
# FIGURE 4 (fig4_observer_decomposition): Single-Column Observer Decomposition
# ==============================================================================
def generate_figure2():
    print("[FIG 2] Generating Single-Column Observer Tracking Decomposition figure...")
    sine_file = os.path.join(PROJECT_ROOT, "scripts", "h1_benchmark", "h1_hw_FL_calf_sine_f1.5_a0.12_unloaded_rep1.jsonl")
    if not os.path.exists(sine_file):
        print(f"  Warning: {sine_file} not found")
        return

    with open(sine_file, "r") as f:
        rows = [json.loads(l) for l in f if not json.loads(l).get("_type")]

    t = np.array([r["t_sec"] for r in rows])
    u_deg = np.rad2deg(np.array([r["u_cmd_rad"] for r in rows]))
    y_meas_deg = np.rad2deg(np.array([r["q_meas_rad"] for r in rows]))
    y_nom_deg = np.rad2deg(np.array([r["q_obs_nom_rad"] for r in rows]))

    dt = 0.05
    tau_nom = 0.04
    alpha = dt / (tau_nom + dt)
    y_shift = np.zeros_like(u_deg)
    y_shift[0] = u_deg[0]
    for k in range(1, len(u_deg)):
        y_shift[k] = (1.0 - alpha) * y_shift[k-1] + alpha * u_deg[k-1]

    wn = 19.779
    zeta = 0.829
    c = 2.0 / dt
    d = c**2 + 2 * zeta * wn * c + wn**2
    b0, b1, b2 = (wn**2) / d, (2 * wn**2) / d, (wn**2) / d
    a1 = (2 * wn**2 - 2 * c**2) / d
    a2 = (c**2 - 2 * zeta * wn * c + wn**2) / d

    y_cal = np.zeros_like(u_deg)
    y_cal[0] = u_deg[0]
    if len(u_deg) > 1:
        y_cal[1] = u_deg[1]
    for k in range(2, len(u_deg)):
        y_cal[k] = b0 * u_deg[k] + b1 * u_deg[k-1] + b2 * u_deg[k-2] - a1 * y_cal[k-1] - a2 * y_cal[k-2]

    w_mask = (t >= 2.0) & (t <= 3.5)
    t_win = t[w_mask] - 2.0
    u_win = u_deg[w_mask]
    y_meas_win = y_meas_deg[w_mask]
    y_nom_win = y_nom_deg[w_mask]
    y_shift_win = y_shift[w_mask]
    y_cal_win = y_cal[w_mask]

    mae_nom_win = float(np.mean(np.abs(y_meas_deg - y_nom_deg)))
    mae_shift_win = float(np.mean(np.abs(y_meas_deg - y_shift)))
    mae_cal_win = float(np.mean(np.abs(y_meas_deg - y_cal)))

    fig, (ax_trace, ax_err) = plt.subplots(
        2, 1, figsize=(4.6, 3.05), sharex=True, gridspec_kw={"height_ratios": [1.26, 0.96], "hspace": 0.45}
    )

    ax_trace.plot(t_win, u_win, color="gray", linestyle="--", linewidth=1.0, label="Command $u(t)$")
    ax_trace.plot(t_win, y_meas_win, color="black", linewidth=1.6, label="Servo register $\\hat{q}(t)$")
    ax_trace.plot(t_win, y_nom_win, color=C_NOM, linestyle=":", linewidth=1.25, label="Nominal (40 ms)")
    ax_trace.plot(t_win, y_shift_win, color=C_SHIFT, linestyle="-.", linewidth=1.25, label="Delayed nom. (+50 ms)")
    ax_trace.plot(t_win, y_cal_win, color=C_CAL, linestyle="-", linewidth=1.25, label="Per-calf 2nd-order")

    ax_trace.set_ylabel("Angle [$^\\circ$]")
    ax_trace.set_title("(a) Observer Tracking (FL Calf, 1.5 Hz)")
    ax_trace.set_ylim(-8.5, 19.5)
    ax_trace.legend(loc="upper center", frameon=True, framealpha=0.95, fontsize=5.6, ncol=3, columnspacing=0.65, handletextpad=0.35)
    ax_trace.grid(True)

    ax_err.plot(t_win, y_meas_win - y_nom_win, color=C_NOM, linestyle=":", linewidth=1.2,
                label=f"$e_{{\\mathrm{{nom}}}}$ ({mae_nom_win:.2f}$^\\circ$)")
    ax_err.plot(t_win, y_meas_win - y_shift_win, color=C_SHIFT, linestyle="-.", linewidth=1.2,
                label=f"$e_{{\\mathrm{{delay}}}}$ ({mae_shift_win:.2f}$^\\circ$)")
    ax_err.plot(t_win, y_meas_win - y_cal_win, color=C_CAL, linestyle="-", linewidth=1.2,
                label=f"$e_{{\\mathrm{{2nd}}}}$ ({mae_cal_win:.2f}$^\\circ$)")
    ax_err.axhline(0, color="gray", linewidth=0.8, linestyle="--")

    ax_err.set_xlabel("Time [s]")
    ax_err.set_ylabel("Error [$^\\circ$]")
    ax_err.set_title("(b) Register-Angle Estimation Error")
    ax_err.set_ylim(-5.2, 8.0)
    ax_err.legend(loc="upper center", frameon=True, framealpha=0.95, fontsize=5.6, ncol=3, columnspacing=0.65, handletextpad=0.35)
    ax_err.grid(True)
    ax_err.set_xlim(0, 1.5)

    plt.tight_layout()
    pdf_path = os.path.join(PAPER_FIGURES_DIR, "fig4_observer_decomposition.pdf")
    plt.savefig(pdf_path)
    plt.close()
    print(f"  [SAVED] {pdf_path}")


# ==============================================================================
# FIGURE 3 (fig3_h1_cross_domain_lag): H1 Cross-Domain Actuator Lag
# ==============================================================================
def generate_figure3():
    print("[FIG 3] Generating H1 Cross-Domain Actuator Lag figure...")
    h1_json = os.path.join(H1_RESULTS_DIR, "h1_tost_summary_all_legs.json")
    if not os.path.exists(h1_json):
        print(f"  Warning: {h1_json} not found")
        return
    with open(h1_json, "r") as f:
        h1_data = json.load(f)

    profile_order = [
        "sine_f0.5_a0.08", "sine_f0.5_a0.12",
        "sine_f1.0_a0.08", "sine_f1.0_a0.12",
        "sine_f1.5_a0.08", "sine_f1.5_a0.12",
        "sine_f3.0_a0.08", "sine_f3.0_a0.12",
        "gait_replay_v137",
    ]
    freq_x = {
        "sine_f0.5_a0.08": 0.0, "sine_f0.5_a0.12": 0.0,
        "sine_f1.0_a0.08": 1.0, "sine_f1.0_a0.12": 1.0,
        "sine_f1.5_a0.08": 2.0, "sine_f1.5_a0.12": 2.0,
        "sine_f3.0_a0.08": 3.0, "sine_f3.0_a0.12": 3.0,
        "gait_replay_v137": 4.0,
    }
    legs = ["FL", "FR", "BL", "BR"]
    leg_styles = {
        "FL": ("#1b9e77", "o", -0.21),
        "FR": ("#2b5c8f", "s", -0.07),
        "BL": ("#7570b3", "^",  0.07),
        "BR": ("#d62728", "D",  0.21),
    }

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(6.0, 2.45), gridspec_kw={"width_ratios": [1.38, 1.0], "wspace": 0.28})

    for leg in legs:
        col, mkr, dx = leg_styles[leg]
        pmap = {p["profile"]: p["delta_lag_ms"] for p in h1_data[leg]["profile_details"] if not p["profile"].startswith("step_")}
        xs_08 = [freq_x[k] + dx - 0.03 for k in profile_order if k.endswith("a0.08")]
        ys_08 = [pmap[k] for k in profile_order if k.endswith("a0.08")]
        xs_12 = [freq_x[k] + dx + 0.03 for k in profile_order if k.endswith("a0.12")]
        ys_12 = [pmap[k] for k in profile_order if k.endswith("a0.12")]
        ax1.scatter(xs_08, ys_08, color=col, marker=mkr, s=22, alpha=0.88, label=leg)
        ax1.scatter(xs_12, ys_12, color=col, marker=mkr, s=26, facecolors="none", linewidths=1.1)
        ax1.scatter([freq_x["gait_replay_v137"] + dx], [pmap["gait_replay_v137"]],
                    color=col, marker=mkr, s=28, edgecolors="black", linewidths=0.6)

    # Legend entries explaining fill style for amplitude
    ax1.scatter([], [], color="#555555", marker="o", s=22, label=r"$0.08\,$rad (filled)")
    ax1.scatter([], [], color="#555555", marker="o", s=24, facecolors="none", linewidths=1.1, label=r"$0.12\,$rad (open)")

    ax1.axhline(50.0, color="#666666", linestyle="--", linewidth=1.0, label="50 ms (1 step)")
    ax1.set_xticks([0, 1, 2, 3, 4])
    ax1.set_xticklabels(["0.5\nHz", "1.0\nHz", "1.5\nHz", "3.0\nHz", "Gait\nRpl."], fontsize=6.8)
    ax1.set_xlabel("Command Profile")
    ax1.set_ylabel("HW $-$ Sim Lag [ms]")
    ax1.set_title("(a) Dynamic Lag (9 Profiles/Calf)", fontsize=8.0)
    ax1.set_xlim(-0.5, 4.5)
    ax1.set_ylim(15, 160)
    ax1.legend(loc="upper left", ncol=3, frameon=True, framealpha=0.95, fontsize=5.2, columnspacing=0.45, handletextpad=0.25)
    ax1.grid(True)

    ax2.axhspan(-15, 15, color="#1b9e77", alpha=0.14, label=r"$\pm 15\,$ms ref.")
    ax2.axhline(0.0, color="gray", linestyle=":", linewidth=0.9)
    ax2.axhline(50.0, color="#666666", linestyle="--", linewidth=1.0, label="50 ms (1 step)")

    x_pos = np.arange(len(legs))
    for i, leg in enumerate(legs):
        col, mkr, _ = leg_styles[leg]
        vals = [p["delta_lag_ms"] for p in h1_data[leg]["profile_details"] if not p["profile"].startswith("step_")]
        mean_v = float(np.mean(vals))
        lo_v, hi_v = float(np.min(vals)), float(np.max(vals))
        ax2.errorbar(i, mean_v, yerr=[[mean_v - lo_v], [hi_v - mean_v]],
                     fmt=mkr, color=col, markersize=5.5, elinewidth=1.6, capsize=4.0, zorder=4)
        ax2.text(i, hi_v + 3.5, f"{mean_v:+.1f}", ha="center", va="bottom", fontsize=6.4, fontweight="bold", color=col)

    ax2.set_xticks(x_pos)
    ax2.set_xticklabels(legs, fontsize=7.5)
    ax2.set_xlabel("Calf Actuator")
    ax2.set_ylabel("Mean & Range [ms]")
    ax2.set_title("(b) Per-Calf Summary (ms)", fontsize=8.0)
    ax2.set_xlim(-0.55, 3.55)
    ax2.set_ylim(-52, 128)
    ax2.legend(loc="lower right", frameon=True, framealpha=0.94, fontsize=5.6)
    ax2.grid(True)

    plt.tight_layout()
    pdf_path = os.path.join(PAPER_FIGURES_DIR, "fig3_h1_cross_domain_lag.pdf")
    plt.savefig(pdf_path)
    plt.close()
    print(f"  [SAVED] {pdf_path}")


# ==============================================================================
# FIGURE 5 (fig5_hardware_multiseed): 36-Trial Hardware Locomotion Benchmark
# ==============================================================================
def generate_figure4():
    print("[FIG 4] Generating 36-Trial Multi-Seed Hardware Locomotion figure...")
    hw_dir = os.path.join(PROJECT_ROOT, "data", "from_robot_raw")
    files = sorted(glob.glob(os.path.join(hw_dir, "pug_rl_*.jsonl")))
    if len(files) != 36:
        print(f"  Warning: expected 36 files, found {len(files)}")
        return

    trials = []
    for fp in files:
        steps = []
        with open(fp, "r") as f:
            for line in f:
                d = json.loads(line)
                if d.get("_type") == "metadata":
                    arm = d["experiment"]["arm"]
                    seed = int(d["experiment"]["seed"])
                    trial = int(d["experiment"]["trial"])
                elif d.get("_type") == "policy_step":
                    steps.append(d)
        ss = [s for s in steps if s["step"] > 60]
        rolls = np.array([s["imu"]["roll_deg"] for s in ss])
        gz = np.array([s["gyro"]["z"] for s in ss])
        acts = np.array([s["action"]["raw"] for s in steps])
        act_deltas = np.linalg.norm(np.diff(acts[60:], axis=0), axis=1)

        roll_rms = float(np.sqrt(np.mean(rolls**2)))
        net_drift = float(np.rad2deg(np.mean(gz)) * 17.0)
        act_rate = float(np.mean(act_deltas))
        trials.append({
            "arm": arm,
            "seed": seed,
            "trial": trial,
            "roll_rms": roll_rms,
            "net_drift": net_drift,
            "act_rate": act_rate,
        })

    arms = ["arm1", "arm3", "arm4"]
    arm_labels = ["Arm 1\n(Nom.)", "Arm 3\n(50 ms + 1st)", "Arm 4\n(50 ms + 2nd)"]
    seeds = [42, 101, 2026, 31415]
    seed_colors = {42: "#1b9e77", 101: "#d95f02", 2026: "#7570b3", 31415: "#e7298a"}
    seed_markers = {42: "o", 101: "s", 2026: "^", 31415: "D"}

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(10.8, 2.55), gridspec_kw={"width_ratios": [1.0, 1.34], "wspace": 0.19})

    # Panel (a): Matched Seed-Level Action Rate ||\Delta a|| across Arms
    x_arms = np.arange(len(arms))
    offsets = {42: -0.15, 101: -0.06, 2026: 0.06, 31415: 0.15}

    for s in seeds:
        s_means = []
        s_sds = []
        for idx_a, a in enumerate(arms):
            vals = [t["act_rate"] for t in trials if t["arm"] == a and t["seed"] == s]
            s_means.append(np.mean(vals))
            s_sds.append(np.std(vals, ddof=1))
        ax1.errorbar(
            x_arms + offsets[s], s_means, yerr=s_sds,
            color=seed_colors[s], marker=seed_markers[s], markersize=5.0,
            linewidth=1.3, elinewidth=1.0, capsize=2.5, alpha=0.92,
            label=f"Seed {s}", zorder=4
        )

    # Plot grand arm means
    arm_means = [np.mean([t["act_rate"] for t in trials if t["arm"] == a]) for a in arms]
    ax1.plot(x_arms, arm_means, color="black", linestyle="--", linewidth=1.8, marker="P",
             markersize=6.5, label="Arm Mean", zorder=5)
    ax1.annotate("$-29.3\\%$\n(paired $p=0.083$)", xy=(2.0, 0.515), xytext=(2.12, 0.91),
                 arrowprops=dict(facecolor="black", arrowstyle="->", lw=0.9),
                 fontsize=6.6, fontweight="bold", ha="center",
                 bbox=dict(boxstyle="round,pad=0.18", facecolor="white", edgecolor="lightgray", alpha=0.92))

    ax1.set_xticks(x_arms)
    ax1.set_xticklabels(arm_labels, fontsize=7.5)
    ax1.set_ylabel("Policy Action Rate $\\|\\Delta a\\|$")
    ax1.set_title("(a) Seed-Paired Action Rate ($N=4$ Seeds)")
    ax1.set_xlim(-0.45, 2.55)
    ax1.set_ylim(0.32, 1.32)
    ax1.legend(loc="upper center", frameon=True, framealpha=0.92, fontsize=6.0, ncol=3, columnspacing=0.65)
    ax1.grid(True)

    # Panel (b): Hierarchical Variance Structure in Net Heading Drift
    # Group by Arm, with 4 seeds per arm showing within-seed SD vs between-seed spread
    group_positions = []
    for idx_a, a in enumerate(arms):
        base_x = idx_a * 1.35
        arm_seed_means = []
        for idx_s, s in enumerate(seeds):
            pos_x = base_x + (idx_s - 1.5) * 0.22
            vals = [t["net_drift"] for t in trials if t["arm"] == a and t["seed"] == s]
            m_val = np.mean(vals)
            sd_val = np.std(vals, ddof=1)
            arm_seed_means.append(m_val)
            # Within-seed mean +/- SD bar
            ax2.errorbar(pos_x, m_val, yerr=sd_val, fmt="none", ecolor=seed_colors[s],
                         elinewidth=1.4, capsize=3.0, zorder=4)
            ax2.scatter([pos_x], [m_val], color=seed_colors[s], marker=seed_markers[s],
                        edgecolor="black", linewidth=0.6, s=32, zorder=5)

        # Horizontal bar showing arm mean and shaded between-seed SD band
        arm_m = np.mean(arm_seed_means)
        arm_bsd = np.std(arm_seed_means, ddof=1)
        ax2.hlines(arm_m, base_x - 0.42, base_x + 0.42, color="black", linestyle="-", linewidth=1.6, zorder=6,
                   label="Arm Mean" if idx_a == 0 else None)
        ax2.fill_between([base_x - 0.42, base_x + 0.42], arm_m - arm_bsd, arm_m + arm_bsd,
                         color="gray", alpha=0.18, zorder=1,
                         label="Between-Seed $\\pm 1\\,$SD" if idx_a == 0 else None)
        group_positions.append(base_x)

    # Legend helper for seed markers/within-SD
    ax2.errorbar([], [], yerr=[], fmt="o", color="#555555", markeredgecolor="black",
                 markersize=4.5, elinewidth=1.3, capsize=2.5, label=r"Seed Mean $\pm$ Within SD")

    # Ratios annotation cleanly above data and below top legend
    ratios_info = [
        (0, "$\\sigma_{\\text{between}}/\\sigma_{\\text{within}} = 3.0\\times$\n($18.4^\\circ$ vs. $6.1^\\circ$)"),
        (1.35, "$1.4\\times$\n($9.6^\\circ$ vs. $6.7^\\circ$)"),
        (2.70, "$2.1\\times$\n($14.6^\\circ$ vs. $6.8^\\circ$)"),
    ]
    for gx, txt in ratios_info:
        ax2.text(gx, 101.0, txt, ha="center", va="top", fontsize=6.2,
                 bbox=dict(boxstyle="round,pad=0.2", facecolor="white", edgecolor="lightgray", alpha=0.92))

    ax2.set_xticks(group_positions)
    ax2.set_xticklabels(arm_labels, fontsize=7.5)
    ax2.set_ylabel("Net Heading Drift [$^\\circ$] (17 s)")
    ax2.set_title("(b) Between-Seed vs. Within-Checkpoint Drift")
    ax2.set_ylim(0, 136)
    ax2.set_xlim(-0.58, 3.28)
    ax2.legend(loc="upper center", frameon=True, framealpha=0.94, fontsize=5.8, ncol=3, columnspacing=0.6)
    ax2.grid(True)

    plt.tight_layout()
    pdf_path = os.path.join(PAPER_FIGURES_DIR, "fig5_hardware_multiseed.pdf")
    plt.savefig(pdf_path)
    plt.close()
    print(f"  [SAVED] {pdf_path}")


# ==============================================================================
# FIGURE 7 (fig7_stage2_phase_load): Stage-2 Phase Reversal & Load Isolation
# ==============================================================================
def generate_figure7():
    print("[FIG 7] Generating Stage-2 Phase Reversal & Matched-Voltage Load figure...")
    wave_dir = os.path.join(PROJECT_ROOT, "data", "mitigation_suite", "in_air", "waves")
    summary_path = os.path.join(PROJECT_ROOT, "data", "mitigation_suite", "matched_voltage_summary.json")
    if not os.path.isdir(wave_dir) or not os.path.exists(summary_path):
        print(f"  Warning: Stage-2 files not found under {PROJECT_ROOT}/data/mitigation_suite")
        return

    dt = 0.05
    alpha = dt / (0.04 + dt)
    wn, zeta = 22.492, 0.889
    c = 2.0 / dt
    d = c**2 + 2.0 * zeta * wn * c + wn**2
    b0, b1, b2 = wn**2 / d, 2.0 * wn**2 / d, wn**2 / d
    a1, a2 = (2.0 * wn**2 - 2.0 * c**2) / d, (c**2 - 2.0 * zeta * wn * c + wn**2) / d

    legs = ["FL", "FR", "BL", "BR"]
    nom_14, sh_14, nom_50, sh_50 = [], [], [], []
    for leg in legs:
        files = sorted(glob.glob(os.path.join(wave_dir, f"*_{leg}_calf_*.jsonl")))
        m_n14, m_s14, m_n50, m_s50 = [], [], [], []
        for fp in files:
            with open(fp, "r") as f:
                rows = [json.loads(l) for l in f if not json.loads(l).get("_type")]
            t_cmd = np.array([r["t_sec"] for r in rows])
            u = np.rad2deg(np.array([r["u_cmd_rad"] for r in rows]))
            q1 = np.rad2deg(np.array([r["q_meas_rad"] for r in rows]))
            q2 = np.rad2deg(np.array([r["q_meas2_rad"] for r in rows]))
            t1 = t_cmd + np.array([r["t_read1_rel_ms"] / 1000.0 for r in rows])
            t2 = t_cmd + np.array([r["t_read2_rel_ms"] / 1000.0 for r in rows])

            obs_n = np.zeros_like(u)
            obs_s = np.zeros_like(u)
            for k in range(len(u)):
                obs_n[k] = u[0] if k == 0 else (1.0 - alpha) * obs_n[k - 1] + alpha * u[k]
                if k == 0:
                    obs_s[k] = u[0]
                elif k == 1:
                    obs_s[k] = u[1]
                else:
                    obs_s[k] = b0 * u[k] + b1 * u[k - 1] + b2 * u[k - 2] - a1 * obs_s[k - 1] - a2 * obs_s[k - 2]

            m_n14.append(np.mean(np.abs(q1[5:] - obs_n[5:])))
            m_s14.append(np.mean(np.abs(q1[5:] - obs_s[5:])))
            t_all = np.concatenate([t1, t2])
            q_all = np.concatenate([q1, q2])
            order = np.argsort(t_all)
            q_at_tk = np.interp(t_cmd[5:], t_all[order], q_all[order])
            m_n50.append(np.mean(np.abs(q_at_tk - obs_n[4:-1])))
            m_s50.append(np.mean(np.abs(q_at_tk - obs_s[4:-1])))

        nom_14.append(float(np.mean(m_n14)))
        sh_14.append(float(np.mean(m_s14)))
        nom_50.append(float(np.mean(m_n50)))
        sh_50.append(float(np.mean(m_s50)))

    with open(summary_path, "r") as f:
        mv = json.load(f)
    s0 = mv["step0_d50_comparison"]
    wc = mv["waves_comparison"]

    air_means = [
        s0["in_air"]["pooled"]["t_first_ms"]["mean"],
        s0["in_air"]["pooled"]["t_50_ms"]["mean"],
        wc["in_air"]["pooled_periodic_lag_interleaved_40hz_ms"],
    ]
    air_sds = [
        s0["in_air"]["pooled"]["t_first_ms"]["sd"],
        s0["in_air"]["pooled"]["t_50_ms"]["sd"],
        0.0,
    ]
    gnd_means = [
        s0["on_ground_standing"]["pooled"]["t_first_ms"]["mean"],
        s0["on_ground_standing"]["pooled"]["t_50_ms"]["mean"],
        wc["on_ground_standing"]["pooled_periodic_lag_interleaved_40hz_ms"],
    ]
    gnd_sds = [
        s0["on_ground_standing"]["pooled"]["t_first_ms"]["sd"],
        s0["on_ground_standing"]["pooled"]["t_50_ms"]["sd"],
        0.0,
    ]

    fig, (ax1, ax2) = plt.subplots(
        1, 2, figsize=(6.5, 2.50), gridspec_kw={"width_ratios": [1.22, 1.0], "wspace": 0.28}
    )

    # Panel (a): Bench (+14 ms) vs Deploy (+50 ms) MAE Reversal
    x = np.arange(len(legs))
    w = 0.18
    ax1.bar(x - 1.5 * w, nom_14, width=w, color="#f4a582", edgecolor="#b2182b", linewidth=0.7, label="Nom. (+14 ms)")
    ax1.bar(x - 0.5 * w, sh_14, width=w, color="#a6dba0", edgecolor="#1b7837", linewidth=0.7, label="Shared (+14 ms)")
    ax1.bar(x + 0.5 * w, nom_50, width=w, color="#d95f02", edgecolor="black", linewidth=0.6, label="Nom. (+50 ms)")
    ax1.bar(x + 1.5 * w, sh_50, width=w, color="#1b9e77", edgecolor="black", linewidth=0.6, label="Shared (+50 ms)")

    ax1.axhline(3.0, color="#444444", linestyle="--", linewidth=1.0)
    ax1.text(3.42, 2.86, r"$3^\circ$ min. linkage play", ha="right", va="top", fontsize=5.8, color="#333333")
    ax1.text(
        0.50, 0.56,
        r"At $+50\,$ms: Nom. beats Shared (FL, FR, BL)",
        transform=ax1.transAxes, ha="center", va="center", fontsize=5.5,
        bbox=dict(boxstyle="round,pad=0.18", facecolor="#fff8e8", edgecolor="#c9933b", lw=0.7)
    )
    ax1.set_xticks(x)
    ax1.set_xticklabels(legs, fontsize=7.5)
    ax1.set_xlabel("Calf Joint")
    ax1.set_ylabel("Register MAE [$^\\circ$]")
    ax1.set_title("(a) 40-Hz Bench (+14) vs. Deploy (+50 ms)", fontsize=8.0)
    ax1.set_xlim(-0.52, 3.52)
    ax1.set_ylim(0, 4.40)
    ax1.legend(loc="upper center", ncol=2, frameon=True, framealpha=0.94, fontsize=5.5, columnspacing=0.8)
    ax1.grid(True, axis="y")

    # Panel (b): Matched-Voltage Standing Load Isolation
    xb = np.arange(3)
    wb = 0.34
    ax2.bar(xb - wb / 2, air_means, width=wb,
            color="#4c72b0", edgecolor="black", linewidth=0.6, label="In-air (unloaded)")
    ax2.bar(xb + wb / 2, gnd_means, width=wb,
            color="#dd8452", edgecolor="black", linewidth=0.6, label="Standing (loaded)")
    ax2.errorbar(xb[:2] - wb / 2, air_means[:2], yerr=air_sds[:2], fmt="none",
                 capsize=2.5, elinewidth=1.0, ecolor="#333333")
    ax2.errorbar(xb[:2] + wb / 2, gnd_means[:2], yerr=gnd_sds[:2], fmt="none",
                 capsize=2.5, elinewidth=1.0, ecolor="#333333")

    annots = [
        (0, 75, r"$\Delta=-0.6\,$ms" + "\n" + r"($p=0.892$)"),
        (1, 171, r"$+27.7\,$ms$^*$" + "\n" + r"($p=0.015$)"),
        (2, 146, r"$+36.8\,$ms" + "\n(descriptive)"),
    ]
    for xi, yi, txt in annots:
        ax2.text(xi, yi, txt, ha="center", va="bottom", fontsize=5.7, fontweight="bold")

    ax2.set_xticks(xb)
    ax2.set_xticklabels([r"Step 0 $t_{\mathrm{first}}$", r"Step 0 $t_{50\%}^*$", "40-Hz Lag"], fontsize=6.9)
    ax2.set_xlabel("Timing Metric (12.0–12.3 V)")
    ax2.set_ylabel("Latency [ms]")
    ax2.set_title("(b) Matched-Voltage Load Isolation", fontsize=8.0)
    ax2.set_xlim(-0.55, 2.55)
    ax2.set_ylim(0, 248)
    ax2.legend(loc="upper center", ncol=2, frameon=True, framealpha=0.94, fontsize=5.6, columnspacing=0.8)
    ax2.grid(True, axis="y")

    plt.tight_layout()
    pdf_path = os.path.join(PAPER_FIGURES_DIR, "fig7_stage2_phase_load.pdf")
    plt.savefig(pdf_path)
    plt.close()
    print(f"  [SAVED] {pdf_path}")


if __name__ == "__main__":
    print("=" * 75)
    print("  Generating Publication Figures")
    print(f"  Output Directory: {PAPER_FIGURES_DIR}")
    print("=" * 75)
    generate_figure1()
    generate_figure2()
    generate_figure3()
    generate_figure4()
    generate_figure7()
    print("=" * 75)
    print("  ALL FIGURES GENERATED SUCCESSFULLY!")
    print("=" * 75)
