#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
scripts/audit_paper_telemetry.py
================================
Re-audits the 36-trial hardware locomotion dataset (data/from_robot_raw/)
and generates:
  1. scripts/results/paper_telemetry_audit.json
  2. ../paper/figures/fig0_system_architecture.pdf
  3. ../paper/figures/fig5_actuator_bottleneck_fk.pdf
"""

import glob
import json
import math
import os
import numpy as np
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import matplotlib.patches as patches

plt.rcParams.update(
    {
        "font.family": "serif",
        "font.serif": ["Times New Roman", "DejaVu Serif", "Charter", "Liberation Serif"],
        "font.size": 8.0,
        "axes.labelsize": 8.5,
        "axes.titlesize": 9.0,
        "legend.fontsize": 6.8,
        "xtick.labelsize": 7.5,
        "ytick.labelsize": 7.5,
        "lines.linewidth": 1.3,
        "grid.alpha": 0.35,
        "grid.linestyle": ":",
        "pdf.fonttype": 42,
        "ps.fonttype": 42,
        "savefig.dpi": 300,
        "savefig.bbox": "tight",
    }
)

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
SCRIPTS_ROOT = os.path.abspath(os.path.join(SCRIPT_DIR, ".."))
PROJECT_ROOT = os.path.abspath(os.path.join(SCRIPTS_ROOT, ".."))
RAW_DIR = os.path.join(PROJECT_ROOT, "data", "from_robot_raw")
RESULTS_DIR = os.path.join(SCRIPTS_ROOT, "results")
PAPER_FIG_DIR = os.path.abspath(os.path.join(PROJECT_ROOT, "..", "paper", "figures"))
os.makedirs(RESULTS_DIR, exist_ok=True)
os.makedirs(PAPER_FIG_DIR, exist_ok=True)

# URDF link geometry: thigh length 0.0830m (rf_calf origin), distal foot tip 0.0945m (rospug_env.py)
L_THIGH = 0.0830
L_CALF = 0.0945
THIGH_ZERO = -math.pi / 4.0      # -45 deg in sagittal plane (x forward, z up)
CALF_REL_ZERO = -math.pi / 2.0   # -90 deg relative to thigh at neutral

CALF_PWM_BOUNDS = {
    3: ("FR", 340, 505),
    6: ("FL", 495, 660),
    9: ("BR", 470, 505),
    12: ("BL", 495, 530),
}

# Servo mapping for the 36-trial dataset (neutral stance verified in step[10]: thighs 300/700, calves 500)
LEG_SERVOS = {
    "lf": {"thigh_sid": "5", "calf_sid": "6", "thigh_neutral": 700.0, "thigh_sign": -1.0, "calf_label": "FL"},
    "lb": {"thigh_sid": "11", "calf_sid": "12", "thigh_neutral": 700.0, "thigh_sign": -1.0, "calf_label": "BL"},
    "rf": {"thigh_sid": "2", "calf_sid": "3", "thigh_neutral": 300.0, "thigh_sign": 1.0, "calf_label": "FR"},
    "rb": {"thigh_sid": "8", "calf_sid": "9", "thigh_neutral": 300.0, "thigh_sign": 1.0, "calf_label": "BR"},
}
RAD_TO_PWM = 1000.0 / math.radians(240.0)


def calf_pwm_to_rad(pwm: float, leg: str) -> float:
    """Calibrated per-leg cubic polynomial PWM -> physical calf angle (rad), matching pug_rl_node.py."""
    if leg == "FL":
        deg = (7.368486e-07) * pwm**3 + (-1.127833e-03) * pwm**2 + (3.029763e-01) * pwm + 118.9957
        # Note sign: higher PWM lifts FL (positive hardware-semantic flexion)
        deg0 = (7.368486e-07) * 500.0**3 + (-1.127833e-03) * 500.0**2 + (3.029763e-01) * 500.0 + 118.9957
        return math.radians(deg - deg0)
    elif leg == "FR":
        deg = (-5.544683e-07) * pwm**3 + (9.050995e-04) * pwm**2 + (-2.057977e-01) * pwm + 26.58375
        deg0 = (-5.544683e-07) * 500.0**3 + (9.050995e-04) * 500.0**2 + (-2.057977e-01) * 500.0 + 26.58375
        # Lower PWM lifts FR (deg decreases as PWM lowers? Let's return extension-aligned relative rad)
        return math.radians(-(deg - deg0))
    elif leg == "BR":
        deg = (-1.111111e-07) * pwm**3 + (7.857143e-06) * pwm**2 + (3.415552e-01) * pwm - 76.87577
        deg0 = (-1.111111e-07) * 500.0**3 + (7.857143e-06) * 500.0**2 + (3.415552e-01) * 500.0 - 76.87577
        return math.radians(-(deg - deg0))
    elif leg == "BL":
        deg = (-2.402947e-06) * pwm**3 + (3.438906e-03) * pwm**2 + (-1.882959e00) * pwm + 464.5145
        deg0 = (-2.402947e-06) * 500.0**3 + (3.438906e-03) * 500.0**2 + (-1.882959e00) * 500.0 + 464.5145
        return math.radians(deg - deg0)
    return 0.0


def planar_fk_xz(thigh_rad: np.ndarray, calf_flex_rad: np.ndarray) -> tuple:
    """
    Sagittal 2-link planar FK relative to thigh pivot (meters).
    +thigh_rad swings thigh forward (CCW toward 0).
    +calf_flex_rad flexes knee / folds calf backward-upward, lifting foot z upward.
    """
    theta1 = THIGH_ZERO + thigh_rad
    theta2 = theta1 + CALF_REL_ZERO - calf_flex_rad
    x = L_THIGH * np.cos(theta1) + L_CALF * np.cos(theta2)
    z = L_THIGH * np.sin(theta1) + L_CALF * np.sin(theta2)
    return x, z


def run_telemetry_audit():
    files = sorted(glob.glob(os.path.join(RAW_DIR, "*.jsonl")))
    assert len(files) == 36, f"Expected 36 files, found {len(files)}"

    arms = ["arm1", "arm3", "arm4"]
    summary = {"arms": {}, "fk_phase_loops": {}}

    n_bins = 25
    phase_edges = np.linspace(0.0, 2.0 * math.pi, n_bins + 1)

    for arm in arms:
        arm_files = [f for f in files if f"_{arm}_" in os.path.basename(f)]
        v_starts, v_ends = [], []
        act_rates, mean_dpwm_all = [], []
        mean_dpwm_calves, mean_dpwm_thighs, mean_dpwm_hips = [], [], []
        clamp_fracs = {sid: [] for sid in CALF_PWM_BOUNDS}
        micro_le1_fracs = {sid: [] for sid in CALF_PWM_BOUNDS}
        micro_ge15_fracs = {sid: [] for sid in CALF_PWM_BOUNDS}

        legs = ["lf", "lb", "rf", "rb"]
        clearance_pre = {leg: [] for leg in legs}
        clearance_post = {leg: [] for leg in legs}
        obs_vs_post_mae_deg = {leg: [] for leg in legs}

        bin_x_pre = {leg: np.zeros(n_bins) for leg in legs}
        bin_z_pre = {leg: np.zeros(n_bins) for leg in legs}
        bin_x_post = {leg: np.zeros(n_bins) for leg in legs}
        bin_z_post = {leg: np.zeros(n_bins) for leg in legs}
        bin_cnt = {leg: np.zeros(n_bins) for leg in legs}

        for f in arm_files:
            with open(f) as fh:
                objs = [json.loads(line) for line in fh]
            meta = objs[0]
            end = objs[-1]
            v_starts.append(meta["battery_voltage_mv_start"] / 1000.0)
            v_ends.append(end["battery_voltage_mv_end"] / 1000.0)

            steps = [o for o in objs if "step" in o][60:400]
            acts = np.array([s["action"]["raw"] for s in steps], dtype=float)
            act_rates.append(float(np.mean(np.linalg.norm(np.diff(acts, axis=0), axis=1))))

            pwms = np.array([[s["pwm_cmd"][str(sid)] for sid in range(1, 13)] for s in steps], dtype=float)
            dpwms = np.abs(np.diff(pwms, axis=0))
            mean_dpwm_all.append(float(np.mean(dpwms)))
            mean_dpwm_calves.append(float(np.mean(dpwms[:, [2, 5, 8, 11]])))
            mean_dpwm_thighs.append(float(np.mean(dpwms[:, [1, 4, 7, 10]])))
            mean_dpwm_hips.append(float(np.mean(dpwms[:, [0, 3, 6, 9]])))

            for sid in CALF_PWM_BOUNDS:
                _, lo, hi = CALF_PWM_BOUNDS[sid]
                col = sid - 1
                clamp_fracs[sid].append(float(np.mean((pwms[:, col] <= lo) | (pwms[:, col] >= hi))))
                micro_le1_fracs[sid].append(float(np.mean(dpwms[:, col] <= 1.0)))
                micro_ge15_fracs[sid].append(float(np.mean(dpwms[:, col] >= 15.0)))

            for leg in legs:
                info = LEG_SERVOS[leg]
                c_label = info["calf_label"]

                th_pre = np.array([s["joints"][f"{leg}_thigh"]["cmd_hw"] for s in steps], dtype=float)
                ca_pre = np.array([s["joints"][f"{leg}_calf"]["cmd_hw"] for s in steps], dtype=float)
                # Verified directly against raw logs: joints[j]['pos'] shares cmd_hw sign in all 36 files
                ca_obs = np.array([s["joints"][f"{leg}_calf"]["pos"] for s in steps], dtype=float)

                # Post-clamp PWM -> joint rad
                th_pwm = np.array([s["pwm_cmd"][info["thigh_sid"]] for s in steps], dtype=float)
                ca_pwm = np.array([s["pwm_cmd"][info["calf_sid"]] for s in steps], dtype=float)
                th_post = (th_pwm - info["thigh_neutral"]) * info["thigh_sign"] / RAD_TO_PWM
                ca_post = np.array([abs(calf_pwm_to_rad(p, c_label)) * (1.0 if (
                    (c_label in ("FL", "BL") and p >= 500) or (c_label in ("FR", "BR") and p <= 500)
                ) else -1.0) for p in ca_pwm], dtype=float)

                obs_vs_post_mae_deg[leg].append(float(np.mean(np.abs(np.degrees(ca_obs - ca_post)))))

                x_pre, z_pre = planar_fk_xz(th_pre, ca_pre)
                x_post, z_post = planar_fk_xz(th_post, ca_post)

                clearance_pre[leg].append(float(np.max(z_pre) - np.min(z_pre)) * 100.0)
                clearance_post[leg].append(float(np.max(z_post) - np.min(z_post)) * 100.0)

                phi = np.mod([s["cpg"]["phase_angle_rad_per_leg"][leg] for s in steps], 2.0 * math.pi)
                b_idx = np.clip(np.digitize(phi, phase_edges) - 1, 0, n_bins - 1)
                for b in range(n_bins):
                    m = b_idx == b
                    if np.any(m):
                        bin_x_pre[leg][b] += np.sum(x_pre[m])
                        bin_z_pre[leg][b] += np.sum(z_pre[m])
                        bin_x_post[leg][b] += np.sum(x_post[m])
                        bin_z_post[leg][b] += np.sum(z_post[m])
                        bin_cnt[leg][b] += np.sum(m)

        summary["arms"][arm] = {
            "n_trials": len(arm_files),
            "v_start_mean": round(float(np.mean(v_starts)), 3),
            "v_start_sd": round(float(np.std(v_starts, ddof=1)), 3),
            "v_end_mean": round(float(np.mean(v_ends)), 3),
            "v_end_sd": round(float(np.std(v_ends, ddof=1)), 3),
            "action_rate_raw_mean": round(float(np.mean(act_rates)), 3),
            "action_rate_raw_sd": round(float(np.std(act_rates, ddof=1)), 3),
            "dpwm_all12_mean": round(float(np.mean(mean_dpwm_all)), 3),
            "dpwm_all12_sd": round(float(np.std(mean_dpwm_all, ddof=1)), 3),
            "dpwm_calves_mean": round(float(np.mean(mean_dpwm_calves)), 3),
            "dpwm_thighs_mean": round(float(np.mean(mean_dpwm_thighs)), 3),
            "dpwm_hips_mean": round(float(np.mean(mean_dpwm_hips)), 3),
            "calf_clamp_pct": {
                CALF_PWM_BOUNDS[sid][0]: round(float(np.mean(clamp_fracs[sid])) * 100.0, 1)
                for sid in CALF_PWM_BOUNDS
            },
            "calf_le1pwm_pct": {
                CALF_PWM_BOUNDS[sid][0]: round(float(np.mean(micro_le1_fracs[sid])) * 100.0, 1)
                for sid in CALF_PWM_BOUNDS
            },
            "calf_ge15pwm_pct": {
                CALF_PWM_BOUNDS[sid][0]: round(float(np.mean(micro_ge15_fracs[sid])) * 100.0, 1)
                for sid in CALF_PWM_BOUNDS
            },
            "obs_vs_postclamp_mae_deg": {
                LEG_SERVOS[leg]["calf_label"]: round(float(np.mean(obs_vs_post_mae_deg[leg])), 2)
                for leg in legs
            },
            "fk_z_excursion_preclamp_cm": {
                LEG_SERVOS[leg]["calf_label"]: round(float(np.mean(clearance_pre[leg])), 2)
                for leg in legs
            },
            "fk_z_excursion_postclamp_cm": {
                LEG_SERVOS[leg]["calf_label"]: round(float(np.mean(clearance_post[leg])), 2)
                for leg in legs
            },
        }
        summary["fk_phase_loops"][arm] = {
            LEG_SERVOS[leg]["calf_label"]: {
                "x_pre_cm": (bin_x_pre[leg] / np.maximum(bin_cnt[leg], 1) * 100.0).round(3).tolist(),
                "z_pre_cm": (bin_z_pre[leg] / np.maximum(bin_cnt[leg], 1) * 100.0).round(3).tolist(),
                "x_post_cm": (bin_x_post[leg] / np.maximum(bin_cnt[leg], 1) * 100.0).round(3).tolist(),
                "z_post_cm": (bin_z_post[leg] / np.maximum(bin_cnt[leg], 1) * 100.0).round(3).tolist(),
            }
            for leg in legs
        }

    out_json = os.path.join(RESULTS_DIR, "paper_telemetry_audit.json")
    with open(out_json, "w") as fh:
        json.dump(summary, fh, indent=2)
    print(json.dumps(summary["arms"], indent=2))
    return summary


def make_system_architecture_figure():
    """Generate clean Fig 0 / Page-1 System Architecture & Signal-Path Diagram."""
    fig, ax = plt.subplots(figsize=(10.6, 2.28))
    ax.set_xlim(0, 12.2)
    ax.set_ylim(0.12, 3.72)
    ax.axis("off")

    def box(x, y, w, h, title, body, fc="#f4f7fb", ec="#2b5c8f", title_color="#1b3a5c"):
        rect = patches.FancyBboxPatch(
            (x, y), w, h, boxstyle="round,pad=0.05,rounding_size=0.09",
            facecolor=fc, edgecolor=ec, linewidth=1.15
        )
        ax.add_patch(rect)
        ax.text(x + w / 2, y + h - 0.13, title, ha="center", va="top",
                fontsize=7.3, fontweight="bold", color=title_color)
        ax.text(x + w / 2, y + h / 2 - 0.14, body, ha="center", va="center",
                fontsize=6.2, color="#222222", linespacing=1.24)

    box(0.15, 2.20, 2.45, 1.38,
        "Jetson Nano (20 Hz)",
        "ONNX PPO + Hopf CPG\n" + r"(16-dim PMTG $\rightarrow$ 12 cmds)" + "\nFour-bar cubic LUTs\nCalf clamps (57\u201386% pinned)",
        fc="#eef4fa", ec="#2b5c8f")

    box(3.30, 2.20, 2.35, 1.38,
        "STM32 + Serial Bus",
        "500 kbps Jetson UART\n115.2 kbps servo bus\n" + r"Step-0 base $t_0 = 58.95\,$ms" + "\n(Readback off in walking)",
        fc="#fff5eb", ec="#d95f02", title_color="#9a3f00")

    box(6.35, 2.20, 2.50, 1.38,
        "HTS-30HS Servo",
        r"Internal pot reg. $\hat{q}(t)$" + "\n50-ms shift + ~39 ms lag\nBR outlier: 58.9 ms lag\nPoll RTT: 20.1 ms/servo",
        fc="#fef0f0", ec="#c0392b", title_color="#8e2018")

    box(9.55, 2.20, 2.50, 1.38,
        "4-Bar Calf Linkage",
        "True link angle $q(t)$\n" + r"$3^\circ$–$5^\circ$ sweep separation" + "\n(Test 13 clinometer)\nWalking $q(t)$ unmeasured",
        fc="#f3f0fa", ec="#6c4ba6", title_color="#482c7a")

    box(3.15, 0.25, 4.65, 1.25,
        r"Software Observer ($\tilde{q}(t),\,\dot{\tilde{q}}(t)$)",
        r"Replaces slow 12-joint polling ($241\,\mathrm{ms} > 50\,\mathrm{ms}$)" + "\n" +
        r"1st-order nominal ($40\,\mathrm{ms}$) vs. H2 calibrated 2nd-order" + "\n" +
        r"Discrete bilinear IIR $\rightarrow$ obs[12:36] (60-dim state)",
        fc="#eef9f1", ec="#1b9e77", title_color="#11664d")

    box(8.35, 0.25, 3.70, 1.25,
        "Onboard IMU + Runway Eval",
        r"~200 Hz IMU thread (roll/pitch/$\omega_z$)" + "\n" +
        "Loop work: 6.17\u20136.30 ms @ 20 Hz\n" +
        r"No external mocap / no ground $v_x$",
        fc="#f5f5f5", ec="#555555", title_color="#222222")

    kw_arrow = dict(arrowstyle="-|>", mutation_scale=10, linewidth=1.2, color="#333333")
    ax.annotate("", xy=(3.24, 2.89), xytext=(2.66, 2.89), arrowprops=kw_arrow)
    ax.text(2.95, 3.01, "$u(t)$", ha="center", va="bottom", fontsize=7.0, fontweight="bold")

    ax.annotate("", xy=(6.29, 2.89), xytext=(5.71, 2.89), arrowprops=kw_arrow)
    ax.text(6.00, 3.01, "PWM", ha="center", va="bottom", fontsize=6.6)

    ax.annotate("", xy=(9.49, 2.89), xytext=(8.91, 2.89), arrowprops=kw_arrow)
    ax.text(9.20, 3.01, r"$\hat{q}(t)$", ha="center", va="bottom", fontsize=7.0, fontweight="bold")

    ax.annotate("", xy=(3.09, 1.05), xytext=(1.60, 2.14),
                arrowprops=dict(arrowstyle="-|>", mutation_scale=10, linewidth=1.15,
                                color="#1b9e77", connectionstyle="angle,angleA=-90,angleB=180,rad=6"))
    ax.text(2.35, 1.15, "$u[k]$ history", ha="center", va="bottom", fontsize=6.8, color="#11664d", fontweight="bold")

    ax.annotate("", xy=(0.80, 2.14), xytext=(3.09, 0.62),
                arrowprops=dict(arrowstyle="-|>", mutation_scale=10, linewidth=1.15,
                                color="#1b9e77", connectionstyle="angle,angleA=180,angleB=90,rad=6"))
    ax.text(1.94, 0.44, r"obs[12:36] state est.", ha="center", va="top", fontsize=6.6, color="#11664d")

    ax.annotate("", xy=(7.55, 2.14), xytext=(6.60, 1.56),
                arrowprops=dict(arrowstyle="<|-", mutation_scale=9, linewidth=1.0,
                                linestyle="--", color="#c0392b"))
    ax.text(7.52, 1.80, "Bench readback only\n(disabled in walking)", ha="left", va="center",
            fontsize=6.0, color="#8e2018")

    ax.annotate("", xy=(7.86, 0.87), xytext=(8.29, 0.87),
                arrowprops=dict(arrowstyle="-|>", mutation_scale=9, linewidth=1.05, color="#555555"))

    out_pdf = os.path.join(PAPER_FIG_DIR, "fig0_system_architecture.pdf")
    out_png = os.path.join(PAPER_FIG_DIR, "fig0_system_architecture.png")
    fig.savefig(out_pdf)
    fig.savefig(out_png)
    plt.close(fig)
    print(f"Saved {out_pdf}")


def make_bottleneck_and_fk_figure(summary):
    """Generate Fig 5: Policy-vs-PWM Bottleneck & 2-Link Planar FK Foot Loops."""
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(10.8, 1.94), gridspec_kw={"width_ratios": [1.05, 1.20], "wspace": 0.19})

    legs = ["FR", "FL", "BR", "BL"]
    clamp_arm4 = [summary["arms"]["arm4"]["calf_clamp_pct"][l] for l in legs]
    clamp_arm3 = [summary["arms"]["arm3"]["calf_clamp_pct"][l] for l in legs]
    le1_arm4 = [summary["arms"]["arm4"]["calf_le1pwm_pct"][l] for l in legs]

    x = np.arange(len(legs))
    w = 0.27
    ax1.bar(x - w, clamp_arm3, width=w, color="#4c72b0", label="Pinned @ clamp (Arm 3)")
    ax1.bar(x, clamp_arm4, width=w, color="#1b9e77", label="Pinned @ clamp (Arm 4)")
    ax1.bar(x + w, le1_arm4, width=w, color="#d95f02", label=r"$|\Delta\mathrm{PWM}| \leq 1$ (Arm 4)")

    for i in range(len(legs)):
        ax1.text(x[i], clamp_arm4[i] + 1.8, f"{clamp_arm4[i]:.1f}%", ha="center", va="bottom", fontsize=6.4)
    ax1.set_xticks(x)
    ax1.set_xticklabels(["FR\n[340, 505]", "FL\n[495, 660]", "BR\n[470, 505]", "BL\n[495, 530]"])
    ax1.set_ylim(0, 146)
    ax1.set_ylabel("Active Walking Steps (%)")
    ax1.set_title(r"(a) Calf Clamp Pinning & $|\Delta\mathrm{PWM}| \leq 1$ Plateaus (36 Trials)")
    ax1.grid(axis="y")
    ax1.legend(loc="upper left", ncol=2, frameon=True, framealpha=0.95, fontsize=5.8)
    ax1.text(
        0.50, 0.76,
        r"Policy $\|\Delta a\|$: $-29.3\%$  vs.  Post-clamp $|\Delta\mathrm{PWM}|$: $-1.1\%$",
        transform=ax1.transAxes, ha="center", va="center", fontsize=6.1,
        bbox=dict(boxstyle="round,pad=0.22", facecolor="#fff8e8", edgecolor="#c9933b", lw=0.8)
    )

    fk4 = summary["fk_phase_loops"]["arm4"]
    for leg, col, label_prefix in [("FL", "#1b9e77", "FL (front)"), ("BR", "#c0392b", "BR (rear)")]:
        xp = np.array(fk4[leg]["x_pre_cm"])
        zp = np.array(fk4[leg]["z_pre_cm"])
        xo = np.array(fk4[leg]["x_post_cm"])
        zo = np.array(fk4[leg]["z_post_cm"])
        xp, zp = np.append(xp, xp[0]), np.append(zp, zp[0])
        xo, zo = np.append(xo, xo[0]), np.append(zo, zo[0])
        ax2.plot(xp, zp, color=col, linestyle="--", linewidth=1.1, alpha=0.85, label=f"{label_prefix} pre-clamp cmd")
        ax2.plot(xo, zo, color=col, linestyle="-", linewidth=1.6, label=f"{label_prefix} post-clamp PWM")

    ax2.set_xlabel("Sagittal Foot Position $x$ [cm]")
    ax2.set_ylabel("Vertical Foot Position $z$ [cm]")
    ax2.set_ylim(-14.40, -9.60)
    ax2.set_title("(b) Calibration-Based FK Loops: Pre- vs. Post-Clamp (Arm 4)")
    ax2.grid(True)
    ax2.legend(loc="upper right", frameon=True, framealpha=0.95, fontsize=5.9)
    ax2.text(
        0.03, 0.04,
        "Static-branch FK BR $z$-exc.: loop $2.51\\rightarrow1.22\\,$cm (mean $2.54\\rightarrow1.28\\,$cm)",
        transform=ax2.transAxes, ha="left", va="bottom", fontsize=5.6,
        bbox=dict(boxstyle="round,pad=0.22", facecolor="white", edgecolor="#c0392b", alpha=0.94, lw=0.7)
    )

    plt.tight_layout()
    out_pdf = os.path.join(PAPER_FIG_DIR, "fig5_actuator_bottleneck_fk.pdf")
    out_png = os.path.join(PAPER_FIG_DIR, "fig5_actuator_bottleneck_fk.png")
    fig.savefig(out_pdf)
    fig.savefig(out_png)
    plt.close(fig)
    print(f"Saved {out_pdf}")


if __name__ == "__main__":
    summary = run_telemetry_audit()
    make_system_architecture_figure()
    make_bottleneck_and_fk_figure(summary)
