#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
scripts/analyze_runway_abba.py
==============================
Analyzes the 8 counterbalanced ABBA runway trials (Arm 3 vs Arm 4 across 4 seeds)
using the exact steady-state window (steps 61..400), FK excursion, post-clamp
observer tracking MAE, |dPWM|, and paired statistical tests from audit_paper_telemetry.py.
"""

import glob
import json
import math
import os
import sys

import numpy as np
import scipy.stats

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
SCRIPTS_ROOT = os.path.abspath(os.path.join(SCRIPT_DIR, ".."))
REPO_ROOT = os.path.abspath(os.path.join(SCRIPTS_ROOT, ".."))
for p in (SCRIPT_DIR, os.path.join(SCRIPTS_ROOT, "paper"), os.path.join(SCRIPTS_ROOT, "benchmarks")):
    if p not in sys.path:
        sys.path.insert(0, p)

from audit_paper_telemetry import planar_fk_xz, RAD_TO_PWM
from h1_hw_benchmark import calf_pwm_to_rad

ABBA_DIR = os.path.join(REPO_ROOT, "data", "mitigation_suite", "runway_abba")
OUT_PATH = os.path.join(REPO_ROOT, "data", "mitigation_suite", "runway_abba_summary.json")

# Actual pug_rl_node.py hardware neutrals & unclipped-swing bounds:
# FR [340, 536], FL [464, 660], BR [345, 536], BL [464, 620]
CALF_BOUNDS = {
    3: ("FR", 340, 536),
    6: ("FL", 464, 660),
    9: ("BR", 345, 536),
    12: ("BL", 464, 620),
}
LEG_SERVOS = {
    "lf": {"thigh_sid": "5", "calf_sid": "6", "thigh_neutral": 686.0, "thigh_sign": -1.0, "calf_label": "FL", "calf_neutral": 476.0, "isaac_sign": -1.0},
    "lb": {"thigh_sid": "11", "calf_sid": "12", "thigh_neutral": 686.0, "thigh_sign": -1.0, "calf_label": "BL", "calf_neutral": 476.0, "isaac_sign": -1.0},
    "rf": {"thigh_sid": "2", "calf_sid": "3", "thigh_neutral": 314.0, "thigh_sign": 1.0, "calf_label": "FR", "calf_neutral": 524.0, "isaac_sign": 1.0},
    "rb": {"thigh_sid": "8", "calf_sid": "9", "thigh_neutral": 314.0, "thigh_sign": 1.0, "calf_label": "BR", "calf_neutral": 524.0, "isaac_sign": 1.0},
}


def calf_rel_rad(pwm: float, leg: str, neutral_pwm: float) -> float:
    return calf_pwm_to_rad(neutral_pwm, leg=leg) - calf_pwm_to_rad(pwm, leg=leg)


def main():
    files = sorted(glob.glob(os.path.join(ABBA_DIR, "*.jsonl")))
    assert len(files) == 8, f"Expected 8 ABBA files, found {len(files)}"

    per_run = {}
    for f in files:
        with open(f) as fh:
            objs = [json.loads(line) for line in fh]
        meta = objs[0]
        end = objs[-1]
        exp = meta["experiment"]
        arm = exp["arm"]
        seed = int(exp["seed"])

        steps = [o for o in objs if o.get("_type") == "policy_step"][60:400]
        acts = np.array([s["action"]["raw"] for s in steps], dtype=float)
        act_rate = float(np.mean(np.linalg.norm(np.diff(acts, axis=0), axis=1)))

        pwms = np.array([[s["pwm_cmd"][str(sid)] for sid in range(1, 13)] for s in steps], dtype=float)
        dpwms = np.abs(np.diff(pwms, axis=0))
        dpwm_all12 = float(np.mean(dpwms))
        dpwm_calves = float(np.mean(dpwms[:, [2, 5, 8, 11]]))

        pin_pct = {}
        le1_pct = {}
        for sid, (lbl, lo, hi) in CALF_BOUNDS.items():
            col = sid - 1
            pin_pct[lbl] = round(float(np.mean((pwms[:, col] <= lo) | (pwms[:, col] >= hi)) * 100.0), 2)
            le1_pct[lbl] = round(float(np.mean(dpwms[:, col] <= 1.0) * 100.0), 2)

        obs_mae = {}
        fk_z_pre = {}
        fk_z_post = {}
        for leg, info in LEG_SERVOS.items():
            lbl = info["calf_label"]
            th_pre = np.array([s["joints"][f"{leg}_thigh"]["cmd_hw"] for s in steps], dtype=float)
            ca_pre = np.array([s["joints"][f"{leg}_calf"]["cmd_hw"] for s in steps], dtype=float)
            ca_obs = np.array([s["joints"][f"{leg}_calf"]["pos"] * info["isaac_sign"] for s in steps], dtype=float)

            th_pwm = np.array([s["pwm_cmd"][info["thigh_sid"]] for s in steps], dtype=float)
            ca_pwm = np.array([s["pwm_cmd"][info["calf_sid"]] for s in steps], dtype=float)
            th_post = (th_pwm - info["thigh_neutral"]) * info["thigh_sign"] / RAD_TO_PWM
            ca_post = np.array([calf_rel_rad(p, lbl, info["calf_neutral"]) for p in ca_pwm], dtype=float)

            obs_mae[lbl] = round(float(np.mean(np.abs(np.degrees(ca_obs - ca_post)))), 3)
            _, zp_pre = planar_fk_xz(th_pre, ca_pre)
            _, zp_post = planar_fk_xz(th_post, ca_post)
            fk_z_pre[lbl] = round(float((np.max(zp_pre) - np.min(zp_pre)) * 100.0), 2)
            fk_z_post[lbl] = round(float((np.max(zp_post) - np.min(zp_post)) * 100.0), 2)

        rolls = np.array([s["imu"]["roll_deg"] for s in steps], dtype=float)
        pitches = np.array([s["imu"]["pitch_deg"] for s in steps], dtype=float)
        yaws = np.array([s["imu"]["yaw_deg"] for s in steps], dtype=float)

        per_run[(arm, seed)] = {
            "file": os.path.basename(f),
            "arm": arm,
            "seed": seed,
            "v_start": round(meta["battery_voltage_mv_start"] / 1000.0, 3),
            "v_end": round(end["battery_voltage_mv_end"] / 1000.0, 3),
            "act_rate": round(act_rate, 4),
            "dpwm_all12": round(dpwm_all12, 3),
            "dpwm_calves": round(dpwm_calves, 3),
            "roll_rms": round(float(np.sqrt(np.mean(rolls**2))), 3),
            "pitch_rms": round(float(np.sqrt(np.mean(pitches**2))), 3),
            "yaw_net": round(float(yaws[-1] - yaws[0]), 2),
            "abs_yaw_net": round(float(abs(yaws[-1] - yaws[0])), 2),
            "pin_pct": pin_pct,
            "le1_pct": le1_pct,
            "obs_vs_post_mae_deg": obs_mae,
            "fk_z_pre_cm": fk_z_pre,
            "fk_z_post_cm": fk_z_post,
        }

    seeds = [42, 101, 2026, 31415]
    paired = {}
    print("=" * 80)
    print("  COUNTERBALANCED ABBA RUNWAY BENCHMARK (N=4 SEEDS x 2 ARMS = 8 RUNS)")
    print("=" * 80)
    for m in ["act_rate", "dpwm_all12", "dpwm_calves", "roll_rms", "pitch_rms", "abs_yaw_net", "v_start"]:
        a3 = np.array([per_run[("arm3", s)][m] for s in seeds])
        a4 = np.array([per_run[("arm4", s)][m] for s in seeds])
        pct = (np.mean(a4) - np.mean(a3)) / np.mean(a3) * 100.0
        t, p = scipy.stats.ttest_rel(a4, a3)
        paired[m] = {
            "arm3_mean": round(float(np.mean(a3)), 3),
            "arm3_sd": round(float(np.std(a3, ddof=1)), 3),
            "arm4_mean": round(float(np.mean(a4)), 3),
            "arm4_sd": round(float(np.std(a4, ddof=1)), 3),
            "pct_change": round(float(pct), 2),
            "paired_t": round(float(t), 3),
            "paired_p": round(float(p), 4),
        }
        print(f"{m:12s} | Arm3={np.mean(a3):7.3f}±{np.std(a3,ddof=1):6.3f} | Arm4={np.mean(a4):7.3f}±{np.std(a4,ddof=1):6.3f} | {pct:+6.2f}% | paired p={p:.4f}")

    # Aggregate clamp pinning, observer drift, and FK excursion by arm
    arm_agg = {}
    for arm in ["arm3", "arm4"]:
        runs = [per_run[(arm, s)] for s in seeds]
        arm_agg[arm] = {
            "pin_pct_mean": {l: round(float(np.mean([r["pin_pct"][l] for r in runs])), 2) for l in ("FR","FL","BR","BL")},
            "le1_pct_mean": {l: round(float(np.mean([r["le1_pct"][l] for r in runs])), 2) for l in ("FR","FL","BR","BL")},
            "obs_vs_post_mae_deg": {l: round(float(np.mean([r["obs_vs_post_mae_deg"][l] for r in runs])), 2) for l in ("FR","FL","BR","BL")},
            "fk_z_pre_cm": {l: round(float(np.mean([r["fk_z_pre_cm"][l] for r in runs])), 2) for l in ("FR","FL","BR","BL")},
            "fk_z_post_cm": {l: round(float(np.mean([r["fk_z_post_cm"][l] for r in runs])), 2) for l in ("FR","FL","BR","BL")},
        }
        print(f"\n[{arm}] Pin%: {arm_agg[arm]['pin_pct_mean']} | <=1PWM%: {arm_agg[arm]['le1_pct_mean']}")
        print(f"[{arm}] Obs-vs-Post MAE: {arm_agg[arm]['obs_vs_post_mae_deg']} deg")
        print(f"[{arm}] FK z pre->post cm: {arm_agg[arm]['fk_z_pre_cm']} -> {arm_agg[arm]['fk_z_post_cm']}")

    summary = {
        "per_run": [per_run[(a, s)] for s in seeds for a in ("arm3", "arm4")],
        "paired_arm4_vs_arm3": paired,
        "by_arm": arm_agg,
    }
    with open(OUT_PATH, "w") as fp:
        json.dump(summary, fp, indent=2)
        fp.write("\n")
    print(f"\nSaved -> {OUT_PATH}")


if __name__ == "__main__":
    main()

