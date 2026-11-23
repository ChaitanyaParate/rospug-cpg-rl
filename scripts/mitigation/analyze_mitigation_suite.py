#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
scripts/analyze_mitigation_suite.py
===================================
Analyzes matched-voltage unloaded (in_air) vs. standing-load (on_ground_standing)
Step-0 (D = 50 ms) and interleaved 20-Hz / 40-Hz dynamic wave telemetry.

Outputs summary report to stdout and saves JSON to:
  <base_dir>/matched_voltage_summary.json
"""

import argparse
import glob
import json
import math
import os
import sys

import numpy as np
import scipy.optimize
import scipy.signal
import scipy.stats

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
SCRIPTS_ROOT = os.path.abspath(os.path.join(SCRIPT_DIR, ".."))
REPO_ROOT = os.path.abspath(os.path.join(SCRIPTS_ROOT, ".."))
BENCHMARKS_DIR = os.path.join(SCRIPTS_ROOT, "benchmarks")
for p in (SCRIPT_DIR, BENCHMARKS_DIR):
    if p not in sys.path:
        sys.path.insert(0, p)

from h1_hw_benchmark import calf_pwm_to_rad, NEUTRAL_PWM, SERVO_IDS


CALVES = ["FL", "FR", "BL", "BR"]


def load_step0_dir(step0_dir: str):
    """Compute per-trial t_first, t_50, and poll interval from Step 0 JSONL files."""
    files = sorted(glob.glob(os.path.join(step0_dir, "*.jsonl")))
    trials = []
    for fpath in files:
        with open(fpath, "r") as f:
            lines = [l.strip() for l in f if l.strip()]
        if len(lines) < 2:
            continue
        meta = json.loads(lines[0]).get("_metadata", {})
        joint = meta.get("joint", "unknown")
        leg = joint.split("_")[0]
        init_pwm = float(meta["initial_pwm"])
        target_pwm = float(meta["target_pwm"])
        delta_pwm = target_pwm - init_pwm
        target_50 = init_pwm + 0.5 * delta_pwm

        samples = [json.loads(l) for l in lines[1:]]
        t_rel = np.array([s["t_rel_ms"] for s in samples], dtype=np.float64)
        pwm = np.array(
            [float(s["read_pwm"]) if s.get("read_pwm") is not None else init_pwm for s in samples],
            dtype=np.float64,
        )

        # First changed poll: |pwm - init_pwm| >= 1 tick
        changed_idx = np.where(np.abs(pwm - init_pwm) >= 1.0)[0]
        t_first = float(t_rel[changed_idx[0]]) if len(changed_idx) > 0 else np.nan
        t_last_unchanged = float(t_rel[changed_idx[0] - 1]) if (len(changed_idx) > 0 and changed_idx[0] > 0) else 0.0

        # 50% rise time via linear interpolation (matches analyze_step0_duration_sweep.py)
        idx_50 = np.where(np.abs(pwm - init_pwm) >= 0.5 * abs(delta_pwm))[0]
        if len(idx_50) > 0:
            i = int(idx_50[0])
            if i > 0 and pwm[i] != pwm[i - 1]:
                frac = (target_50 - pwm[i - 1]) / (pwm[i] - pwm[i - 1])
                t_50 = float(t_rel[i - 1] + frac * (t_rel[i] - t_rel[i - 1]))
            else:
                t_50 = float(t_rel[i])
        else:
            t_50 = np.nan

        poll_dts = np.diff(t_rel)
        trials.append(
            {
                "file": os.path.basename(fpath),
                "leg": leg,
                "joint": joint,
                "direction": meta.get("direction"),
                "duration_ms": meta.get("duration_ms"),
                "t_first_poll0_ms": float(t_rel[0]) if len(t_rel) > 0 else np.nan,
                "t_last_unchanged_ms": t_last_unchanged,
                "t_first_ms": t_first,
                "t_50_ms": t_50,
                "poll_dt_mean_ms": float(np.mean(poll_dts)) if len(poll_dts) > 0 else np.nan,
            }
        )
    return trials


def summarize_step0(trials):
    def _stats(vals):
        arr = np.array([v for v in vals if not np.isnan(v)], dtype=np.float64)
        if len(arr) == 0:
            return {"n": 0, "mean": None, "sd": None}
        return {
            "n": int(len(arr)),
            "mean": round(float(np.mean(arr)), 3),
            "sd": round(float(np.std(arr, ddof=1)) if len(arr) > 1 else 0.0, 3),
        }

    by_leg = {}
    for leg in CALVES:
        sub = [t for t in trials if t["leg"] == leg]
        by_leg[leg] = {
            "t_first_ms": _stats([t["t_first_ms"] for t in sub]),
            "t_50_ms": _stats([t["t_50_ms"] for t in sub]),
            "poll_dt_ms": _stats([t["poll_dt_mean_ms"] for t in sub]),
        }
    pooled = {
        "t_first_ms": _stats([t["t_first_ms"] for t in trials]),
        "t_50_ms": _stats([t["t_50_ms"] for t in trials]),
        "t_poll0_ms": _stats([t["t_first_poll0_ms"] for t in trials]),
        "poll_dt_ms": _stats([t["poll_dt_mean_ms"] for t in trials]),
    }
    return {"by_leg": by_leg, "pooled": pooled}


def load_wave_file(fpath: str, leg: str):
    meta = {}
    footer = {}
    rows = []
    with open(fpath, "r") as f:
        for line in f:
            line = line.strip()
            if not line:
                continue
            item = json.loads(line)
            t = item.get("_type")
            if t == "metadata":
                meta = item
            elif t == "metadata_end":
                footer = item
            else:
                rows.append(item)
    sid = SERVO_IDS[f"{leg}_calf"]
    n_pwm = float(NEUTRAL_PWM[sid])
    cn_rad = calf_pwm_to_rad(n_pwm, leg=leg)

    t1 = np.array([r["t_sec"] + 0.001 * r.get("t_read1_rel_ms", 20.0) for r in rows], dtype=np.float64)
    t2 = np.array([r["t_sec"] + 0.001 * r.get("t_read2_rel_ms", 55.0) for r in rows], dtype=np.float64)
    t_cmd = np.array([r["t_sec"] for r in rows], dtype=np.float64)
    u = np.array([r["u_cmd_rad"] for r in rows], dtype=np.float64)
    q1 = np.array([cn_rad - calf_pwm_to_rad(float(r["readback_pwm"]), leg=leg) for r in rows], dtype=np.float64)
    q2 = np.array([cn_rad - calf_pwm_to_rad(float(r["readback_pwm2"]), leg=leg) for r in rows], dtype=np.float64)
    q_nom = np.array([r["q_obs_nom_rad"] for r in rows], dtype=np.float64)
    dt_ms = np.diff(t_cmd) * 1000.0
    t_r1_ms = np.array([r.get("t_read1_rel_ms", np.nan) for r in rows], dtype=np.float64)
    t_r2_ms = np.array([r.get("t_read2_rel_ms", np.nan) for r in rows], dtype=np.float64)
    return {
        "meta": meta,
        "footer": footer,
        "t_cmd": t_cmd,
        "t1": t1,
        "t2": t2,
        "u": u,
        "q1": q1,
        "q2": q2,
        "q_nom": q_nom,
        "dt_ms": dt_ms,
        "t_r1_ms": t_r1_ms,
        "t_r2_ms": t_r2_ms,
    }


def xcorr_lag_ms(t_u, u, t_y, y, min_lag_ms=0, max_lag_ms=300):
    t_start = max(t_u[0], t_y[0])
    t_end = min(t_u[-1], t_y[-1])
    t_dense = np.arange(t_start, t_end, 0.001)
    u_d = np.interp(t_dense, t_u, u)
    y_d = np.interp(t_dense, t_y, y)
    u_zm = u_d - np.mean(u_d)
    y_zm = y_d - np.mean(y_d)
    if np.std(u_zm) < 1e-6 or np.std(y_zm) < 1e-6:
        return np.nan
    xc = scipy.signal.correlate(y_zm, u_zm, mode="full")
    lags = scipy.signal.correlation_lags(len(y_zm), len(u_zm), mode="full")
    mask = (lags >= min_lag_ms) & (lags <= max_lag_ms)
    if not np.any(mask):
        return float(lags[np.argmax(xc)])
    return float(lags[mask][np.argmax(xc[mask])])  # 1 ms grid within causal window


def simulate_continuous_2nd_on_timestamps(wn, zeta, delay_s, t_cmd, u_cmd, t_eval):
    """Simulate continuous 2nd-order LTI driven by ZOH u_cmd with delay_s on fine 1-ms grid."""
    dt_fine = 0.001
    t0 = t_cmd[0]
    t1 = max(t_cmd[-1], t_eval[-1]) + 0.01
    tg = np.arange(t0, t1, dt_fine)
    # ZOH command lookup shifted by delay_s
    idx = np.searchsorted(t_cmd, tg - delay_s, side="right") - 1
    ug = np.where(idx >= 0, u_cmd[np.clip(idx, 0, len(u_cmd) - 1)], 0.0)
    num = [wn**2]
    den = [1.0, 2.0 * zeta * wn, wn**2]
    sys_d = scipy.signal.cont2discrete((num, den), dt_fine, method="bilinear")
    yg = scipy.signal.lfilter(sys_d[0].flatten(), sys_d[1].flatten(), ug)
    return np.interp(t_eval, tg, yg)


def simulate_continuous_1st_on_timestamps(tau, delay_s, t_cmd, u_cmd, t_eval):
    dt_fine = 0.001
    t0 = t_cmd[0]
    t1 = max(t_cmd[-1], t_eval[-1]) + 0.01
    tg = np.arange(t0, t1, dt_fine)
    idx = np.searchsorted(t_cmd, tg - delay_s, side="right") - 1
    ug = np.where(idx >= 0, u_cmd[np.clip(idx, 0, len(u_cmd) - 1)], 0.0)
    alpha = dt_fine / (tau + dt_fine)
    yg = np.zeros_like(ug)
    for k in range(1, len(ug)):
        yg[k] = (1.0 - alpha) * yg[k - 1] + alpha * ug[k]
    return np.interp(t_eval, tg, yg)


def analyze_waves(waves_dir: str):
    summary_by_leg = {}
    all_periodic_lag_r1 = []
    all_periodic_lag_r2 = []
    all_periodic_lag_20_at_cmd = []
    all_dt_means = []
    all_r1_times = []
    all_r2_times = []
    batt_starts = []
    batt_ends = []

    for leg in CALVES:
        files = sorted(glob.glob(os.path.join(waves_dir, f"h1_hw_{leg}_calf_*.jsonl")))
        leg_records = []
        fit_profiles = []
        for fpath in files:
            d = load_wave_file(fpath, leg)
            pname = d["meta"].get("profile_name", os.path.basename(fpath))
            ptype = d["meta"].get("profile_type", "")
            if d["meta"].get("battery_mv_start") is not None:
                batt_starts.append(d["meta"]["battery_mv_start"])
            if d["footer"].get("battery_mv_end") is not None:
                batt_ends.append(d["footer"]["battery_mv_end"])
            all_dt_means.append(float(np.mean(d["dt_ms"])))
            all_r1_times.append(float(np.nanmean(d["t_r1_ms"])))
            all_r2_times.append(float(np.nanmean(d["t_r2_ms"])))

            # 1. Timestamped lag vs u(t_cmd): compare immediate poll (t1, q1) and delayed poll (t2, q2)
            lag_vs_cmd_tick = xcorr_lag_ms(d["t_cmd"], d["u"], d["t_cmd"], d["q1"])
            lag_vs_cmd_tick_q2 = xcorr_lag_ms(d["t_cmd"], d["u"], d["t_cmd"], d["q2"])
            lag_true_q1 = xcorr_lag_ms(d["t_cmd"], d["u"], d["t1"], d["q1"])
            lag_true_q2 = xcorr_lag_ms(d["t_cmd"], d["u"], d["t2"], d["q2"])
            # Interleaved 40-Hz physical lag merging (t1, q1) and (t2, q2)
            t_inter = np.empty(len(d["t1"]) * 2, dtype=np.float64)
            q_inter = np.empty(len(d["q1"]) * 2, dtype=np.float64)
            t_inter[0::2] = d["t1"]
            t_inter[1::2] = d["t2"]
            q_inter[0::2] = d["q1"]
            q_inter[1::2] = d["q2"]
            lag_interleaved = xcorr_lag_ms(d["t_cmd"], d["u"], t_inter, q_inter)

            # Observer nominal (no shift, tau=40ms) MAE vs q1 (paired at k) vs q2
            mae_nom_q1_deg = math.degrees(float(np.mean(np.abs(d["q1"] - d["q_nom"]))))
            mae_nom_q2_deg = math.degrees(float(np.mean(np.abs(d["q2"] - d["q_nom"]))))
            # Shifted 1-step (compare q1[k] with q_nom[k-1])
            mae_shift1_q1_deg = math.degrees(float(np.mean(np.abs(d["q1"][1:] - d["q_nom"][:-1]))))

            rec = {
                "profile": pname,
                "type": ptype,
                "dt_mean_ms": round(float(np.mean(d["dt_ms"])), 2),
                "t_r1_ms": round(float(np.nanmean(d["t_r1_ms"])), 2),
                "t_r2_ms": round(float(np.nanmean(d["t_r2_ms"])), 2),
                "lag_idx_q1_ms": lag_vs_cmd_tick,
                "lag_idx_q2_ms": lag_vs_cmd_tick_q2,
                "lag_true_q1_ms": lag_true_q1,
                "lag_true_q2_ms": lag_true_q2,
                "lag_interleaved_40hz_ms": lag_interleaved,
                "mae_nom_q1_deg": round(mae_nom_q1_deg, 3),
                "mae_nom_q2_deg": round(mae_nom_q2_deg, 3),
                "mae_shift1_q1_deg": round(mae_shift1_q1_deg, 3),
            }
            leg_records.append(rec)
            fit_profiles.append((d, t_inter, q_inter))
            if ptype in ("sinusoid", "gait_replay"):
                all_periodic_lag_r1.append(lag_vs_cmd_tick)
                all_periodic_lag_r2.append(lag_vs_cmd_tick_q2)
                all_periodic_lag_20_at_cmd.append(lag_interleaved)

        # Fit interleaved (~40 Hz physical timestamps t_inter, q_inter) 1st & 2nd order models
        def loss_1st(params):
            tau, delay_ms = params
            errs = []
            for d, ti, qi in fit_profiles:
                pred = simulate_continuous_1st_on_timestamps(tau / 1000.0, delay_ms / 1000.0, d["t_cmd"], d["u"], ti)
                errs.append(qi - pred)
            return float(np.sqrt(np.mean(np.concatenate(errs) ** 2)))

        def loss_2nd(params):
            wn, zeta, delay_ms = params
            errs = []
            for d, ti, qi in fit_profiles:
                pred = simulate_continuous_2nd_on_timestamps(wn, zeta, delay_ms / 1000.0, d["t_cmd"], d["u"], ti)
                errs.append(qi - pred)
            return float(np.sqrt(np.mean(np.concatenate(errs) ** 2)))

        res1 = scipy.optimize.minimize(loss_1st, [40.0, 50.0], bounds=[(5.0, 200.0), (0.0, 150.0)], method="L-BFGS-B")
        # Evaluate 2nd order with high Nyquist-unlocked ceiling wn<=150 rad/s (~23.9 Hz) using differential_evolution
        res2 = scipy.optimize.differential_evolution(
            loss_2nd,
            bounds=[(5.0, 150.0), (0.2, 2.0), (0.0, 120.0)],
            seed=42,
            maxiter=40,
            popsize=8,
            polish=True,
        )

        # Evaluate MAE of 1st-order vs 2nd-order on interleaved stream
        def eval_mae_deg(sim_fn):
            maes = []
            for d, ti, qi in fit_profiles:
                pred = sim_fn(d, ti)
                maes.append(math.degrees(float(np.mean(np.abs(qi - pred)))))
            return round(float(np.mean(maes)), 3)

        mae_1st = eval_mae_deg(lambda d, ti: simulate_continuous_1st_on_timestamps(res1.x[0] / 1000.0, res1.x[1] / 1000.0, d["t_cmd"], d["u"], ti))
        mae_2nd = eval_mae_deg(lambda d, ti: simulate_continuous_2nd_on_timestamps(res2.x[0], res2.x[1], res2.x[2] / 1000.0, d["t_cmd"], d["u"], ti))

        periodic_recs = [r for r in leg_records if r["type"] in ("sinusoid", "gait_replay")]
        summary_by_leg[leg] = {
            "n_profiles": len(leg_records),
            "periodic_lag_idx_q1_ms": round(float(np.nanmean([r["lag_idx_q1_ms"] for r in periodic_recs])), 2),
            "periodic_lag_idx_q2_ms": round(float(np.nanmean([r["lag_idx_q2_ms"] for r in periodic_recs])), 2),
            "periodic_lag_interleaved_40hz_ms": round(float(np.nanmean([r["lag_interleaved_40hz_ms"] for r in periodic_recs])), 2),
            "mae_nom_q1_mean_deg": round(float(np.mean([r["mae_nom_q1_deg"] for r in leg_records])), 3),
            "mae_shift1_q1_mean_deg": round(float(np.mean([r["mae_shift1_q1_deg"] for r in leg_records])), 3),
            "mae_nom_q2_mean_deg": round(float(np.mean([r["mae_nom_q2_deg"] for r in leg_records])), 3),
            "interleaved_fit_1st": {
                "tau_ms": round(float(res1.x[0]), 2),
                "delay_ms": round(float(res1.x[1]), 2),
                "mae_deg": mae_1st,
            },
            "interleaved_fit_2nd": {
                "wn_rad_s": round(float(res2.x[0]), 2),
                "zeta": round(float(res2.x[1]), 3),
                "delay_ms": round(float(res2.x[2]), 2),
                "mae_deg": mae_2nd,
            },
            "profiles": leg_records,
        }

    return {
        "n_files": sum(v["n_profiles"] for v in summary_by_leg.values()),
        "battery_mv_min": min(batt_ends) if batt_ends else None,
        "battery_mv_max": max(batt_starts) if batt_starts else None,
        "mean_dt_ms": round(float(np.mean(all_dt_means)), 2),
        "mean_t_r1_ms": round(float(np.mean(all_r1_times)), 2),
        "mean_t_r2_ms": round(float(np.mean(all_r2_times)), 2),
        "pooled_periodic_lag_idx_q1_ms": round(float(np.nanmean(all_periodic_lag_r1)), 2),
        "pooled_periodic_lag_idx_q2_ms": round(float(np.nanmean(all_periodic_lag_r2)), 2),
        "pooled_periodic_lag_interleaved_40hz_ms": round(float(np.nanmean(all_periodic_lag_20_at_cmd)), 2),
        "by_leg": summary_by_leg,
    }


def main():
    parser = argparse.ArgumentParser(description="Analyze Matched-Voltage Mitigation Suite")
    parser.add_argument(
        "--base-dir",
        type=str,
        default=os.path.join(REPO_ROOT, "data", "mitigation_suite"),
        help="Directory containing in_air/ and on_ground_standing/",
    )
    args = parser.parse_args()

    air_step0 = load_step0_dir(os.path.join(args.base_dir, "in_air", "step0_d50"))
    gnd_step0 = load_step0_dir(os.path.join(args.base_dir, "on_ground_standing", "step0_d50"))
    air_step0_sum = summarize_step0(air_step0)
    gnd_step0_sum = summarize_step0(gnd_step0)

    # Compare Step 0 D=50ms across in_air vs on_ground_standing
    t50_air = np.array([t["t_50_ms"] for t in air_step0 if not np.isnan(t["t_50_ms"])])
    t50_gnd = np.array([t["t_50_ms"] for t in gnd_step0 if not np.isnan(t["t_50_ms"])])
    tf_air = np.array([t["t_first_ms"] for t in air_step0 if not np.isnan(t["t_first_ms"])])
    tf_gnd = np.array([t["t_first_ms"] for t in gnd_step0 if not np.isnan(t["t_first_ms"])])

    t50_stat, t50_p = scipy.stats.ttest_ind(t50_gnd, t50_air, equal_var=False) if len(t50_air) > 1 and len(t50_gnd) > 1 else (np.nan, np.nan)
    tf_stat, tf_p = scipy.stats.ttest_ind(tf_gnd, tf_air, equal_var=False) if len(tf_air) > 1 and len(tf_gnd) > 1 else (np.nan, np.nan)

    air_waves = analyze_waves(os.path.join(args.base_dir, "in_air", "waves"))
    gnd_waves = analyze_waves(os.path.join(args.base_dir, "on_ground_standing", "waves"))

    # Pair waves by (leg, profile) to test standing vs in_air lag shift
    lag_diffs = []
    for leg in CALVES:
        air_recs = {r["profile"]: r for r in air_waves["by_leg"][leg]["profiles"]}
        gnd_recs = {r["profile"]: r for r in gnd_waves["by_leg"][leg]["profiles"]}
        for p, ar in air_recs.items():
            if p in gnd_recs and ar["type"] in ("sinusoid", "gait_replay"):
                lag_diffs.append(gnd_recs[p]["lag_interleaved_40hz_ms"] - ar["lag_interleaved_40hz_ms"])

    out = {
        "step0_d50_comparison": {
            "in_air": air_step0_sum,
            "on_ground_standing": gnd_step0_sum,
            "delta_t_first_ms": round(float(np.mean(tf_gnd) - np.mean(tf_air)), 3),
            "t_first_welch_p": round(float(tf_p), 5),
            "delta_t_50_ms": round(float(np.mean(t50_gnd) - np.mean(t50_air)), 3),
            "t_50_welch_p": round(float(t50_p), 5),
        },
        "waves_comparison": {
            "in_air": air_waves,
            "on_ground_standing": gnd_waves,
            "paired_periodic_lag_diff_standing_minus_air_ms": {
                "n": len(lag_diffs),
                "mean": round(float(np.mean(lag_diffs)), 3) if lag_diffs else None,
                "sd": round(float(np.std(lag_diffs, ddof=1)), 3) if len(lag_diffs) > 1 else None,
            },
        },
    }

    # Include session manifests if present
    for mode in ("in_air", "on_ground_standing"):
        mpath = os.path.join(args.base_dir, f"session_meta_{mode}.json")
        if os.path.isfile(mpath):
            with open(mpath, "r") as mf:
                out[f"manifest_{mode}"] = json.load(mf)

    out_path = os.path.join(args.base_dir, "matched_voltage_summary.json")
    with open(out_path, "w") as f:
        json.dump(out, f, indent=2)
        f.write("\n")

    print("=" * 80)
    print("  MATCHED-VOLTAGE MITIGATION SUITE SUMMARY")
    print("=" * 80)
    print(f"Step 0 (D=50 ms) Unloaded  : n={air_step0_sum['pooled']['t_50_ms']['n']} | "
          f"t_first={air_step0_sum['pooled']['t_first_ms']['mean']}±{air_step0_sum['pooled']['t_first_ms']['sd']} ms | "
          f"t_50={air_step0_sum['pooled']['t_50_ms']['mean']}±{air_step0_sum['pooled']['t_50_ms']['sd']} ms")
    print(f"Step 0 (D=50 ms) Standing  : n={gnd_step0_sum['pooled']['t_50_ms']['n']} | "
          f"t_first={gnd_step0_sum['pooled']['t_first_ms']['mean']}±{gnd_step0_sum['pooled']['t_first_ms']['sd']} ms | "
          f"t_50={gnd_step0_sum['pooled']['t_50_ms']['mean']}±{gnd_step0_sum['pooled']['t_50_ms']['sd']} ms")
    print(f"Standing - Unloaded Diff   : delta_t_first={out['step0_d50_comparison']['delta_t_first_ms']:+.2f} ms (p={tf_p:.4f}) | "
          f"delta_t_50={out['step0_d50_comparison']['delta_t_50_ms']:+.2f} ms (p={t50_p:.4f})")
    print("-" * 80)
    print(f"Waves Unloaded (~{air_waves['battery_mv_min']}-{air_waves['battery_mv_max']} mV): "
          f"idx(q1)={air_waves['pooled_periodic_lag_idx_q1_ms']} ms | "
          f"idx(q2)={air_waves['pooled_periodic_lag_idx_q2_ms']} ms | "
          f"timestamped 40Hz lag={air_waves['pooled_periodic_lag_interleaved_40hz_ms']} ms")
    print(f"Waves Standing (~{gnd_waves['battery_mv_min']}-{gnd_waves['battery_mv_max']} mV): "
          f"idx(q1)={gnd_waves['pooled_periodic_lag_idx_q1_ms']} ms | "
          f"idx(q2)={gnd_waves['pooled_periodic_lag_idx_q2_ms']} ms | "
          f"timestamped 40Hz lag={gnd_waves['pooled_periodic_lag_interleaved_40hz_ms']} ms")
    print(f"Paired Standing-Air Lag Diff: {out['waves_comparison']['paired_periodic_lag_diff_standing_minus_air_ms']}")
    print("-" * 80)
    print("Interleaved ~40 Hz System Identification (Unloaded / Standing):")
    for leg in CALVES:
        a1 = air_waves["by_leg"][leg]["interleaved_fit_1st"]
        a2 = air_waves["by_leg"][leg]["interleaved_fit_2nd"]
        g1 = gnd_waves["by_leg"][leg]["interleaved_fit_1st"]
        g2 = gnd_waves["by_leg"][leg]["interleaved_fit_2nd"]
        print(f"  {leg}: Air 1st(tau={a1['tau_ms']}ms, d={a1['delay_ms']}ms, MAE={a1['mae_deg']}°) "
              f"| Air 2nd(wn={a2['wn_rad_s']}, z={a2['zeta']}, d={a2['delay_ms']}ms, MAE={a2['mae_deg']}°)")
        print(f"      Gnd 1st(tau={g1['tau_ms']}ms, d={g1['delay_ms']}ms, MAE={g1['mae_deg']}°) "
              f"| Gnd 2nd(wn={g2['wn_rad_s']}, z={g2['zeta']}, d={g2['delay_ms']}ms, MAE={g2['mae_deg']}°)")
    print(f"\nSaved full summary -> {out_path}")


if __name__ == "__main__":
    main()

