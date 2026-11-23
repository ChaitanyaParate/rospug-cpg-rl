#!/usr/bin/env python3
"""
scripts/analyze_h2_timing_and_shifts.py

Performs comprehensive sample-time (dt) jitter analysis, timestamp-aware continuous
replay, and discrete sample-shift sensitivity tests (shifts of -2, -1, 0, +1, +2)
across all 44 benchmark telemetry files for all 4 legs (FL, FR, BL, BR).

Directly addresses Reviewer Concern:
- Quantifies whether sample spacing (dt) jitter or pure discrete transport delay (integer sample shifts)
  explains the observed ~80-95 ms actuator lag.
- Decouples static offset (bias) from zero-mean dynamic cross-correlation.
"""

import os
import sys
import glob
import json
import math
import numpy as np
import scipy.signal

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
SCRIPTS_ROOT = os.path.abspath(os.path.join(SCRIPT_DIR, ".."))
if SCRIPT_DIR not in sys.path:
    sys.path.insert(0, SCRIPT_DIR)
from h1_hw_benchmark import calf_pwm_to_rad, NEUTRAL_PWM, SERVO_IDS

def get_unbiased_q_meas(row, leg):
    sid = SERVO_IDS[f"{leg}_calf"]
    n_pwm = float(NEUTRAL_PWM[sid])
    cn_rad = calf_pwm_to_rad(n_pwm, leg=leg)
    rb_pwm = float(row["readback_pwm"])
    return float(cn_rad - calf_pwm_to_rad(rb_pwm, leg=leg))

def analyze_timing_and_shifts():
    print("=" * 78)
    print("  ROSPug H2 Diagnostic: Sample-Time Jitter & Discrete Shift Sensitivity")
    print("=" * 78)

    dirs = {
        "FL": os.path.join(SCRIPTS_ROOT, "h1_benchmark"),
        "FR": os.path.join(SCRIPTS_ROOT, "h1_benchmark"),
        "BL": os.path.join(SCRIPTS_ROOT, "h1_benchmark"),
        "BR": os.path.join(SCRIPTS_ROOT, "h1_benchmark"),
    }

    per_file_dt_stats = []
    leg_dts = {"FL": [], "FR": [], "BL": [], "BR": []}
    leg_shift_results = {"FL": [], "FR": [], "BL": [], "BR": []}
    leg_biases = {"FL": [], "FR": [], "BL": [], "BR": []}
    leg_continuous_lags = {"FL": [], "FR": [], "BL": [], "BR": []}

    for leg, dpath in dirs.items():
        pattern = os.path.join(dpath, f"h1_hw_{leg}_calf_*.jsonl")
        files = sorted(glob.glob(pattern))
        print(f"\n[{leg} CALF] Analyzing {len(files)} files in {dpath}...")

        for fpath in files:
            fname = os.path.basename(fpath)
            t_vals = []
            u_vals = []
            y_vals = []

            with open(fpath, "r") as fp:
                for line in fp:
                    d = json.loads(line)
                    if d.get("_type") in ("metadata", "metadata_end"):
                        continue
                    if "t_sec" in d and "u_cmd_rad" in d and "readback_pwm" in d:
                        t_vals.append(d["t_sec"])
                        u_vals.append(d["u_cmd_rad"])
                        y_vals.append(get_unbiased_q_meas(d, leg))

            if len(t_vals) < 10:
                continue

            t = np.array(t_vals)
            u = np.array(u_vals)
            y = np.array(y_vals)

            # 1. dt Jitter Analysis
            dts = np.diff(t)
            leg_dts[leg].extend(dts)
            dt_mean_ms = float(np.mean(dts) * 1000.0)
            dt_std_ms = float(np.std(dts) * 1000.0)
            dt_min_ms = float(np.min(dts) * 1000.0)
            dt_max_ms = float(np.max(dts) * 1000.0)

            per_file_dt_stats.append({
                "leg": leg,
                "file": fname,
                "samples": len(dts),
                "dt_mean_ms": round(dt_mean_ms, 3),
                "dt_std_ms": round(dt_std_ms, 3),
                "dt_min_ms": round(dt_min_ms, 3),
                "dt_max_ms": round(dt_max_ms, 3),
            })

            # 2. Static Bias Decoupling
            bias_rad = float(np.mean(y) - np.mean(u))
            bias_deg = math.degrees(bias_rad)
            leg_biases[leg].append(bias_deg)

            # 3. Continuous Cross-Correlation Lag
            t_dense = np.linspace(t[0], t[-1], len(t) * 10)
            u_dense = np.interp(t_dense, t, u)
            y_dense = np.interp(t_dense, t, y - bias_rad)
            xcorr = scipy.signal.correlate(y_dense, u_dense, mode="full")
            lags = scipy.signal.correlation_lags(len(y_dense), len(u_dense), mode="full")
            dt_dense = t_dense[1] - t_dense[0]
            best_lag_ms = float(lags[np.argmax(xcorr)] * dt_dense * 1000.0)
            leg_continuous_lags[leg].append(best_lag_ms)

            # 4. Discrete Sample Shifts (-2, -1, 0, +1, +2 samples)
            # Positive shift s means y is shifted back by s samples to align with u
            # i.e., y[s:] aligns with u[:-s] (measuring lag of s * 50 ms)
            shifts = [-2, -1, 0, 1, 2]
            shift_corr = {}
            shift_mae = {}

            for s in shifts:
                if s < 0:
                    # y leads u by |s| samples
                    k = abs(s)
                    u_sub = u[k:]
                    y_sub = y[:-k] - bias_rad
                elif s > 0:
                    # y lags u by s samples (expected physical lag direction)
                    u_sub = u[:-s]
                    y_sub = y[s:] - bias_rad
                else:
                    u_sub = u
                    y_sub = y - bias_rad

                r = float(np.corrcoef(u_sub, y_sub)[0, 1]) if np.std(u_sub) > 1e-4 and np.std(y_sub) > 1e-4 else 0.0
                mae = float(np.mean(np.abs(u_sub - y_sub)))
                shift_corr[str(s)] = round(r, 4)
                shift_mae[str(s)] = round(math.degrees(mae), 4)

            leg_shift_results[leg].append({
                "file": fname,
                "bias_deg": round(bias_deg, 3),
                "continuous_lag_ms": round(best_lag_ms, 1),
                "shift_correlations": shift_corr,
                "shift_mae_deg": shift_mae,
            })

    # Summary Report Construction
    summary = {
        "dt_summary_by_leg": {},
        "continuous_lag_by_leg": {},
        "static_bias_by_leg": {},
        "average_shift_correlation_by_leg": {},
        "average_shift_mae_by_leg": {},
        "per_file_details": per_file_dt_stats,
    }

    print("\n" + "=" * 78)
    print("  SUMMARY: SAMPLE-TIME (dt) STABILITY ACROSS LEGS")
    print("=" * 78)
    for leg in ["FL", "FR", "BL", "BR"]:
        dts = np.array(leg_dts[leg])
        m_ms = float(np.mean(dts) * 1000.0)
        s_ms = float(np.std(dts) * 1000.0)
        p1_ms = float(np.percentile(dts, 1) * 1000.0)
        p99_ms = float(np.percentile(dts, 99) * 1000.0)
        summary["dt_summary_by_leg"][leg] = {
            "mean_ms": round(m_ms, 3),
            "std_ms": round(s_ms, 3),
            "p1_ms": round(p1_ms, 3),
            "p99_ms": round(p99_ms, 3),
        }
        print(f"  Leg {leg}: dt = {m_ms:.3f} ms +/- {s_ms:.3f} ms | 98% interval = [{p1_ms:.2f}, {p99_ms:.2f}] ms")

    print("\n" + "=" * 78)
    print("  SUMMARY: CONTINUOUS LAG & STATIC BIAS DECOUPLING")
    print("=" * 78)
    for leg in ["FL", "FR", "BL", "BR"]:
        lags = leg_continuous_lags[leg]
        biases = leg_biases[leg]
        mean_lag = float(np.mean(lags))
        mean_bias = float(np.mean(biases))
        summary["continuous_lag_by_leg"][leg] = round(mean_lag, 2)
        summary["static_bias_by_leg"][leg] = round(mean_bias, 3)
        print(f"  Leg {leg}: Continuous Lag = {mean_lag:.1f} ms | Static Offset = {mean_bias:+.3f}°")

    print("\n" + "=" * 78)
    print("  SUMMARY: DISCRETE SAMPLE SHIFT SENSITIVITY (MAE in degrees)")
    print("=" * 78)
    print(f"  {'Leg':<6} | {'Shift -2 (-100ms)':<18} | {'Shift -1 (-50ms)':<17} | {'Shift 0 (Unshifted)':<19} | {'Shift +1 (+50ms)':<17} | {'Shift +2 (+100ms)':<18}")
    print("  " + "-" * 98)

    for leg in ["FL", "FR", "BL", "BR"]:
        results = leg_shift_results[leg]
        avg_corr = {}
        avg_mae = {}
        for s in ["-2", "-1", "0", "1", "2"]:
            avg_corr[s] = float(np.mean([r["shift_correlations"][s] for r in results]))
            avg_mae[s] = float(np.mean([r["shift_mae_deg"][s] for r in results]))
        summary["average_shift_correlation_by_leg"][leg] = avg_corr
        summary["average_shift_mae_by_leg"][leg] = avg_mae
        print(f"  {leg:<6} | {avg_mae['-2']:>12.3f}°      | {avg_mae['-1']:>11.3f}°     | {avg_mae['0']:>13.3f}°     | {avg_mae['1']:>11.3f}°     | {avg_mae['2']:>12.3f}°")

    # Save output artifact
    out_dir = os.path.join(SCRIPTS_ROOT, "results", "h2")
    os.makedirs(out_dir, exist_ok=True)
    out_file = os.path.join(out_dir, "h2_timing_and_shifts_analysis.json")
    with open(out_file, "w") as fp:
        json.dump(summary, fp, indent=2)
    print(f"\nSaved timing & shift report to: {out_file}")

if __name__ == "__main__":
    analyze_timing_and_shifts()
