#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
scripts/run_backlash_3cycle.py
==============================
3-Cycle Pushrod Linkage Backlash & Servo Deadband Measurement (Python 3.6+ compatible).

Holds all 12 servos in neutral posture on the bench (robot suspended in air),
steps the target calf through 5 PWM setpoints across 3 full ascending + descending
cycles, logs both the internal servo potentiometer readback (`read_pwm`) and the
user-entered external clinometer/protractor angle (`output_deg`), and computes
multi-cycle repeatability (mean +- SD hysteresis and servo pot deadband).

Usage on robot:
  python3 /home/hiwonder/pug/scripts/run_backlash_3cycle.py --leg FL --cycles 3
  python3 /home/hiwonder/pug/scripts/run_backlash_3cycle.py --leg BR --cycles 3
"""

import argparse
import json
import math
import os
import sys
import time
import numpy as np

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
REPO_ROOT = os.path.abspath(os.path.join(SCRIPT_DIR, "..", ".."))
SDK_CANDIDATE_PATHS = [
    os.path.join(REPO_ROOT, "src", "pug_driver", "ros_robot_controller", "src"),
    "/home/hiwonder/pug/src/pug_driver/ros_robot_controller/src",
]
for p in SDK_CANDIDATE_PATHS:
    if os.path.isdir(p) and p not in sys.path:
        sys.path.insert(0, p)

try:
    from ros_robot_controller.ros_robot_controller_sdk import Board
except ImportError:
    Board = None


NEUTRAL_PWM = {
    1: 500, 2: 300, 3: 500,
    4: 500, 5: 700, 6: 515,
    7: 500, 8: 300, 9: 500,
    10: 500, 11: 700, 12: 500,
}

CALF_CONFIGS = {
    # Sub-sampled 5-point Test 13 grids covering full walking + bench range
    "FL": {"id": 6,  "pwms": [420, 470, 520, 570, 620]},
    "FR": {"id": 3,  "pwms": [390, 440, 490, 540, 590]},
    "BL": {"id": 12, "pwms": [400, 450, 500, 550, 600]},
    "BR": {"id": 9,  "pwms": [395, 445, 495, 545, 595]},
}


def prompt_angle(prompt_text: str) -> float:
    while True:
        val_str = input(prompt_text).strip()
        try:
            return float(val_str)
        except ValueError:
            print("    Invalid number, please enter angle in degrees (e.g. 76.5):")


def read_pos_median(board, sid: int, samples: int = 3):
    vals = []
    for _ in range(samples):
        res = board.bus_servo_read_position(sid)
        if res is not None and len(res) > 0:
            vals.append(int(res[0]))
        time.sleep(0.02)
    return int(round(float(np.median(vals)))) if vals else None


def move_and_settle(board, sid: int, pwm: int, duration_s: float = 0.8):
    full_cmd = [[s, pwm if s == sid else NEUTRAL_PWM[s]] for s in sorted(NEUTRAL_PWM.keys())]
    board.bus_servo_set_position(duration_s, full_cmd)
    time.sleep(duration_s + 0.35)


def main():
    parser = argparse.ArgumentParser(description="3-Cycle Four-Bar Backlash Check")
    parser.add_argument("--leg", required=True, choices=["FL", "FR", "BL", "BR"])
    parser.add_argument("--cycles", type=int, default=3)
    parser.add_argument(
        "--out-dir",
        type=str,
        default="/home/hiwonder/pug/data/mitigation_suite/backlash_3cycle",
    )
    args = parser.parse_args()

    if Board is None:
        print("ERROR: ros_robot_controller_sdk not found. Run on robot.")
        sys.exit(1)

    cfg = CALF_CONFIGS[args.leg]
    sid = cfg["id"]
    pwms = cfg["pwms"]
    os.makedirs(args.out_dir, exist_ok=True)
    out_path = os.path.join(args.out_dir, f"backlash_{args.leg}_3cycle.json")

    board = Board()
    board.enable_reception()
    time.sleep(0.4)

    print("=" * 72)
    print(f"  3-Cycle Pushrod Backlash Check: {args.leg}_calf (ID {sid})")
    print(f"  PWM Grid: {pwms} | Cycles: {args.cycles}")
    print("  Ensure robot is suspended in air and clinometer/protractor is mounted.")
    print("=" * 72)

    # Pre-position all 12 joints to neutral
    neutral_cmd = [[s, NEUTRAL_PWM[s]] for s in sorted(NEUTRAL_PWM.keys())]
    board.bus_servo_set_position(1.0, neutral_cmd)
    time.sleep(1.3)

    cycles_data = []
    try:
        for cyc in range(1, args.cycles + 1):
            print(f"\n--- Cycle {cyc}/{args.cycles} ({args.leg}) ---")
            # Approach lowest point from below (safety pre-approach)
            move_and_settle(board, sid, pwms[0] - 25, duration_s=0.6)

            asc_deg = []
            asc_read_pwm = []
            print(f"  [Ascending {pwms[0]} -> {pwms[-1]}]")
            for u in pwms:
                move_and_settle(board, sid, u, duration_s=0.7)
                rb = read_pos_median(board, sid)
                deg = prompt_angle(f"    Cyc {cyc} ASC cmd={u:3d} (reg={rb}) -> Angle (deg): ")
                asc_deg.append(deg)
                asc_read_pwm.append(rb)

            # Approach highest point from above so descending pass reverses backlash cleanly
            move_and_settle(board, sid, pwms[-1] + 25, duration_s=0.5)

            desc_deg_rev = []
            desc_read_rev = []
            print(f"  [Descending {pwms[-1]} -> {pwms[0]}]")
            for u in reversed(pwms):
                move_and_settle(board, sid, u, duration_s=0.7)
                rb = read_pos_median(board, sid)
                deg = prompt_angle(f"    Cyc {cyc} DESC cmd={u:3d} (reg={rb}) -> Angle (deg): ")
                desc_deg_rev.append(deg)
                desc_read_rev.append(rb)

            desc_deg = list(reversed(desc_deg_rev))
            desc_read_pwm = list(reversed(desc_read_rev))
            hyst = [abs(a - d) for a, d in zip(asc_deg, desc_deg)]
            reg_hyst = [
                abs(a - d) if (a is not None and d is not None) else None
                for a, d in zip(asc_read_pwm, desc_read_pwm)
            ]

            cycles_data.append(
                {
                    "cycle": cyc,
                    "pwms": pwms,
                    "asc_deg": asc_deg,
                    "desc_deg": desc_deg,
                    "abs_gap_deg": hyst,
                    "max_gap_deg": max(hyst),
                    "mean_gap_deg": round(float(np.mean(hyst)), 3),
                    "asc_read_pwm": asc_read_pwm,
                    "desc_read_pwm": desc_read_pwm,
                    "reg_gap_pwm": reg_hyst,
                }
            )
            print(
                f"  Cycle {cyc} done: gaps={[round(x,2) for x in hyst]} deg "
                f"(mean={np.mean(hyst):.2f}°, max={max(hyst):.2f}°)"
            )
    finally:
        board.bus_servo_set_position(1.0, neutral_cmd)
        time.sleep(1.0)
        board.close()

    # Aggregate statistics across all cycles
    gap_mat = np.array([c["abs_gap_deg"] for c in cycles_data], dtype=float)
    per_pwm_mean = np.mean(gap_mat, axis=0)
    per_pwm_sd = np.std(gap_mat, axis=0, ddof=1) if args.cycles > 1 else np.zeros(len(pwms))
    max_per_cycle = [c["max_gap_deg"] for c in cycles_data]
    all_gaps = gap_mat.flatten()

    summary = {
        "leg": args.leg,
        "servo_id": sid,
        "pwms": pwms,
        "n_cycles": len(cycles_data),
        "cycles": cycles_data,
        "per_pwm_gap_mean_deg": [round(float(x), 3) for x in per_pwm_mean],
        "per_pwm_gap_sd_deg": [round(float(x), 3) for x in per_pwm_sd],
        "overall_gap_mean_deg": round(float(np.mean(all_gaps)), 3),
        "overall_gap_sd_deg": round(float(np.std(all_gaps, ddof=1)), 3) if len(all_gaps) > 1 else 0.0,
        "cycle_max_gap_mean_deg": round(float(np.mean(max_per_cycle)), 3),
        "cycle_max_gap_sd_deg": round(float(np.std(max_per_cycle, ddof=1)), 3) if len(max_per_cycle) > 1 else 0.0,
        "timestamp_iso": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
    }
    with open(out_path, "w") as fp:
        json.dump(summary, fp, indent=2)
        fp.write("\n")

    print("\n" + "=" * 72)
    print(f"  3-CYCLE BACKLASH SUMMARY ({args.leg})")
    print(f"  Overall |asc - desc| : {summary['overall_gap_mean_deg']:.2f} +- {summary['overall_gap_sd_deg']:.2f} deg")
    print(f"  Per-cycle max gap    : {summary['cycle_max_gap_mean_deg']:.2f} +- {summary['cycle_max_gap_sd_deg']:.2f} deg")
    print(f"  Per-PWM mean +- SD   : {list(zip(pwms, summary['per_pwm_gap_mean_deg'], summary['per_pwm_gap_sd_deg']))}")
    print(f"  Saved -> {out_path}")
    print("=" * 72)


if __name__ == "__main__":
    main()
