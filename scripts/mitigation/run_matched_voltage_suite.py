#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
scripts/run_matched_voltage_suite.py
====================================
Executes the matched-voltage actuator & observer characterization suite on ROSpug:
  Part 1: Step 0 duration sweep (D = 50 ms, +-21 PWM, 5 repeats x 2 directions)
          across all 4 calves (40 steps total), keeping all other joints at neutral.
  Part 2: Interleaved 20-Hz / 40-Hz dynamic wave & gait-replay tracking across
          all 4 calves (5 profiles/calf = 200 s active excitation).

Modes:
  --mode in_air              (load_label = "unloaded")
  --mode on_ground_standing  (load_label = "standing")
"""

import argparse
import json
import os
import sys
import time

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
SCRIPTS_ROOT = os.path.abspath(os.path.join(SCRIPT_DIR, ".."))
REPO_ROOT = os.path.abspath(os.path.join(SCRIPTS_ROOT, ".."))
BENCHMARKS_DIR = os.path.join(SCRIPTS_ROOT, "benchmarks")
for p in (SCRIPT_DIR, BENCHMARKS_DIR):
    if p not in sys.path:
        sys.path.insert(0, p)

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

import h1_hw_benchmark
import h1_optical_delay_test


CALF_LEGS = ["FL", "FR", "BL", "BR"]
WAVE_PROFILES = [
    "sine_f1.0_a0.12",
    "sine_f1.5_a0.12",
    "sine_f3.0_a0.12",
    "gait_replay_v137",
    "step_pos_0.10",
]


def read_battery_mv(board, attempts: int = 10):
    """Query STM32 battery voltage in millivolts with short retries."""
    if board is None:
        return None
    for _ in range(attempts):
        try:
            val = board.get_battery()
            if val is not None:
                return int(val)
        except Exception:
            pass
        time.sleep(0.1)
    return None


def hold_neutral_standing(board):
    """Move smoothly to neutral standing pose (set_position holds torque on all 12 servos)."""
    neutral_cmds = [
        [sid, pwm] for sid, pwm in sorted(h1_hw_benchmark.NEUTRAL_PWM.items())
    ]
    board.bus_servo_set_position(1.0, neutral_cmds)
    time.sleep(1.5)


def write_manifest(path: str, payload: dict):
    """Write session metadata atomically."""
    tmp_path = path + ".tmp"
    with open(tmp_path, "w") as f:
        json.dump(payload, f, indent=2)
        f.write("\n")
    os.replace(tmp_path, path)


def main():
    parser = argparse.ArgumentParser(
        description="Matched-Voltage Unloaded vs. Standing-Load Diagnostic Suite"
    )
    parser.add_argument(
        "--mode",
        required=True,
        choices=["in_air", "on_ground_standing"],
        help="Execution condition: in_air (unloaded) or on_ground_standing (standing)",
    )
    parser.add_argument(
        "--out-base",
        type=str,
        default="/home/hiwonder/pug/data/mitigation_suite",
        help="Base output directory on robot",
    )
    parser.add_argument(
        "--part2-only",
        action="store_true",
        help="Skip Part 1 Step 0 sweep and run only Part 2 dynamic wave suite",
    )
    parser.add_argument(
        "--mock",
        action="store_true",
        help="Run Part 2 in mock mode and skip hardware Step 0 calls (for offline test)",
    )
    args = parser.parse_args()

    mode = args.mode
    load_label = "unloaded" if mode == "in_air" else "standing"
    mode_dir = os.path.join(args.out_base, mode)
    step0_dir = os.path.join(mode_dir, "step0_d50")
    waves_dir = os.path.join(mode_dir, "waves")
    manifest_path = os.path.join(args.out_base, f"session_meta_{mode}.json")

    os.makedirs(step0_dir, exist_ok=True)
    os.makedirs(waves_dir, exist_ok=True)

    existing_manifest = {}
    if args.part2_only and os.path.isfile(manifest_path):
        try:
            with open(manifest_path, "r") as f:
                existing_manifest = json.load(f)
        except Exception:
            existing_manifest = {}

    board = None
    t_suite_start = time.monotonic()

    if not args.mock:
        if Board is None:
            print("ERROR: ros_robot_controller_sdk not found. Run on Jetson Nano.")
            sys.exit(1)
        board = Board()
        board.enable_reception()
        time.sleep(0.4)
        hold_neutral_standing(board)

    battery_mv_now = read_battery_mv(board, attempts=10) if not args.mock else None

    if args.part2_only and existing_manifest:
        manifest = dict(existing_manifest)
        manifest["battery_mv_part2_start"] = battery_mv_now
        manifest["part2_only_rerun"] = True
        manifest["status"] = "running_part2"
        battery_mv_start = manifest.get("battery_mv_start")
        battery_mv_mid = manifest.get("battery_mv_mid")
    else:
        battery_mv_start = battery_mv_now
        battery_mv_mid = None
        manifest = {
            "mode": mode,
            "load_label": load_label,
            "mock": bool(args.mock),
            "battery_mv_start": battery_mv_start,
            "battery_mv_mid": None,
            "battery_mv_end": None,
            "step0_dir": step0_dir,
            "waves_dir": waves_dir,
            "wave_profiles": WAVE_PROFILES,
            "calves": CALF_LEGS,
            "timestamp_start_iso": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
            "timestamp_end_iso": None,
            "elapsed_s": None,
            "status": "running",
        }
    write_manifest(manifest_path, manifest)

    print("=" * 75)
    print(f"  Matched-Voltage Diagnostic Suite | mode={mode} | load={load_label} | part2_only={args.part2_only}")
    print(f"  Current battery: {battery_mv_now} mV | Manifest: {manifest_path}")
    print("=" * 75)

    try:
        # Part 1: Matched-Voltage Step-Response Sweep (D = 50 ms, +-21 PWM, 5 repeats)
        if args.part2_only:
            print("\n[Part 1/2] Skipped (--part2-only); preserving existing step0_d50 logs.")
        elif not args.mock:
            print("\n[Part 1/2] Running Step 0 D=50ms sweep across all 4 calves...")
            for leg in CALF_LEGS:
                joint_name = f"{leg}_calf"
                h1_optical_delay_test.run_duration_sweep(
                    board,
                    joint_name=joint_name,
                    durations=[0.050],
                    step_delta_pwm=21,
                    repeats=5,
                    output_dir=step0_dir,
                )
            battery_mv_mid = read_battery_mv(board, attempts=10)
            manifest["battery_mv_mid"] = battery_mv_mid
            manifest["part1_completed_iso"] = time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime())
            write_manifest(manifest_path, manifest)
        else:
            print("\n[Part 1/2] Mock mode: skipping hardware Step 0 sweep.")

        # Part 2: Interleaved 20-Hz / 40-Hz Dynamic Wave & Gait-Replay Tracking
        print("\n[Part 2/2] Running interleaved 20Hz/40Hz wave suite across 4 calves...")
        for leg in CALF_LEGS:
            h1_hw_benchmark.run_benchmark(
                leg=leg,
                joint="calf",
                load=load_label,
                repeat=1,
                mock=args.mock,
                out_dir=waves_dir,
                board=board,
                profile_names=WAVE_PROFILES,
            )

        battery_mv_end = read_battery_mv(board, attempts=10) if not args.mock else None
        manifest["battery_mv_end"] = battery_mv_end
        manifest["timestamp_end_iso"] = time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime())
        manifest["elapsed_s"] = round(time.monotonic() - t_suite_start, 2)
        manifest["status"] = "completed"
        write_manifest(manifest_path, manifest)

        print("\n" + "=" * 75)
        print(f"  Suite Complete ({mode}) | Battery: {battery_mv_start} -> {battery_mv_mid} -> {battery_mv_end} mV")
        print(f"  Elapsed: {manifest['elapsed_s']} s | Saved manifest: {manifest_path}")
        print("=" * 75)
    finally:
        if board is not None:
            try:
                hold_neutral_standing(board)
            except Exception:
                pass
            try:
                board.close()
            except Exception:
                pass


if __name__ == "__main__":
    main()

