#!/usr/bin/env python3
"""
Step 0: Optical Ground-Truth Delay & Move Duration Sweep Test for ROSpug (RSS 2027)

Objectives:
  1. Measure physical command-to-link motion onset time using high-speed 240 fps camera + LED flash.
  2. Sweep move duration D in {10, 25, 50, 100} ms across ALL 12 SERVOS (Hips, Thighs, Calves)
     to determine whether the apparent 90 ms lag is an unmodeled physical pole or a software-commanded
     firmware interpolation ramp.
  3. Concurrently poll joint register position at maximum rate during the step to directly
     measure register-to-motion lag.
  4. Log high-resolution host monotonic timestamps for GPIO trigger, serial write, and UART flush.

Hardware:
  - Jetson Nano running ROSpug robot controller.
  - All 12 digital bus servos (FR: 1-3, FL: 4-6, BR: 7-9, BL: 10-12).
"""

import os
import sys
import time
import json
import argparse
import numpy as np

# Dynamic path resolution for SDK
SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
REPO_ROOT = os.path.abspath(os.path.join(SCRIPT_DIR, "..", ".."))
SDK_CANDIDATE_PATHS = [
    os.path.join(REPO_ROOT, "src", "pug_driver", "ros_robot_controller", "src"),
    os.path.abspath(os.path.join(SCRIPT_DIR, "..", "src", "pug_driver", "ros_robot_controller", "src")),
    os.path.abspath(os.path.join(SCRIPT_DIR, "src", "pug_driver", "ros_robot_controller", "src")),
    "/home/hiwonder/pug/src/pug_driver/ros_robot_controller/src",
]
for p in SDK_CANDIDATE_PATHS:
    if os.path.isdir(p) and p not in sys.path:
        sys.path.insert(0, p)

try:
    from ros_robot_controller.ros_robot_controller_sdk import Board
except ImportError:
    Board = None


# Verified Hardware Servo Mapping & Safe Neutral Postures for ALL 12 SERVOS
# SDK Servo order: FR=1-3, FL=4-6, BR=7-9, BL=10-12
ALL_SERVO_CONFIG = {
    # ── Calves (4-bar linkage mechanism, non-linear) ──
    "FL_calf":  {"id": 6,  "neutral": 515, "clamps": (465, 565), "type": "calf"},
    "FR_calf":  {"id": 3,  "neutral": 500, "clamps": (450, 550), "type": "calf"},
    "BR_calf":  {"id": 9,  "neutral": 500, "clamps": (450, 550), "type": "calf"},
    "BL_calf":  {"id": 12, "neutral": 500, "clamps": (450, 550), "type": "calf"},

    # ── Thighs (direct-drive sagittal rotation) ──
    # Note: Right thighs neutral=300 (range 260-340); Left thighs neutral=700 (range 660-740)
    "FL_thigh": {"id": 5,  "neutral": 700, "clamps": (660, 740), "type": "thigh"},
    "FR_thigh": {"id": 2,  "neutral": 300, "clamps": (260, 340), "type": "thigh"},
    "BR_thigh": {"id": 8,  "neutral": 300, "clamps": (260, 340), "type": "thigh"},
    "BL_thigh": {"id": 11, "neutral": 700, "clamps": (660, 740), "type": "thigh"},

    # ── Hips (direct-drive lateral abduction/adduction) ──
    "FL_hip":   {"id": 4,  "neutral": 500, "clamps": (460, 540), "type": "hip"},
    "FR_hip":   {"id": 1,  "neutral": 500, "clamps": (460, 540), "type": "hip"},
    "BR_hip":   {"id": 7,  "neutral": 500, "clamps": (460, 540), "type": "hip"},
    "BL_hip":   {"id": 10, "neutral": 500, "clamps": (460, 540), "type": "hip"},
}

# Aliases for backward compatibility:
LEGACY_ALIASES = {
    "FL": "FL_calf",
    "FR": "FR_calf",
    "BR": "BR_calf",
    "BL": "BL_calf",
}

GROUP_CALVES = ["FL_calf", "FR_calf", "BL_calf", "BR_calf"]
GROUP_THIGHS = ["FL_thigh", "FR_thigh", "BL_thigh", "BR_thigh"]
GROUP_HIPS   = ["FL_hip", "FR_hip", "BL_hip", "BR_hip"]
GROUP_ALL    = GROUP_HIPS + GROUP_THIGHS + GROUP_CALVES


def run_duration_sweep(board, joint_name="FL_calf", durations=[0.010, 0.025, 0.050, 0.100], 
                       step_delta_pwm=21, repeats=5, output_dir="data/step0_duration_sweep"):
    """
    Executes a duration sweep step-response test on a designated servo.
    
    Args:
        board: Initialized Board instance.
        joint_name: Name of joint to test (e.g., "FL_calf", "FR_thigh", "BL_hip").
        durations: List of durations in seconds (e.g., [0.010, 0.025, 0.050, 0.100]).
        step_delta_pwm: Amplitude of step in raw PWM ticks (~0.10 rad ≈ 21 ticks).
        repeats: Number of repetitions per condition.
        output_dir: Directory to store JSONL telemetry files.
    """
    resolved_name = LEGACY_ALIASES.get(joint_name, joint_name)
    if resolved_name not in ALL_SERVO_CONFIG:
        raise ValueError(f"Unknown joint name: {joint_name}. Choose from {list(ALL_SERVO_CONFIG.keys())}")

    os.makedirs(output_dir, exist_ok=True)
    cfg = ALL_SERVO_CONFIG[resolved_name]
    servo_id = cfg["id"]
    neutral_pwm = cfg["neutral"]
    c_min, c_max = cfg["clamps"]
    joint_type = cfg["type"]
    
    print(f"================================================================================")
    print(f"Starting Step 0 Duration Sweep on {resolved_name} (Servo ID {servo_id}, Type: {joint_type.upper()})")
    print(f"Neutral PWM: {neutral_pwm} | Clamps: ({c_min}, {c_max}) | Step: ±{step_delta_pwm} ticks (~0.10 rad)")
    print(f"Durations: {[int(d*1000) for d in durations]} ms | Repeats: {repeats}")
    print(f"Output directory: {output_dir}")
    print(f"================================================================================")

    # Move all 12 servos to standing neutral first
    print("Pre-positioning all 12 servos to standing neutral...")
    neutral_cmds = [
        [1, 500], [2, 300], [3, 500],
        [4, 500], [5, 700], [6, 515],
        [7, 500], [8, 300], [9, 500],
        [10, 500], [11, 700], [12, 500]
    ]
    board.bus_servo_set_position(1.0, neutral_cmds)
    time.sleep(1.5)

    for d in durations:
        d_ms = int(d * 1000)
        for direction in [+1, -1]:
            dir_str = "pos" if direction > 0 else "neg"
            raw_target = neutral_pwm + direction * step_delta_pwm
            target_pwm = max(c_min, min(c_max, raw_target))

            for rep in range(1, repeats + 1):
                log_filename = os.path.join(
                    output_dir, 
                    f"step0_{resolved_name}_d{d_ms:03d}ms_{dir_str}_rep{rep:02d}.jsonl"
                )
                print(f"Executing: {resolved_name} d={d_ms}ms, dir={dir_str}, rep={rep}/{repeats} -> {os.path.basename(log_filename)}")

                # Reset joint to neutral before step
                board.bus_servo_set_position(0.5, [[servo_id, neutral_pwm]])
                time.sleep(0.8)

                # Prepare recording
                telemetry_records = []
                
                # Baseline resting read
                init_read = board.bus_servo_read_position(servo_id)
                init_pwm = int(init_read[0]) if init_read is not None else neutral_pwm

                # Dispatch Step Command with Synchronized LED Trigger
                # Step 1: Record pre-command monotonic time
                t_prep = time.monotonic()
                
                # Step 2: Trigger LED flash on STM32 controller (50 ms pulse)
                board.set_led(0.05, 0.05, repeat=1, led_id=1)
                t_led_dispatched = time.monotonic()

                # Step 3: Write bus servo command with target duration
                t_serial_write_start = time.monotonic()
                board.bus_servo_set_position(d, [[servo_id, target_pwm]])
                
                # Step 4: Flush serial port to ensure bytes leave UART FIFO
                board.port.flush()
                t_dispatch = time.monotonic()

                # High-Rate Register Readback Loop for 350 ms following dispatch
                t_end = t_dispatch + 0.350

                while time.monotonic() < t_end:
                    t_read_req = time.monotonic()
                    read_res = board.bus_servo_read_position(servo_id)
                    t_read_resp = time.monotonic()
                    
                    if read_res is not None:
                        current_pwm = int(read_res[0])
                    else:
                        current_pwm = None

                    telemetry_records.append({
                        "t_rel_ms": (t_read_resp - t_dispatch) * 1000.0,
                        "t_req_mono": t_read_req,
                        "t_resp_mono": t_read_resp,
                        "read_pwm": current_pwm,
                        "cmd_pwm": target_pwm,
                        "duration_ms": d_ms,
                    })

                # Write record to file
                metadata = {
                    "test": "step0_optical_duration_sweep",
                    "joint": resolved_name,
                    "joint_type": joint_type,
                    "servo_id": servo_id,
                    "duration_s": d,
                    "duration_ms": d_ms,
                    "direction": dir_str,
                    "step_delta_pwm": step_delta_pwm,
                    "initial_pwm": init_pwm,
                    "target_pwm": target_pwm,
                    "t_prep_mono": t_prep,
                    "t_led_mono": t_led_dispatched,
                    "t_write_start_mono": t_serial_write_start,
                    "t_dispatch_mono": t_dispatch,
                    "delta_led_to_dispatch_ms": (t_dispatch - t_led_dispatched) * 1000.0,
                    "num_samples": len(telemetry_records),
                }

                with open(log_filename, "w") as f:
                    f.write(json.dumps({"_metadata": metadata}) + "\n")
                    for rec in telemetry_records:
                        f.write(json.dumps(rec) + "\n")

                # Short rest between trials
                time.sleep(0.2)

    # Return to neutral at end
    print(f"Duration sweep completed on {resolved_name}. Returning joint to neutral.")
    board.bus_servo_set_position(1.0, [[servo_id, neutral_pwm]])
    time.sleep(1.0)


def main():
    CHOICES = list(ALL_SERVO_CONFIG.keys()) + list(LEGACY_ALIASES.keys()) + ["ALL", "CALVES", "THIGHS", "HIPS"]
    parser = argparse.ArgumentParser(description="Step 0 Optical Delay & Duration Sweep Test for All 12 Servos")
    parser.add_argument("--joint", type=str, default="ALL", choices=CHOICES,
                        help="Joint or group to test: ALL, CALVES, THIGHS, HIPS, or specific joint name (default: ALL)")
    parser.add_argument("--repeats", type=int, default=5, help="Repeats per condition (default: 5)")
    parser.add_argument("--outdir", type=str, default="data/step0_duration_sweep", 
                        help="Output directory for telemetry")
    args = parser.parse_args()

    if Board is None:
        print("ERROR: ros_robot_controller Board SDK not available on this host.")
        print("Run this script directly on the Jetson Nano robot hardware: hiwonder@192.168.149.1")
        sys.exit(1)

    print("Connecting to robot controller board...")
    board = Board()
    board.enable_reception()
    time.sleep(0.5)


    try:
        durations = [0.010, 0.025, 0.050, 0.100]

        if args.joint == "ALL":
            target_joints = GROUP_ALL
        elif args.joint == "CALVES":
            target_joints = GROUP_CALVES
        elif args.joint == "THIGHS":
            target_joints = GROUP_THIGHS
        elif args.joint == "HIPS":
            target_joints = GROUP_HIPS
        else:
            resolved = LEGACY_ALIASES.get(args.joint, args.joint)
            target_joints = [resolved]

        print(f"Selected {len(target_joints)} joints to test: {target_joints}")
        for j in target_joints:
            run_duration_sweep(board, joint_name=j, durations=durations, 
                               repeats=args.repeats, output_dir=args.outdir)
    finally:
        print("Closing controller connection...")
        board.close()
        print("Done.")


if __name__ == "__main__":
    main()
