#!/usr/bin/env python3
"""
Step 0: Optical Ground-Truth Delay & Move Duration Sweep Test for ROSpug (RSS 2027)

Objectives:
  1. Measure physical command-to-link motion onset time using high-speed 240 fps camera + LED flash.
  2. Sweep move duration D in {10, 25, 50, 100} ms to determine whether the apparent 90 ms lag
     is an unmodeled physical pole or a software-commanded firmware interpolation ramp.
  3. Concurrently poll joint register position at maximum rate during the step to directly
     measure register-to-motion lag.
  4. Log high-resolution host monotonic timestamps for GPIO trigger, serial write, and UART flush.

Hardware:
  - Jetson Nano running ROSpug robot controller.
  - Calf servos: FL (ID 1), FR (ID 10), BL (ID 9), BR (ID 11) or mapped IDs.
"""

import os
import sys
import time
import json
import argparse
import numpy as np

# Dynamic path resolution for SDK
SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
SDK_CANDIDATE_PATHS = [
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
    print(f"Error: Unable to import Board from candidate paths: {SDK_CANDIDATE_PATHS}")
    sys.exit(1)

# Verified Hardware Servo Mapping & Safe Neutral Postures
CALF_CONFIG = {
    "FL": {"id": 6, "neutral": 515, "clamps": (465, 565)},
    "FR": {"id": 3, "neutral": 500, "clamps": (450, 550)},
    "BR": {"id": 9, "neutral": 500, "clamps": (450, 550)},
    "BL": {"id": 12, "neutral": 500, "clamps": (450, 550)},
}


def run_duration_sweep(board, joint_name="FL", durations=[0.010, 0.025, 0.050, 0.100], 
                       step_delta_pwm=21, repeats=5, output_dir="data/step0_duration_sweep"):
    """
    Executes a duration sweep step-response test.
    
    Args:
        board: Initialized Board instance.
        joint_name: Name of joint to test ("FL", "FR", "BL", "BR").
        durations: List of durations in seconds (e.g., [0.010, 0.025, 0.050, 0.100]).
        step_delta_pwm: Amplitude of step in raw PWM ticks (~0.10 rad ≈ 21 ticks).
        repeats: Number of repetitions per condition.
        output_dir: Directory to store JSONL telemetry files.
    """
    os.makedirs(output_dir, exist_ok=True)
    cfg = CALF_CONFIG.get(joint_name, CALF_CONFIG["FL"])
    servo_id = cfg["id"]
    neutral_pwm = cfg["neutral"]
    c_min, c_max = cfg["clamps"]
    
    print(f"================================================================================")
    print(f"Starting Step 0 Duration Sweep on {joint_name} (Servo ID {servo_id})")
    print(f"Neutral PWM: {neutral_pwm} | Clamps: ({c_min}, {c_max})")
    print(f"Durations: {[int(d*1000) for d in durations]} ms | Repeats: {repeats}")
    print(f"Output directory: {output_dir}")
    print(f"================================================================================")

    # Move all servos to safe neutral first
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
                    f"step0_{joint_name}_d{d_ms:03d}ms_{dir_str}_rep{rep:02d}.jsonl"
                )
                print(f"Executing: d={d_ms}ms, dir={dir_str}, rep={rep}/{repeats} -> {os.path.basename(log_filename)}")

                # Reset to neutral before step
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
                # LED ID 1 on controller board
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
                step_dispatched = True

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
                    "joint": joint_name,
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

                # Short rest
                time.sleep(0.2)

    # Return to neutral at end
    print("Duration sweep completed. Returning joint to neutral.")
    board.bus_servo_set_position(1.0, [[servo_id, neutral_pwm]])
    time.sleep(1.0)


def main():
    parser = argparse.ArgumentParser(description="Step 0 Optical Delay & Duration Sweep Test")
    parser.add_argument("--joint", type=str, default="FL", choices=["FL", "FR", "BL", "BR", "ALL"],
                        help="Joint to test (default: FL)")
    parser.add_argument("--repeats", type=int, default=5, help="Repeats per condition (default: 5)")
    parser.add_argument("--outdir", type=str, default="data/step0_duration_sweep", 
                        help="Output directory for telemetry")
    args = parser.parse_args()

    print("Connecting to robot controller board...")
    board = Board()
    board.enable_reception()
    time.sleep(0.5)

    try:
        durations = [0.010, 0.025, 0.050, 0.100]
        if args.joint == "ALL":
            for j in ["FL", "FR", "BL", "BR"]:
                run_duration_sweep(board, joint_name=j, durations=durations, 
                                   repeats=args.repeats, output_dir=args.outdir)
        else:
            run_duration_sweep(board, joint_name=args.joint, durations=durations, 
                               repeats=args.repeats, output_dir=args.outdir)
    finally:
        print("Closing controller connection...")
        board.close()
        print("Done.")


if __name__ == "__main__":
    main()
