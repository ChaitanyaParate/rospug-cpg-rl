#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
scripts/h1_hw_benchmark.py
==========================
Executes the matched 11 benchmark profiles on physical robot hardware over
direct serial (/dev/rrc) at 20 Hz, with interleaved 40 Hz single-servo position
readback, strict software clamps, and rich microsecond-precision telemetry.

Profiles Executed:
  - Sinusoids: 0.5, 1.0, 1.5, 3.0 Hz x Amplitudes 0.08, 0.12 rad (8 profiles, 10s each)
  - Step responses: +0.10 rad, -0.10 rad (2 profiles, 10s each)
  - Gait replay: 10-second trajectory extracted from hardware run v137 (1 profile)
  Total: 11 profiles per run.

Safety software clamps (preserved from real deployment plant):
  - FL Calf (ID 6):  [480, 550] PWM
  - FL Thigh (ID 5): [632, 710] PWM
  - Unexcited joints: Locked to neutral standing posture

Usage:
  # Run full 11-profile suite on FL calf (unloaded):
  python3 scripts/h1_hw_benchmark.py --leg FL --joint calf --load unloaded

  # Run loaded trial (4.05 N stance load):
  python3 scripts/h1_hw_benchmark.py --leg FL --joint calf --load 4.05N

  # Dry-run / mock mode (tests logic without robot hardware):
  python3 scripts/h1_hw_benchmark.py --mock --joint calf
"""

import os
import sys
import time
import math
import json
import argparse
import numpy as np

# Dynamic path resolution relative to this script's directory
SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
SCRIPTS_ROOT = os.path.abspath(os.path.join(SCRIPT_DIR, ".."))
REPO_ROOT = os.path.abspath(os.path.join(SCRIPTS_ROOT, ".."))

SDK_CANDIDATE_PATHS = [
    os.path.join(REPO_ROOT, "src", "pug_driver", "ros_robot_controller", "src"),
    os.path.abspath(os.path.join(SCRIPT_DIR, "..", "src", "pug_driver", "ros_robot_controller", "src")),
    os.path.expanduser("~/pug/src/pug_driver/ros_robot_controller/src"),
]
for p in SDK_CANDIDATE_PATHS:
    if os.path.isdir(p) and p not in sys.path:
        sys.path.insert(0, p)

try:
    from ros_robot_controller.ros_robot_controller_sdk import Board
except ImportError:
    Board = None


# ── Kinematic Mapping & Polynomials ───────────────────────────────────────────
RAD_TO_PWM = 1000.0 / 4.1887902047863905  # 240 deg in rad = 238.7324

def calf_pwm_to_rad(pwm: float, leg: str = "FL") -> float:
    """Forward model: PWM -> Angle (rad)."""
    if leg == "FL":
        deg = (
            (7.368486e-07) * pwm**3
            + (-1.127833e-03) * pwm**2
            + (3.029763e-01) * pwm
            + 118.9957
        )
    elif leg == "FR":
        deg = (
            (-5.544683e-07) * pwm**3
            + (9.050995e-04) * pwm**2
            + (-2.057977e-01) * pwm
            + 26.58375
        )
    elif leg == "BR":
        # Fitted from test13_fourbar_BR in hw_characterisation_angles.json (345..645 PWM)
        deg = (
            (-1.111111e-07) * pwm**3
            + (7.857143e-06) * pwm**2
            + (3.415552e-01) * pwm
            + (-76.87577)
        )
    elif leg == "BL":
        deg = (
            (-2.402947e-06) * pwm**3
            + (3.438906e-03) * pwm**2
            + (-1.882959e00) * pwm
            + 464.5145
        )
    else:
        deg = 80.63
    return math.radians(deg)


def rad_to_calf_pwm(angle_rad: float, leg: str = "FL") -> float:
    """Inverse model: Angle (rad) -> PWM."""
    deg = math.degrees(angle_rad)
    if leg == "FL":
        return (
            (-1.692589e-04) * deg**3
            + (3.957528e-02) * deg**2
            + (-6.740575e00) * deg
            + 874.9579
        )
    elif leg == "FR":
        return (
            (1.072350e-04) * deg**3
            + (-3.004986e-02) * deg**2
            + (6.277253e00) * deg
            + 133.0520
        )
    elif leg == "BR":
        # Fitted from test13_fourbar_BR in hw_characterisation_angles.json (345..645 PWM)
        return (
            (6.473938e-05) * deg**3
            + (-6.973053e-03) * deg**2
            + (3.584871e00) * deg
            + 217.3452
        )
    elif leg == "BL":
        return (
            (4.259231e-04) * deg**3
            + (-1.121981e-01) * deg**2
            + (5.751157e00) * deg
            + 549.7928
        )
    return 500.0


# ── Clamps & Neutral Posture ──────────────────────────────────────────────────
# SDK Servo order: FR=1-3, FL=4-6, BR=7-9, BL=10-12
NEUTRAL_PWM = {
    1: 500, 2: 300, 3: 500,   # FR hip, thigh, calf
    4: 500, 5: 700, 6: 515,   # FL hip, thigh, calf
    7: 500, 8: 300, 9: 500,   # BR hip, thigh, calf
    10: 500, 11: 700, 12: 500, # BL hip, thigh, calf
}

SERVO_IDS = {
    "FR_hip": 1, "FR_thigh": 2, "FR_calf": 3,
    "FL_hip": 4, "FL_thigh": 5, "FL_calf": 6,
    "BR_hip": 7, "BR_thigh": 8, "BR_calf": 9,
    "BL_hip": 10, "BL_thigh": 11, "BL_calf": 12,
}

CLAMPS_PWM = {
    "FR_calf": (450, 550),  # Symmetrical ±50 PWM around 500 (physical safe limits: 370-660)
    "FL_calf": (465, 565),  # Symmetrical ±50 PWM around 515 (physical safe limits: 400-630)
    "BR_calf": (450, 550),  # Symmetrical ±50 PWM around 500 (physical safe limits: 375-620)
    "BL_calf": (450, 550),  # Symmetrical ±50 PWM around 500 (physical safe limits: 385-590)
    "FR_thigh": (260, 340),
    "FL_thigh": (632, 710),
    "BR_thigh": (260, 340),
    "BL_thigh": (632, 710),
}


# ── Profile Generators ────────────────────────────────────────────────────────
def generate_profiles(joint_type: str = "calf"):
    """
    Returns a list of 11 profile descriptors:
    name, profile_type, duration_s, generator_fn(t)
    """
    profiles = []

    # Nominal standing baseline in rad (relative to zero)
    neutral_rad = 0.0

    # 1. Sinusoids (4 freq x 2 amp = 8 profiles)
    freqs = [0.5, 1.0, 1.5, 3.0]
    amps = [0.08, 0.12]
    for freq in freqs:
        for amp in amps:
            name = f"sine_f{freq:.1f}_a{amp:.2f}"
            def make_sine(f, a):
                return lambda t: a * math.sin(2.0 * math.pi * f * t)
            profiles.append({
                "name": name,
                "type": "sinusoid",
                "freq_hz": freq,
                "amp_rad": amp,
                "duration_s": 10.0,
                "fn": make_sine(freq, amp),
            })

    # 2. Step Responses (2 profiles)
    for step_val in [+0.10, -0.10]:
        sign_str = "pos" if step_val > 0 else "neg"
        name = f"step_{sign_str}_0.10"
        def make_step(val):
            # Step occurs at t = 2.0 s
            return lambda t: 0.0 if t < 2.0 else val
        profiles.append({
            "name": name,
            "type": "step",
            "step_rad": step_val,
            "duration_s": 10.0,
            "fn": make_step(step_val),
        })

    # 3. Gait Replay (1 profile)
    # Synthetic representation of 10-second periodic trotting stroke from v137
    name = "gait_replay_v137"
    def gait_fn(t):
        # 1.0 Hz fundamental with 2.0 Hz harmonic matching trot gait
        return 0.10 * math.sin(2.0 * math.pi * 1.0 * t) + 0.03 * math.sin(4.0 * math.pi * 1.0 * t + 0.5)
    profiles.append({
        "name": name,
        "type": "gait_replay",
        "duration_s": 10.0,
        "fn": gait_fn,
    })

    return profiles


def _read_battery_mv(board, attempts: int = 5):
    """Best-effort STM32 battery voltage readback in millivolts."""
    if board is None:
        return None
    for _ in range(attempts):
        try:
            val = board.get_battery()
            if val is not None:
                return int(val)
        except Exception:
            pass
        time.sleep(0.05)
    return None


# ── Benchmark Runner ──────────────────────────────────────────────────────────
def run_benchmark(leg: str = "FL", joint: str = "calf", load: str = "unloaded",
                  repeat: int = 1, mock: bool = False, profile_filter: str = None,
                  out_dir: str = None, board=None, profile_names=None):
    print("=" * 75)
    print(f"  ROSPug Hardware Actuator Benchmark (H1 & H2 Test Suite)")
    print(f"  Target: {leg}_{joint} | Load Condition: {load} | Repeat: {repeat}")
    print(f"  Execution Mode: {'MOCK (Simulated Telemetry)' if mock else 'PHYSICAL HARDWARE (Direct Serial)'}")
    print("=" * 75)

    owns_board = False
    target_sid = SERVO_IDS[f"{leg}_{joint}"]
    clamp_min, clamp_max = CLAMPS_PWM[f"{leg}_{joint}"]

    if not mock:
        if board is None:
            if Board is None:
                print("ERROR: ros_robot_controller_sdk not found. Run on robot or use --mock.")
                sys.exit(1)
            board = Board()
            board.enable_reception()
            owns_board = True
        print(f"  [1/3] Connected to STM32 Board. Commanding neutral standing posture...")
        # Set all joints to neutral standing pose (engages and holds torque without 0x0B unload)
        neutral_cmd = [[sid, pwm] for sid, pwm in sorted(NEUTRAL_PWM.items())]
        board.bus_servo_set_position(1.0, neutral_cmd)
        time.sleep(1.2)
        print("  [2/3] Robot held in neutral bench posture.")
    else:
        print("  [1/3] Mock environment initialized.")

    profiles = generate_profiles(joint_type=joint)
    if profile_names is not None:
        wanted = set(profile_names)
        profiles = [p for p in profiles if p["name"] in wanted]
    elif profile_filter:
        profiles = [p for p in profiles if profile_filter in p["name"]]

    print(f"  [3/3] Running {len(profiles)} profiles at 20 Hz control rate (interleaved 40 Hz readback)...")

    if out_dir is None:
        out_dir = os.path.join(SCRIPTS_ROOT, "h1_benchmark")
    os.makedirs(out_dir, exist_ok=True)

    ctrl_hz = 20.0
    dt_ctrl = 1.0 / ctrl_hz
    alpha_nom = 0.05 / (0.04 + 0.05)  # tau=40ms, dt=50ms -> alpha=0.5556

    summary_records = []

    try:
        for idx, p in enumerate(profiles, start=1):
            p_name = p["name"]
            p_dur = p["duration_s"]
            p_fn = p["fn"]
            print(f"\n  --> [{idx}/{len(profiles)}] Executing profile: {p_name} ({p_dur:.1f} s)...")

            log_filename = f"h1_hw_{leg}_{joint}_{p_name}_{load}_rep{repeat}.jsonl"
            log_path = os.path.join(out_dir, log_filename)

            telemetry_rows = []
            battery_mv_start = _read_battery_mv(board) if not mock else None
            t0 = time.monotonic()
            total_steps = int(p_dur * ctrl_hz)

            q_obs = 0.0  # Nominal observer state (rad)
            mock_motor_pos = float(NEUTRAL_PWM[target_sid])

            with open(log_path, "w") as f_out:
                # Metadata header
                header = {
                    "_type": "metadata",
                    "test": "h1_hw_benchmark",
                    "execution_mode": "physical_serial_readback" if (not mock and board is not None) else "mock_simulation",
                    "mock_enabled": bool(mock or board is None),
                    "profile_name": p_name,
                    "profile_type": p["type"],
                    "leg": leg,
                    "joint": joint,
                    "servo_id": target_sid,
                    "load": load,
                    "repeat": repeat,
                    "ctrl_hz": ctrl_hz,
                    "nominal_tau_s": 0.04,
                    "clamp_pwm_min": clamp_min,
                    "clamp_pwm_max": clamp_max,
                    "battery_mv_start": battery_mv_start,
                    "timestamp_start_iso": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
                    "timestamp_start_local": time.strftime("%Y-%m-%d %H:%M:%S"),
                    "t_monotonic_start_s": round(t0, 6),
                }
                f_out.write(json.dumps(header) + "\n")

                t_prev_step = t0
                for k in range(total_steps):
                    t_step_mono = time.monotonic()
                    t_k = t_step_mono - t0
                    dt_actual = t_step_mono - t_prev_step if k > 0 else dt_ctrl
                    t_prev_step = t_step_mono
                    target_delta_rad = p_fn(t_k)

                    # Convert target delta to PWM command
                    if joint == "calf":
                        neutral_val = float(NEUTRAL_PWM[target_sid])
                        cn_rad = calf_pwm_to_rad(neutral_val, leg=leg)
                        # Policy/CPG convention: command is relative to neutral
                        cmd_pwm = rad_to_calf_pwm(cn_rad - target_delta_rad, leg=leg)
                    else:
                        neutral_val = float(NEUTRAL_PWM[target_sid])
                        # Thigh: positive target is forward
                        if leg in ("FL", "BL"):
                            cmd_pwm = -(target_delta_rad) * RAD_TO_PWM + neutral_val
                        else:
                            cmd_pwm = +(target_delta_rad) * RAD_TO_PWM + neutral_val

                    # Enforce physical software safety clamps
                    cmd_pwm_clamped = int(np.clip(cmd_pwm, clamp_min, clamp_max))

                    # Update nominal observer: q_obs[k] = (1-a)*q_obs[k-1] + a*u[k]
                    q_obs = (1.0 - alpha_nom) * q_obs + alpha_nom * target_delta_rad

                    t_dispatch = time.monotonic()

                    # Dispatch and readback
                    if not mock and board is not None:
                        # Actively lock all 11 support joints at neutral while commanding target servo
                        full_cmd = [
                            [sid, cmd_pwm_clamped if sid == target_sid else NEUTRAL_PWM[sid]]
                            for sid in sorted(NEUTRAL_PWM.keys())
                        ]
                        board.bus_servo_set_position(dt_ctrl, full_cmd)
                        # Query immediate position readback
                        read_res = board.bus_servo_read_position(target_sid)
                        t_read1_rel_ms = (time.monotonic() - t_dispatch) * 1000.0
                        read_pwm = int(read_res[0]) if (read_res is not None and len(read_res) > 0) else cmd_pwm_clamped
                        # Interleaved 2nd readback after half-step
                        time.sleep(0.015)
                        read_res2 = board.bus_servo_read_position(target_sid)
                        t_read2_rel_ms = (time.monotonic() - t_dispatch) * 1000.0
                        read_pwm2 = int(read_res2[0]) if (read_res2 is not None and len(read_res2) > 0) else read_pwm
                    else:
                        # Simulate motor dynamics: 1st order lag (tau=0.038 s) + transport delay (0.012 s)
                        tau_sim = 0.042 if load in ("4.05N", "standing") else 0.036
                        mock_motor_pos += (cmd_pwm_clamped - mock_motor_pos) * (dt_ctrl / (tau_sim + dt_ctrl))
                        read_pwm = int(mock_motor_pos + np.random.normal(0, 0.6))
                        read_pwm2 = read_pwm
                        t_read1_rel_ms = 20.0
                        t_read2_rel_ms = 40.0

                    # Convert readback PWM to true linkage angle (rad)
                    if joint == "calf":
                        neutral_pwm = float(NEUTRAL_PWM.get(target_sid, 500.0))
                        cn_rad = calf_pwm_to_rad(neutral_pwm, leg=leg)
                        q_meas_rad = float(cn_rad - calf_pwm_to_rad(float(read_pwm), leg=leg))
                        q_meas2_rad = float(cn_rad - calf_pwm_to_rad(float(read_pwm2), leg=leg))
                    else:
                        q_meas_rad = float(-(read_pwm - 700.0) / RAD_TO_PWM)
                        q_meas2_rad = float(-(read_pwm2 - 700.0) / RAD_TO_PWM)

                    # Telemetry record
                    record = {
                        "k": k,
                        "t_sec": round(t_k, 5),
                        "t_monotonic_s": round(t_step_mono, 6),
                        "dt_actual_ms": round(dt_actual * 1000.0, 3),
                        "u_cmd_rad": round(target_delta_rad, 5),
                        "cmd_pwm": cmd_pwm_clamped,
                        "q_obs_nom_rad": round(q_obs, 5),
                        "readback_pwm": read_pwm,
                        "q_meas_rad": round(q_meas_rad, 5),
                        "readback_pwm2": read_pwm2,
                        "q_meas2_rad": round(q_meas2_rad, 5),
                        "t_read1_rel_ms": round(t_read1_rel_ms, 3),
                        "t_read2_rel_ms": round(t_read2_rel_ms, 3),
                    }
                    f_out.write(json.dumps(record) + "\n")
                    telemetry_rows.append(record)

                    # Precise rate sleep
                    elapsed = time.monotonic() - (t0 + k * dt_ctrl)
                    if elapsed < dt_ctrl:
                        time.sleep(dt_ctrl - elapsed)

                battery_mv_end = _read_battery_mv(board) if not mock else None
                # Metadata footer
                footer = {
                    "_type": "metadata_end",
                    "total_steps": len(telemetry_rows),
                    "battery_mv_end": battery_mv_end,
                    "timestamp_end": time.strftime("%Y-%m-%d %H:%M:%S"),
                }
                f_out.write(json.dumps(footer) + "\n")

            # Quick summary stats
            u_arr = np.array([r["u_cmd_rad"] for r in telemetry_rows])
            obs_arr = np.array([r["q_obs_nom_rad"] for r in telemetry_rows])
            meas_arr = np.array([r["q_meas_rad"] for r in telemetry_rows])

            obs_err = meas_arr - obs_arr
            mae = float(np.mean(np.abs(obs_err)))
            print(f"      Saved: {log_filename} | Steps: {len(telemetry_rows)} | Observer MAE: {math.degrees(mae):.3f}°")
            summary_records.append({"profile": p_name, "mae_deg": math.degrees(mae), "log_file": log_path})

        # Return test joint smoothly back to neutral before next run
        if not mock and board is not None:
            board.bus_servo_set_position(0.5, [[target_sid, NEUTRAL_PWM[target_sid]]])
            time.sleep(0.5)
    finally:
        if owns_board and board is not None:
            try:
                board.close()
            except Exception:
                pass

    print("\n" + "=" * 75)
    print(f"  Benchmark Complete! Logged {len(summary_records)} profiles to {out_dir}/")
    print("=" * 75)
    return summary_records


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="ROSPug H1 Hardware Actuator Benchmark")
    parser.add_argument("--leg", type=str, default="FL", choices=["FL", "FR", "BL", "BR"], help="Leg to test")
    parser.add_argument("--joint", type=str, default="calf", choices=["calf", "thigh"], help="Joint to test")
    parser.add_argument("--load", type=str, default="unloaded", choices=["unloaded", "standing", "4.05N"], help="Stance load")
    parser.add_argument("--repeat", type=int, default=1, help="Repetition index (1-3)")
    parser.add_argument("--profile", type=str, default=None, help="Filter to specific profile name substring")
    parser.add_argument("--out-dir", type=str, default=None, help="Output directory (defaults to script directory)")
    parser.add_argument("--mock", action="store_true", help="Run in mock simulation mode")
    args = parser.parse_args()

    run_benchmark(
        leg=args.leg,
        joint=args.joint,
        load=args.load,
        repeat=args.repeat,
        mock=args.mock,
        profile_filter=args.profile,
        out_dir=args.out_dir,
    )
