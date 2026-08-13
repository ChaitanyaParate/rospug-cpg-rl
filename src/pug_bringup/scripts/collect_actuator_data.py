"""
collect_actuator_data.py  —  One-leg-at-a-time actuator data collection.

Usage:
    python3 collect_actuator_data.py --leg FR
    python3 collect_actuator_data.py --leg FL
    python3 collect_actuator_data.py --leg BR
    python3 collect_actuator_data.py --leg BL

After all 4 runs, merge with:
    python3 collect_actuator_data.py --merge
"""

import argparse
import json
import math
import threading
import time

import numpy as np
import rospy
from ros_robot_controller.ros_robot_controller_sdk import Board

# ── Servo layout ──────────────────────────────────────────────────────────────
#  Each leg: [hip_id, thigh_id, calf_id]
LEG_SERVO_IDS = {
    "FR": [1,  2,  3],
    "FL": [4,  5,  6],
    "BR": [7,  8,  9],
    "BL": [10, 11, 12],
}

# ── Per-joint URDF limits (rad) ───────────────────────────────────────────────
JOINT_LIMITS = {
    1:  (-0.6,  0.6),   # FR_hip
    2:  (-1.2,  1.2),   # FR_thigh
    3:  (-1.5,  1.5),   # FR_calf
    4:  (-0.6,  0.6),   # FL_hip
    5:  (-1.2,  1.2),   # FL_thigh
    6:  (-1.5,  1.5),   # FL_calf
    7:  (-0.6,  0.6),   # BR_hip
    8:  (-1.2,  1.2),   # BR_thigh
    9:  (-1.5,  1.5),   # BR_calf
    10: (-0.6,  0.6),   # BL_hip
    11: (-1.2,  1.2),   # BL_thigh
    12: (-1.5,  1.5),   # BL_calf
}

HZ = 30
DT = 1.0 / HZ


# ── Unit conversions ──────────────────────────────────────────────────────────

def rad_to_raw(sid: int, rad: float) -> int:
    RAD_TO_PWM = 1000.0 / 4.1887902047863905 # 240 degrees in rad
    
    if sid in (1, 7):     # FR hip, BR hip
        raw = rad * RAD_TO_PWM + 600
    elif sid in (4, 10):  # FL hip, BL hip
        raw = rad * RAD_TO_PWM + 400
    elif sid in (2, 8):   # FR thigh, BR thigh
        raw = (rad - 0.78539816) * RAD_TO_PWM + 500
    elif sid in (5, 11):  # FL thigh, BL thigh
        raw = (rad + 0.78539816) * RAD_TO_PWM + 500
    elif sid in (6, 9):   # FL calf, BR calf
        raw = rad * RAD_TO_PWM + 500
    elif sid in (3, 12):  # FR calf, BL calf
        raw = -rad * RAD_TO_PWM + 500
    else:
        raw = 500
        
    return int(max(0, min(1000, raw)))

def raw_to_rad(sid: int, raw: int) -> float:
    PWM_TO_RAD = 4.1887902047863905 / 1000.0
    
    if sid in (1, 7):
        return (raw - 600) * PWM_TO_RAD
    elif sid in (4, 10):
        return (raw - 400) * PWM_TO_RAD
    elif sid in (2, 8):
        return (raw - 500) * PWM_TO_RAD + 0.78539816
    elif sid in (5, 11):
        return (raw - 500) * PWM_TO_RAD - 0.78539816
    elif sid in (6, 9):
        return (raw - 500) * PWM_TO_RAD
    elif sid in (3, 12):
        return -(raw - 500) * PWM_TO_RAD
    else:
        return 0.0


# ── Excitation signal ─────────────────────────────────────────────────────────

def generate_signals(duration: float = 20.0, dt: float = DT) -> tuple:
    """Chirp → Steps → Filtered Noise → Zero hold."""
    t = np.arange(0, duration, dt)
    q = np.zeros_like(t)

    # 0–5s: Chirp 0.5→4 Hz
    f0, f1 = 0.5, 4.0
    phase = 2 * np.pi * (f0 * t + (f1 - f0) / (2 * 5.0) * t ** 2)
    q[t < 5.0] = 0.4 * np.sin(phase[t < 5.0])

    # 5–10s: Steps ±0.4 rad every 0.5s
    for i, t0 in enumerate(np.arange(5.0, 10.0, 0.5)):
        q[(t >= t0) & (t < t0 + 0.5)] = 0.4 if i % 2 == 0 else -0.4

    # 10–15s: LPF white noise
    noise = np.random.normal(0, 0.4, len(t))
    lpf = np.zeros_like(t)
    alpha = 0.1
    for i in range(1, len(t)):
        lpf[i] = alpha * noise[i] + (1 - alpha) * lpf[i - 1]
    q[(t >= 10.0) & (t < 15.0)] = lpf[(t >= 10.0) & (t < 15.0)]

    # 15–20s: neutral
    q[t >= 15.0] = 0.0
    return t, q


# ── Background servo reader ───────────────────────────────────────────────────

class ServoReader:
    """
    Continuously cycles through a small set of servo IDs in a background
    thread, caching the latest position so the main loop never blocks.

    With 3 servos @ ~8–20ms per read → full cycle in ~25–60ms.
    Main loop reads every 33ms → each servo is at most 1 cycle stale.
    """

    def __init__(self, board: Board, servo_ids: list):
        self._board = board
        self._ids = servo_ids
        # cache: id -> (rad, timestamp)
        self.positions = {sid: (0.0, 0.0) for sid in servo_ids}
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)

    def start(self):
        self._thread.start()

    def stop(self):
        self._stop.set()

    def _run(self):
        idx = 0
        while not self._stop.is_set():
            sid = self._ids[idx % len(self._ids)]
            rb = self._board.bus_servo_read_position(sid)
            ts = time.time()
            if rb is not None:
                with self._lock:
                    self.positions[sid] = (raw_to_rad(sid, rb[0]), ts)
            idx += 1

    def get_all(self) -> dict:
        with self._lock:
            return dict(self.positions)


# ── Single-leg collection ─────────────────────────────────────────────────────

def collect_leg(leg: str):
    servo_ids = LEG_SERVO_IDS[leg]
    hip_id, thigh_id, calf_id = servo_ids
    joint_names = [f"{leg}_hip", f"{leg}_thigh", f"{leg}_calf"]

    rospy.init_node(f"actuator_collector_{leg}")
    board = Board()
    board.enable_reception()
    rospy.loginfo(f"[{leg}] Board connected. Stabilising 2s...")
    time.sleep(2.0)

    # Enable torque only on this leg's 3 servos
    for sid in servo_ids:
        board.bus_servo_enable_torque(sid, 1)
        time.sleep(0.02)

    reader = ServoReader(board, servo_ids)
    reader.start()
    rospy.loginfo(f"[{leg}] Reader started (servos {servo_ids}). Warming up 1s...")
    time.sleep(1.0)

    t_seq, q_des_seq = generate_signals()

    dataset = {
        "leg": leg,
        "joints": joint_names,
        "servo_ids": servo_ids,
        "time": [],
        "q_des": [],   # shape [N, 3] — per joint, clamped
        "q_act": [],   # shape [N, 3]
        "dq_act": [],  # shape [N, 3]
    }

    rospy.loginfo(f"[{leg}] Starting excitation: {len(t_seq)} steps at {HZ} Hz...")

    start_time = time.time()
    prev_pos = {sid: reader.get_all()[sid][0] for sid in servo_ids}
    prev_t = 0.0
    overruns = 0

    try:
        for i in range(len(t_seq)):
            loop_start = time.time()

            # 1. Build clamped command for each joint
            raw_des = q_des_seq[i]
            command_list = []
            q_des_step = []
            for sid in servo_ids:
                lo, hi = JOINT_LIMITS[sid]
                q_clamped = float(np.clip(raw_des, lo, hi))
                q_des_step.append(q_clamped)
                command_list.append([sid, rad_to_raw(sid, q_clamped)])

            # 2. Send command (single burst, non-blocking write)
            board.bus_servo_set_position(int(DT * 1000), command_list)

            # 3. Snapshot from cache (non-blocking)
            current_t = time.time() - start_time
            dt_actual = max(current_t - prev_t, 1e-4)
            snapshot = reader.get_all()

            q_act_step, dq_act_step = [], []
            for sid in servo_ids:
                q_act, _ = snapshot[sid]
                dq = (q_act - prev_pos[sid]) / dt_actual
                q_act_step.append(q_act)
                dq_act_step.append(dq)
                prev_pos[sid] = q_act

            # 4. Log
            dataset["time"].append(current_t)
            dataset["q_des"].append(q_des_step)
            dataset["q_act"].append(q_act_step)
            dataset["dq_act"].append(dq_act_step)
            prev_t = current_t

            # 5. Rate control
            elapsed = time.time() - loop_start
            sleep_t = DT - elapsed
            if sleep_t > 0:
                time.sleep(sleep_t)
            else:
                overruns += 1
                rospy.logwarn_throttle(2.0, f"[{leg}] Loop overrun {-sleep_t*1000:.1f}ms (step {i})")

    except KeyboardInterrupt:
        rospy.logwarn(f"[{leg}] Interrupted by user.")
    finally:
        reader.stop()
        rospy.loginfo(f"[{leg}] Returning to neutral and disabling torque...")
        # Move slowly back to neutral
        board.bus_servo_set_position(1000, [[sid, rad_to_raw(sid, 0.0)] for sid in servo_ids])
        time.sleep(1.2)  # wait for servos to reach neutral before releasing
        # Disable torque so servos go limp (won't hold and heat up)
        for sid in servo_ids:
            board.bus_servo_enable_torque(sid, 0)
            time.sleep(0.02)

    if not dataset["time"]:
        rospy.logwarn(f"[{leg}] No data collected — skipping save.")
        return

    out_file = f"actuator_dataset_{leg}.json"
    with open(out_file, "w") as f:
        json.dump(dataset, f)

    actual_hz = len(dataset["time"]) / dataset["time"][-1]
    rospy.loginfo(f"[{leg}] Done. {len(dataset['time'])} steps, "
                  f"{dataset['time'][-1]:.1f}s, {actual_hz:.1f} Hz, {overruns} overruns")
    rospy.loginfo(f"[{leg}] Saved → {out_file}")

    # Quick sanity per servo
    q_act_arr = np.array(dataset["q_act"])
    for j, sid in enumerate(servo_ids):
        std = q_act_arr[:, j].std()
        flag = "  ← DEAD?" if std < 0.005 else ""
        rospy.loginfo(f"       Servo {sid:2d} ({joint_names[j]}): std={std:.4f}{flag}")


# ── Merge all 4 leg datasets ──────────────────────────────────────────────────

def merge_datasets():
    all_legs = ["FR", "FL", "BR", "BL"]
    merged = {"time": [], "q_des": [], "q_act": [], "dq_act": [],
              "joints": [], "servo_ids": []}

    ref_len = None
    for leg in all_legs:
        fname = f"actuator_dataset_{leg}.json"
        try:
            with open(fname) as f:
                d = json.load(f)
        except FileNotFoundError:
            print(f"ERROR: {fname} not found. Run collection for {leg} first.")
            return

        n = len(d["time"])
        if ref_len is None:
            ref_len = n
            merged["time"] = d["time"]
        elif n != ref_len:
            print(f"WARNING: {fname} has {n} steps, expected {ref_len}. Datasets may not align.")

        merged["joints"].extend(d["joints"])
        merged["servo_ids"].extend(d["servo_ids"])

        # Stack per-step: append columns
        if not merged["q_des"]:
            merged["q_des"] = [list(row) for row in d["q_des"]]
            merged["q_act"] = [list(row) for row in d["q_act"]]
            merged["dq_act"] = [list(row) for row in d["dq_act"]]
        else:
            for i in range(min(n, ref_len)):
                merged["q_des"][i].extend(d["q_des"][i])
                merged["q_act"][i].extend(d["q_act"][i])
                merged["dq_act"][i].extend(d["dq_act"][i])

    with open("actuator_dataset_merged.json", "w") as f:
        json.dump(merged, f)

    q_act = np.array(merged["q_act"])
    q_des = np.array(merged["q_des"])
    t     = np.array(merged["time"])
    print(f"\nMerged dataset: {len(merged['time'])} steps, {q_act.shape[1]} servos")
    print(f"Joints: {merged['joints']}")
    print(f"Saved  -> actuator_dataset_merged.json")

    # ── Offset correction ────────────────────────────────────────────────────
    # Servo horns are mechanically assembled at non-zero angles, so raw 500
    # does not correspond to 0 rad for any joint.  We estimate the true
    # mechanical neutral by averaging q_act during the zero-hold phase
    # (t > 15s, where q_des == 0) and subtract it from q_act so that
    # the corrected dataset is zero-referenced — a prerequisite for a
    # meaningful actuator-net training.
    print("\n── Offset correction (zero-hold phase: t > 15s) ──")
    zero_mask = t > 15.0
    if zero_mask.sum() < 5:
        print("WARNING: fewer than 5 zero-hold samples found. Skipping offset correction.")
        return

    offsets = q_act[zero_mask].mean(axis=0)   # shape (12,)
    q_act_corrected = q_act - offsets          # zero-referenced

    # Recompute dq_act on corrected positions using finite differences
    dt = np.diff(t, prepend=t[0])
    dt[0] = dt[1]  # avoid zero at first step
    dq_corrected = np.gradient(q_act_corrected, t, axis=0)

    corrected = dict(merged)
    corrected["q_act"]           = q_act_corrected.tolist()
    corrected["dq_act"]          = dq_corrected.tolist()
    corrected["neutral_offsets"] = offsets.tolist()   # store for reference in pug_rl_node.py

    with open("actuator_dataset_merged_corrected.json", "w") as f:
        json.dump(corrected, f)

    print(f"{'Joint':<14} {'Offset (rad)':>13} {'Offset (deg)':>13}  {'Post-correction std':>20}")
    print("-" * 65)
    for i, jname in enumerate(merged["joints"]):
        std_after = q_act_corrected[:, i].std()
        print(f"  {jname:<12}   {offsets[i]:>+.4f} rad    "
              f"{np.degrees(offsets[i]):>+7.2f} deg    std={std_after:.4f}")

    overall_mae = np.abs(q_des - q_act_corrected).mean()
    print(f"\nPost-correction global MAE (q_des vs q_act): {overall_mae:.4f} rad")
    print(f"Saved -> actuator_dataset_merged_corrected.json")


# ── Entry point ───────────────────────────────────────────────────────────────

if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument("--leg", choices=["FR", "FL", "BR", "BL"],
                       help="Which leg to collect data for")
    group.add_argument("--merge", action="store_true",
                       help="Merge all 4 per-leg JSON files into one")
    args = parser.parse_args()

    if args.merge:
        merge_datasets()
    else:
        collect_leg(args.leg)
