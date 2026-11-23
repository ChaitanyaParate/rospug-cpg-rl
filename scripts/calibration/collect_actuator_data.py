"""
collect_actuator_data.py  —  Per-JOINT actuator data collection.

Excites ONE servo at a time while holding the others at their neutral position.
This ensures the excitation signal is not mechanically fought by adjacent joints,
giving clean (q_des, q_act, dq_act) identification data.

Usage (one joint per run):
    python3 collect_actuator_data.py --joint FR_hip
    python3 collect_actuator_data.py --joint FR_thigh
    python3 collect_actuator_data.py --joint FR_calf
    ...  (repeat for all 12 joints)

After all 12 runs, merge with:
    python3 collect_actuator_data.py --merge

Servo ID layout (from SDK set_joint_angle comment):
    FR: calf=3, thigh=2, hip=1
    FL: calf=6, thigh=5, hip=4
    BR: calf=9, thigh=8, hip=7
    BL: calf=12, thigh=11, hip=10
"""

import argparse
import json
import math
import threading
import time

import numpy as np
# rospy and Board are imported lazily inside collect_joint() — not required
# for --merge or --convert-jsonl modes.

# ── Joint → servo ID mapping ───────────────────────────────────────────────────
# servo IDs confirmed from SDK set_joint_angle docstring layout:
#   row0 (calf)  = [FR=3, FL=6, BR=9, BL=12]
#   row1 (thigh) = [FR=2, FL=5, BR=8, BL=11]
#   row2 (hip)   = [FR=1, FL=4, BR=7, BL=10]
JOINT_TO_SERVO = {
    "FR_hip":   1,  "FR_thigh":  2,  "FR_calf":  3,
    "FL_hip":   4,  "FL_thigh":  5,  "FL_calf":  6,
    "BR_hip":   7,  "BR_thigh":  8,  "BR_calf":  9,
    "BL_hip":  10,  "BL_thigh": 11,  "BL_calf": 12,
}

# All 12 joints in canonical order (matches Isaac Lab rospug_env.py order after
# remapping: lf=FL, lb=BL, rf=FR, rb=BR)
ALL_JOINTS = [
    "FR_hip", "FR_thigh", "FR_calf",
    "FL_hip", "FL_thigh", "FL_calf",
    "BR_hip", "BR_thigh", "BR_calf",
    "BL_hip", "BL_thigh", "BL_calf",
]

# ── Per-joint URDF limits (rad) — in RL/ctrl space ────────────────────────────
JOINT_LIMITS = {
    "FR_hip":   (-0.6,  0.6),  "FR_thigh": (-1.2,  1.2),  "FR_calf": (-1.5, 1.5),
    "FL_hip":   (-0.6,  0.6),  "FL_thigh": (-1.2,  1.2),  "FL_calf": (-1.5, 1.5),
    "BR_hip":   (-0.6,  0.6),  "BR_thigh": (-1.2,  1.2),  "BR_calf": (-1.5, 1.5),
    "BL_hip":   (-0.6,  0.6),  "BL_thigh": (-1.2,  1.2),  "BL_calf": (-1.5, 1.5),
}

# Excitation amplitude per joint type (conservative — within URDF limits)
EXCITATION_AMP = {
    "hip":   0.35,   # ±0.35 rad (hip limit is ±0.6 rad)
    "thigh": 0.50,   # ±0.50 rad
    "calf":  0.90,   # ±0.90 rad (increased from 0.50 to match sim CALF_AMP=0.90)
}

HZ = 30
DT = 1.0 / HZ

RAD_TO_PWM = 1000.0 / 4.1887902047863905  # 240° in rad


# ── Per-joint kinematics — must exactly mirror pug_rl_node._action_to_pwm ─────

# Forward polynomials (PWM → degrees) — from README Test 13
def pwm_to_deg_fl(p): return (7.368486e-07)*p**3 + (-1.127833e-03)*p**2 + (3.029763e-01)*p + 118.9957
def pwm_to_deg_fr(p): return (-5.544683e-07)*p**3 + (9.050995e-04)*p**2 + (-2.057977e-01)*p + 26.58375
def pwm_to_deg_bl(p): return (-2.402947e-06)*p**3 + (3.438906e-03)*p**2 + (-1.882959e+00)*p + 464.5145
def pwm_to_deg_br(p): return (5.895320e-07)*p**3 + (-9.701379e-04)*p**2 + (7.876609e-01)*p - 143.3346

# Inverse polynomials (Angle (deg) → PWM)
def deg_to_pwm_fl(deg): return (-1.692589e-04)*deg**3 + (3.957528e-02)*deg**2 + (-6.740575e+00)*deg + 874.9579
def deg_to_pwm_fr(deg): return (1.072350e-04)*deg**3 + (-3.004986e-02)*deg**2 + (6.277253e+00)*deg + 133.0520
def deg_to_pwm_bl(deg): return (4.259231e-04)*deg**3 + (-1.121981e-01)*deg**2 + (5.751157e+00)*deg + 549.7928
def deg_to_pwm_br(deg): return (-1.361909e-04)*deg**3 + (3.621880e-02)*deg**2 + (6.956334e-01)*deg + 276.7853

# Neutral angles at PWM=500 (rad)
CN_FL = math.radians(80.63)
CN_FR = math.radians(80.65)
CN_BL = math.radians(82.39)
CN_BR = math.radians(81.65)

def rad_to_raw(joint: str, rad: float) -> int:
    """Convert RL joint angle (rad) → servo PWM (0-1000).
    Mirrors pug_rl_node.py _action_to_pwm exactly.
    """
    sid = JOINT_TO_SERVO[joint]
    
    # Hips
    if sid == 1:   raw = -(rad) * RAD_TO_PWM + 500  # FR_hip (was 600)
    elif sid == 4: raw = -(rad) * RAD_TO_PWM + 500  # FL_hip (was 400)
    elif sid == 7: raw = +(rad) * RAD_TO_PWM + 500  # BR_hip
    elif sid == 10:raw = +(rad) * RAD_TO_PWM + 500  # BL_hip
    
    # Thighs
    elif sid == 2: raw = +(rad) * RAD_TO_PWM + 300  # FR_thigh
    elif sid == 5: raw = +(rad) * RAD_TO_PWM + 700  # FL_thigh
    elif sid == 8: raw = +(rad) * RAD_TO_PWM + 300  # BR_thigh
    elif sid == 11:raw = +(rad) * RAD_TO_PWM + 700  # BL_thigh
    
    # Calves
    elif sid == 3: raw = deg_to_pwm_fr(math.degrees(CN_FR - rad))  # FR_calf
    elif sid == 6: raw = deg_to_pwm_fl(math.degrees(CN_FL + rad))  # FL_calf
    elif sid == 9: raw = deg_to_pwm_br(math.degrees(CN_BR - rad))  # BR_calf
    elif sid == 12:raw = deg_to_pwm_bl(math.degrees(CN_BL + rad))  # BL_calf
    else: raw = 500
    
    return int(max(0, min(1000, raw)))


def raw_to_rad(joint: str, raw: int) -> float:
    """Convert servo PWM (0-1000) → RL joint angle (rad). Inverse of rad_to_raw."""
    sid = JOINT_TO_SERVO[joint]
    PWM_TO_RAD = 1.0 / RAD_TO_PWM
    
    # Hips
    if sid == 1:   return -(raw - 500) * PWM_TO_RAD  # FR_hip
    elif sid == 4: return -(raw - 500) * PWM_TO_RAD  # FL_hip
    elif sid == 7: return +(raw - 500) * PWM_TO_RAD  # BR_hip
    elif sid == 10:return +(raw - 500) * PWM_TO_RAD  # BL_hip
    
    # Thighs
    elif sid == 2: return +(raw - 300) * PWM_TO_RAD  # FR_thigh
    elif sid == 5: return +(raw - 700) * PWM_TO_RAD  # FL_thigh
    elif sid == 8: return +(raw - 300) * PWM_TO_RAD  # BR_thigh
    elif sid == 11:return +(raw - 700) * PWM_TO_RAD  # BL_thigh
    
    # Calves
    elif sid == 3: return CN_FR - math.radians(pwm_to_deg_fr(raw))  # FR_calf
    elif sid == 6: return math.radians(pwm_to_deg_fl(raw)) - CN_FL  # FL_calf
    elif sid == 9: return CN_BR - math.radians(pwm_to_deg_br(raw))  # BR_calf
    elif sid == 12:return math.radians(pwm_to_deg_bl(raw)) - CN_BL  # BL_calf
    
    return 0.0


# ── Excitation signal ──────────────────────────────────────────────────────────

def generate_signal(joint: str, duration: float = 20.0, dt: float = DT, center: float = 0.0) -> tuple:
    """Chirp → Steps → Filtered Noise → Zero hold, scaled for joint type."""
    jtype = joint.split("_")[1]  # hip / thigh / calf
    amp = EXCITATION_AMP.get(jtype, 0.4)
    lo, hi = JOINT_LIMITS[joint]

    t = np.arange(0, duration, dt)
    q = np.zeros_like(t)

    # 0–5s: Chirp 0.5→4 Hz
    f0, f1 = 0.5, 4.0
    phase = 2 * np.pi * (f0 * t + (f1 - f0) / (2 * 5.0) * t ** 2)
    q[t < 5.0] = amp * np.sin(phase[t < 5.0])

    # 5–10s: Steps ±amp every 0.5s
    for i, t0 in enumerate(np.arange(5.0, 10.0, 0.5)):
        q[(t >= t0) & (t < t0 + 0.5)] = amp if i % 2 == 0 else -amp

    # 10–15s: LPF white noise
    noise = np.random.normal(0, amp, len(t))
    lpf = np.zeros_like(t)
    alpha = 0.1
    for i in range(1, len(t)):
        lpf[i] = alpha * noise[i] + (1 - alpha) * lpf[i - 1]
    q[(t >= 10.0) & (t < 15.0)] = lpf[(t >= 10.0) & (t < 15.0)]

    # 15–20s: Zero hold (for neutral offset estimation)
    q[t >= 15.0] = 0.0

    # Shift signal to center around the initial standing pose
    q += center

    # Clamp to URDF limits
    q = np.clip(q, lo, hi)
    return t, q


# ── Background servo reader (multiplexed) ────────────────────────────────────

class ServoReader:
    """
    Reads multiple servos sequentially in ONE background thread.
    Prevents serial bus collisions that cause STALE READs.
    """

    def __init__(self, board, joints: list):
        self._board = board
        self._joints = joints
        self._sids = [JOINT_TO_SERVO[j] for j in joints]
        self._data = {j: {'pos': 0.0, 'ts': 0.0} for j in joints}
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)

    def start(self):
        self._thread.start()

    def stop(self):
        self._stop.set()
        self._thread.join(timeout=1.0)

    def _run(self):
        while not self._stop.is_set():
            for joint, sid in zip(self._joints, self._sids):
                if self._stop.is_set(): break
                rb = self._board.bus_servo_read_position(sid)
                ts = time.time()
                if rb is not None:
                    with self._lock:
                        self._data[joint]['pos'] = raw_to_rad(joint, rb[0])
                        self._data[joint]['ts'] = ts

    def get_all(self) -> dict:
        """Returns {joint: (pos, ts)} for all joints."""
        with self._lock:
            return {j: (self._data[j]['pos'], self._data[j]['ts']) for j in self._joints}


# ── Single-joint collection ────────────────────────────────────────────────────

def collect_joint(joint: str):
    import rospy
    from ros_robot_controller.ros_robot_controller_sdk import Board

    if joint not in JOINT_TO_SERVO:
        print(f"ERROR: Unknown joint '{joint}'. Valid: {list(JOINT_TO_SERVO.keys())}")
        return

    sid = JOINT_TO_SERVO[joint]
    rospy.init_node(f"actuator_collector_{joint.replace('_', '')}")
    board = Board()
    board.enable_reception()
    rospy.loginfo(f"[{joint}] Board connected. Stabilising 2s...")
    time.sleep(2.0)

    # 1. Start multiplexed reader BEFORE enabling torque, to read the resting "stable stand" poses.
    # We read ALL joints so we can save cross-talk data.
    reader = ServoReader(board, ALL_JOINTS)
    reader.start()
    rospy.loginfo(f"[{joint}] Reader started (12 servos). Reading initial position...")
    time.sleep(2.0)  # give it time to loop through all 12
    
    data_all = reader.get_all()
    initial_pos, ts = data_all[joint]
    if time.time() - ts > 1.5:
        rospy.logerr(f"[{joint}] FATAL: Could not read initial position! The STM32 is not returning data for servo {sid}.")
        rospy.logwarn(f"[{joint}] Check robot battery and serial connections.")
        initial_pos = 0.0
    else:
        rospy.loginfo(f"[{joint}] Target resting position: {initial_pos:.3f} rad. Using as center.")

    # 2. Enable torque to lock the TARGET servo in place (others remain unpowered)
    board.bus_servo_enable_torque(sid, 1)
    time.sleep(0.05)

    # 3. Command it to hold the initial position (no jerk)
    board.bus_servo_set_position(0.5, [[sid, rad_to_raw(joint, initial_pos)]])
    time.sleep(0.5)

    t_seq, q_des_seq = generate_signal(joint, center=initial_pos)

    # Stop background reader NOW before any writes start.
    # The main loop will read the target joint synchronously to avoid TX/RX race.
    reader.stop()
    rospy.loginfo(f"[{joint}] Background reader stopped. Starting synchronous sweep...")

    dataset = {
        "joint": joint,
        "servo_id": sid,
        "time":   [],
        "q_des":  [],
        "q_act":  {j: [] for j in ALL_JOINTS},
        "dq_act": {j: [] for j in ALL_JOINTS},
        "voltage": [],
    }

    rospy.loginfo(f"[{joint}] Starting excitation: {len(t_seq)} steps at {HZ} Hz...")

    start_time = time.time()
    # Initialize previous positions from the pre-sweep reads
    prev_pos = {j: data_all[j][0] for j in ALL_JOINTS}
    prev_t = 0.0
    overruns = 0

    try:
        for i in range(len(t_seq)):
            loop_start = time.time()

            # 1. Clamp command and send to servo
            lo, hi = JOINT_LIMITS[joint]
            q_des = float(np.clip(q_des_seq[i], lo, hi))
            board.bus_servo_set_position(DT, [[sid, rad_to_raw(joint, q_des)]])

            # 2. Read target joint synchronously (no background thread = no TX/RX race).
            # Sleep briefly so STM32 has time to pass the command to the servo bus
            # before we immediately request a read back.
            time.sleep(0.005)
            rb = board.bus_servo_read_position(sid)
            current_t = time.time() - start_time
            dt_actual = max(current_t - prev_t, 1e-4)

            if rb is None:
                rospy.logwarn_throttle(2.0, f"[{joint}] ⚠️ STALE READ! Servo {sid} dropped off bus?")
                # Carry forward last known position
                q_act = prev_pos[joint]
            else:
                q_act = raw_to_rad(joint, rb[0])

            dq = (q_act - prev_pos[joint]) / dt_actual

            # Get battery voltage if available
            v_batt = board.get_battery()
            last_v = dataset["voltage"][-1] if len(dataset["voltage"]) > 0 else -1.0
            v_store = float(v_batt) if v_batt is not None else last_v

            dataset["time"].append(current_t)
            dataset["q_des"].append(q_des)
            dataset["voltage"].append(v_store)

            # Record target joint. Fill other joints with their last known value (from pre-sweep read).
            for j in ALL_JOINTS:
                if j == joint:
                    pos_j = q_act
                    dq_j  = dq
                else:
                    pos_j = prev_pos[j]  # static — torque off, no external excitation
                    dq_j  = 0.0
                dataset["q_act"][j].append(pos_j)
                dataset["dq_act"][j].append(dq_j)

            prev_pos[joint] = q_act
            prev_t = current_t

            # 3. Rate control
            elapsed = time.time() - loop_start
            sleep_t = DT - elapsed
            if sleep_t > 0:
                time.sleep(sleep_t)
            else:
                overruns += 1
                rospy.logwarn_throttle(2.0, f"[{joint}] Overrun {-sleep_t*1000:.1f}ms")

    except KeyboardInterrupt:
        rospy.logwarn(f"[{joint}] Interrupted by user.")
    finally:
        rospy.loginfo(f"[{joint}] Returning to initial position and disabling torque...")
        board.bus_servo_set_position(1.0, [[sid, rad_to_raw(joint, initial_pos)]])
        time.sleep(1.2)
        board.bus_servo_enable_torque(sid, 0)
        time.sleep(0.05)

    if not dataset["time"]:
        rospy.logwarn(f"[{joint}] No data collected — skipping save.")
        return

    out_file = f"actuator_dataset_{joint}.json"
    with open(out_file, "w") as f:
        json.dump(dataset, f)

    actual_hz = len(dataset["time"]) / dataset["time"][-1]
    q_act_arr = np.array(dataset["q_act"][joint])
    q_des_arr = np.array(dataset["q_des"])
    mae = np.mean(np.abs(q_act_arr - q_des_arr))
    rospy.loginfo(
        f"[{joint}] Done. {len(dataset['time'])} steps, "
        f"{dataset['time'][-1]:.1f}s, {actual_hz:.1f} Hz, "
        f"{overruns} overruns, MAE={mae:.4f} rad"
    )
    flag = "  \u2190 DEAD?" if q_act_arr.std() < 0.005 else ""
    rospy.loginfo(f"[{joint}] std={q_act_arr.std():.4f}  range=[{q_act_arr.min():.3f}, {q_act_arr.max():.3f}]{flag}")
    rospy.loginfo(f"[{joint}] Saved \u2192 {out_file}")


# ── Merge all 12 joint datasets ───────────────────────────────────────────────

def merge_datasets():
    merged = {
        "joints": ALL_JOINTS,
        "time": [],
        "q_des": [],
        "q_act": [],
        "dq_act": [],
        "voltage": []
    }

    t_offset = 0.0
    for target_idx, joint in enumerate(ALL_JOINTS):
        fname = f"actuator_dataset_{joint}.json"
        try:
            with open(fname) as f:
                d = json.load(f)
        except FileNotFoundError:
            print(f"ERROR: {fname} not found. Run collection for {joint} first.")
            return

        n = len(d["time"])
        if n == 0: continue

        # Add time with offset so they concatenate sequentially
        merged["time"].extend([t + t_offset for t in d["time"]])
        t_offset += d["time"][-1] + (1.0 / HZ)

        # q_des is N x 12. Only the target joint moves.
        # Other joints stay at their initial pos (first element of their q_act).
        q_des_matrix = np.zeros((n, 12))
        for j_idx, j_name in enumerate(ALL_JOINTS):
            if j_name == joint:
                q_des_matrix[:, j_idx] = d["q_des"]
            else:
                q_des_matrix[:, j_idx] = d["q_act"][j_name][0]
        merged["q_des"].extend(q_des_matrix.tolist())

        # q_act and dq_act are N x 12
        q_act_matrix = np.zeros((n, 12))
        dq_act_matrix = np.zeros((n, 12))
        for j_idx, j_name in enumerate(ALL_JOINTS):
            q_act_matrix[:, j_idx] = d["q_act"][j_name]
            dq_act_matrix[:, j_idx] = d["dq_act"][j_name]
        
        merged["q_act"].extend(q_act_matrix.tolist())
        merged["dq_act"].extend(dq_act_matrix.tolist())
        
        if "voltage" in d:
            merged["voltage"].extend(d["voltage"])
        else:
            merged["voltage"].extend([-1.0] * n)

    with open("actuator_dataset_merged.json", "w") as f:
        json.dump(merged, f)

    q_act = np.array(merged["q_act"])   # (N_total, 12)
    q_des = np.array(merged["q_des"])
    t     = np.array(merged["time"])
    print(f"\nMerged sequentially: {len(t)} total steps \u00d7 12 joints")
    print(f"Saved \u2192 actuator_dataset_merged.json")

    # \u2500\u2500 Offset correction \u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500\u2500
    # Because we did sequential collection, there are multiple zero-hold phases.
    # To keep it simple, we just use the very first initial position for each joint
    # as the neutral offset (which is stored in q_act[0, :]).
    print("\n\u2500\u2500 Offset correction \u2500\u2500")
    offsets = q_act[0, :]
    q_act_corr = q_act - offsets
    dq_corr = np.gradient(q_act_corr, t, axis=0)

    corrected = dict(merged)
    corrected["q_act"]           = q_act_corr.tolist()
    corrected["dq_act"]          = dq_corr.tolist()
    corrected["neutral_offsets"] = offsets.tolist()

    with open("actuator_dataset_merged_corrected.json", "w") as f:
        json.dump(corrected, f)

    print("\nPer-joint summary (offset-corrected):")
    mae_total = np.mean(np.abs(q_act_corr - q_des))
    for i, j in enumerate(ALL_JOINTS):
        std = q_act_corr[:, i].std()
        off_deg = math.degrees(offsets[i])
        flag = "  ⚠️ DEAD?" if std < 0.005 else ""
        print(f"  {j:15s}: offset={offsets[i]:+.4f} rad ({off_deg:+.1f}°)  std={std:.4f}{flag}")

    print(f"\nGlobal MAE (post-correction): {mae_total:.4f} rad ({math.degrees(mae_total):.2f}°)")
    print(f"Saved → actuator_dataset_merged_corrected.json")

    # Clean up the individual files
    import os
    print("\nCleaning up individual joint files...")
    for joint in ALL_JOINTS:
        fname = f"actuator_dataset_{joint}.json"
        try:
            os.remove(fname)
            print(f"  Deleted {fname}")
        except OSError:
            pass


# ── Convert JSONL (Hardware run) to Actuator Dataset ──────────────────────────

def convert_jsonl_to_dataset(log_path: str):
    """
    Parses an open_loop pug_rl hardware JSONL log (e.g. v43 run) and converts it 
    into an actuator_dataset.json format suitable for training the ActuatorNet.
    Extracts cpg_raw (q_des), reads actual PWM -> radians (q_act), and computes dq.
    """
    import os
    if not os.path.exists(log_path):
        print(f"ERROR: Log file not found: {log_path}")
        return

    print(f"Reading {log_path}...")
    dataset = {
        "joints": ALL_JOINTS,
        "time": [],
        "q_des": [],
        "q_act": [],
        "dq_act": [],
        "voltage": []
    }

    # Map ISAAC env joint order to ALL_JOINTS order
    # ALL_JOINTS = [FR_hip, FR_thigh, FR_calf, FL_hip, FL_thigh, FL_calf, BR_hip, BR_thigh, BR_calf, BL_hip, BL_thigh, BL_calf]
    # ISAAC order in JSONL 'joints' dict: lf, lb, rf, rb -> hip, thigh, calf
    # We map ISAAC keys directly to ALL_JOINTS index
    j_map = {
        "rf_joint": 0, "rf_thigh": 1, "rf_calf": 2,
        "lf_joint": 3, "lf_thigh": 4, "lf_calf": 5,
        "rb_joint": 6, "rb_thigh": 7, "rb_calf": 8,
        "lb_joint": 9, "lb_thigh": 10, "lb_calf": 11,
    }

    steps = 0
    with open(log_path, "r") as f:
        # skip header
        header = json.loads(f.readline())
        
        prev_q = None
        prev_t = None
        
        for line in f:
            d = json.loads(line)
            if "pwm_actual" not in d or "joints" not in d:
                continue
            
            t = d["ros_time"]
            v = -1.0 # Voltage not typically in this log format, use -1.0 fallback
            
            q_des = [0.0] * 12
            q_act = [0.0] * 12
            
            # Populate q_des and q_act
            for j_isaac, j_data in d["joints"].items():
                idx = j_map.get(j_isaac)
                if idx is not None:
                    # q_des is the raw CPG command sent from policy
                    q_des[idx] = j_data.get("cmd_cpg_raw", 0.0)
            
            for sid_str, raw_pwm in d["pwm_actual"].items():
                sid = int(sid_str)
                # Find which joint this is
                for j_name, j_sid in JOINT_TO_SERVO.items():
                    if j_sid == sid:
                        idx = ALL_JOINTS.index(j_name)
                        q_act[idx] = raw_to_rad(j_name, raw_pwm)
                        break

            # Compute dq
            dq_act = [0.0] * 12
            if prev_q is not None and prev_t is not None:
                dt = max(t - prev_t, 1e-4)
                for i in range(12):
                    dq_act[i] = (q_act[i] - prev_q[i]) / dt
            
            # Only append if we have valid dq (skip first frame)
            if prev_q is not None:
                # We normalize time to start at 0
                if len(dataset["time"]) == 0:
                    t_zero = t
                dataset["time"].append(t - t_zero)
                dataset["q_des"].append(q_des)
                dataset["q_act"].append(q_act)
                dataset["dq_act"].append(dq_act)
                dataset["voltage"].append(v)
                steps += 1
            
            prev_q = q_act
            prev_t = t

    out_file = log_path.replace(".jsonl", "_dataset.json")
    with open(out_file, "w") as f:
        json.dump(dataset, f)

    print(f"Converted {steps} steps.")
    print(f"Saved dataset to: {out_file}")

# ── Entry point ───────────────────────────────────────────────────────────────

if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument("--joint", type=str,
                       help=f"Joint to collect. One of: {', '.join(ALL_JOINTS)}")
    group.add_argument("--merge", action="store_true",
                       help="Merge all 12 per-joint JSON files into merged_corrected.json")
    group.add_argument("--convert-jsonl", type=str, metavar="LOG_PATH",
                       help="Convert an open_loop JSONL log from a hardware run into an actuator dataset")
    args = parser.parse_args()

    if args.merge:
        merge_datasets()
    elif args.convert_jsonl:
        convert_jsonl_to_dataset(args.convert_jsonl)
    else:
        collect_joint(args.joint)
