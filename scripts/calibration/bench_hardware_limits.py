#!/usr/bin/env python3
"""
bench_hardware_limits.py — ROSpug Hardware Characterisation Suite v3
17 tests, 5 categories. Results → pug_rl/data/hw_characterisation.json

  A – Comms/Timing   : 1 (write-only), 2 (batch), 8 (RTT)
  B – Actuator       : 4 (sine+voltage), 5 (preemption), 6 (Bode), 7 (step), 9 (backlash)
  C – Sensors        : 10 (IMU static), 11 (encoder, needs Test 8)
  D – Electrical     : 12 (voltage sag + thermal under load)
  E – Manual/Guided  : 13 (four-bar), 14 (mass), 15 (friction), 16 (torque Kt), 17 (compliance)

Available GetBusServoCmd fields: get_position, get_temperature, get_torque_state,
  get_offset, get_voltage_limit, get_position_limit, get_max_temperature_limit.
  NOTE: get_voltage crashes the driver (known bug, LATENCY_DEBUGGING §6). No current field.
  Battery voltage only via /ros_robot_controller/battery topic.
"""
import rospy, time, json, os, sys, random, math
import numpy as np
import argparse
from ros_robot_controller.msg import (
    SetBusServoState,
    BusServoState,
    GetBusServoCmd,
    SetJointAngle,
)
from ros_robot_controller.srv import GetBusServoState, SetLegIK
from std_msgs.msg import UInt16

try:
    from sensor_msgs.msg import Imu

    HAS_IMU = True
except ImportError:
    HAS_IMU = False

# ── Constants ─────────────────────────────────────────────────────────────────
RAD_PER_UNIT = 4.1887902047863905 / 1000.0  # 240° / 1000 units (HTS-30HS)
_SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
RESULTS_DIR = os.getcwd()
RESULTS_FILE = os.path.join(RESULTS_DIR, "hw_characterisation.json")
BODE_FREQS = [0.25, 0.5, 1.0, 1.5, 2.0, 3.0, 4.0, 5.0]  # Hz

# Representative servo IDs for each joint type (one leg; same model across all legs).
# Using Front-Left (FL) leg based on wiring: hip=4, thigh=5, calf=6
JOINT_MAP = {
    "hip": 4,  # servo 4  — hip/abduction
    "thigh": 5,  # servo 5  — thigh/hip-flexion
    "calf": 6,  # servo 6  — calf/knee
}

SAFE_LIMITS = {
    5: (260, 855),  # FL_thigh
    2: (130, 770),  # FR_thigh
    11: (240, 770),  # BL_thigh
    8: (30, 760),  # BR_thigh
    6: (370, 660),  # FL_calf
    3: (340, 690),  # FR_calf
    12: (355, 620),  # BL_calf
    9: (345, 650),  # BR_calf
    4: (325, 550),  # FL_hip
    1: (440, 655),  # FR_hip
    10: (465, 655),  # BL_hip
    7: (330, 550),  # BR_hip
}


def get_neutral(servo_id):
    """Return the physical neutral PWM position for a given servo ID."""
    if servo_id in (2, 8):
        return 300  # FR_thigh, BR_thigh
    if servo_id in (5, 11):
        return 700  # FL_thigh, BL_thigh
    return 500


def clamp_pos(servo_id, pos):
    """Clamp PWM position to safe physical limits."""
    if servo_id in SAFE_LIMITS:
        low, high = SAFE_LIMITS[servo_id]
        return np.clip(pos, low, high)
    return np.clip(pos, 0, 1000)


# ── Servo math ────────────────────────────────────────────────────────────────
def rad_to_servo(r, neutral=500):
    return int(np.clip(r / RAD_PER_UNIT + neutral, 0, 1000))


def servo_to_rad(u, neutral=500):
    return (u - neutral) * RAD_PER_UNIT


# ── Battery (global subscriber) ───────────────────────────────────────────────
_bat_mv = [None]


def _bat_cb(msg):
    _bat_mv[0] = int(msg.data)


def read_bat():
    return _bat_mv[0]


# ── ROS setup ─────────────────────────────────────────────────────────────────
def setup_ros():
    rospy.init_node("bench_hardware_limits", anonymous=True)
    pub = rospy.Publisher(
        "/ros_robot_controller/bus_servo/set_state", SetBusServoState, queue_size=10
    )
    rospy.loginfo("Waiting for bus servo service...")
    rospy.wait_for_service("/ros_robot_controller/bus_servo/get_state")
    srv = rospy.ServiceProxy(
        "/ros_robot_controller/bus_servo/get_state", GetBusServoState
    )
    rospy.Subscriber("/ros_robot_controller/battery", UInt16, _bat_cb)
    rospy.sleep(1.0)
    if _bat_mv[0] is None:
        print(
            "  WARN: /ros_robot_controller/battery not publishing. Voltage fields will be null."
        )
    return pub, srv


# ── Persistence ───────────────────────────────────────────────────────────────
def load_db():
    os.makedirs(RESULTS_DIR, exist_ok=True)
    if os.path.exists(RESULTS_FILE):
        with open(RESULTS_FILE) as f:
            return json.load(f)
    return {}


def save_result(key, data):
    db = load_db()
    data["timestamp"] = time.strftime("%Y-%m-%dT%H:%M:%S")
    if key not in db:
        db[key] = {"latest": {}, "runs": []}
    db[key]["latest"] = data
    db[key]["runs"].append(data)
    with open(RESULTS_FILE, "w") as f:
        json.dump(db, f, indent=2)
    print(f"  ✅  [{key}] saved to hw_characterisation.json")


def require(dep_key, dep_field, msg):
    db = load_db()
    if dep_key not in db or dep_field not in db[dep_key].get("latest", {}):
        print(f"\n  ❌  ERROR: {msg}")
        sys.exit(1)
    return db[dep_key]["latest"][dep_field]


# ── Low-level servo helpers ───────────────────────────────────────────────────
def make_msg(servo_id, position, duration=0.01):
    m = SetBusServoState()
    m.duration = duration
    s = BusServoState()
    s.present_id = [1, servo_id]
    s.position = [1, int(clamp_pos(servo_id, position))]
    m.state = [s]
    return m


def make_batch_msg(positions_dict, duration=0.01):
    """positions_dict: {servo_id: position_unit}"""
    m = SetBusServoState()
    m.duration = duration
    for sid, pos in positions_dict.items():
        s = BusServoState()
        s.present_id = [1, sid]
        s.position = [1, int(clamp_pos(sid, pos))]
        m.state.append(s)
    return m


def poll_pos(srv, servo_id):
    c = GetBusServoCmd()
    c.id = servo_id
    c.get_position = 1
    try:
        r = srv([c])
        if r.success and r.state and r.state[0].position:
            return r.state[0].position[0], time.monotonic()
    except Exception:
        pass
    return None, None


def poll_pos_temp(srv, servo_id):
    cmds = []
    for f in ("get_position", "get_temperature"):
        c = GetBusServoCmd()
        c.id = servo_id
        setattr(c, f, 1)
        cmds.append(c)
    try:
        r = srv(cmds)
        if r.success and r.state:
            s = r.state[0]
            pos = s.position[0] if s.position else None
            temp = s.temperature[0] if s.temperature else None
            return pos, temp
    except Exception:
        pass
    return None, None


def phase_shift_ms(times, actuals, targets):
    """Cross-correlation on uniform 1ms grid → lag in ms."""
    t = np.array(times)
    a = np.array(actuals)
    g = np.array(targets)
    u = np.arange(t[0], t[-1], 0.001)
    az = np.interp(u, t, a) - np.mean(a)
    gz = np.interp(u, t, g) - np.mean(g)
    lags = np.arange(-len(gz) + 1, len(gz))
    return float(lags[np.argmax(np.correlate(az, gz, mode="full"))])


def _hdr(title):
    print(f"\n{'═'*64}\n  {title}\n{'═'*64}")


def _pause(prompt):
    input(f"\n  ▶  {prompt}  [Enter to continue] ")


# Standing foot positions from kinematics script (X, Y, Z per leg: FR, FL, BR, BL)
_STAND_FEET = np.array(
    [
        [-0.01, -0.01, -0.01, -0.01],  # X
        [0.0, 0.0, 0.0, 0.0],  # Y
        [-0.1, -0.1, -0.1, -0.1],
    ]
)  # Z

_stand_angle_pub = [None]  # lazily initialised


def go_to_stand(duration=1.5, repeat_s=3.0):
    """Command robot to standing pose using IK. Falls back to servo 500 if service unavailable."""
    # Lazy-init publisher
    if _stand_angle_pub[0] is None:
        _stand_angle_pub[0] = rospy.Publisher(
            "/ros_robot_controller/robot/set_joint_angle", SetJointAngle, queue_size=1
        )
        rospy.sleep(0.3)  # allow publisher to register

    try:
        rospy.wait_for_service("/ros_robot_controller/robot/set_leg_ik", timeout=3.0)
        ik = rospy.ServiceProxy("/ros_robot_controller/robot/set_leg_ik", SetLegIK)
        res = ik(_STAND_FEET.reshape(12).tolist())
        if res.success:
            msg = SetJointAngle()
            msg.joint_angle = res.joint_angle
            msg.duration = duration
            print(f"  Commanding standing pose via IK ({repeat_s:.0f}s) ...")
            t0 = time.monotonic()
            while time.monotonic() - t0 < repeat_s:
                _stand_angle_pub[0].publish(msg)
                rospy.sleep(0.2)
            print(f"  Stand pose sent. Waiting 2s to settle ...")
            rospy.sleep(2.0)
            return
        else:
            print("  WARN: IK service returned failure. Falling back to servo 500.")
    except (rospy.ROSException, rospy.ServiceException) as e:
        print(f"  WARN: IK service unavailable ({e}). Falling back to servo 500.")

    # Fallback: command all servos to neutral
    neutral_msg = SetBusServoState()
    neutral_msg.duration = duration
    for i in range(1, 13):
        s = BusServoState()
        s.present_id = [1, i]
        s.position = [1, get_neutral(i)]
        neutral_msg.state.append(s)
    # Use a temporary publisher since we may not have pub in scope here
    tmp = rospy.Publisher(
        "/ros_robot_controller/bus_servo/set_state", SetBusServoState, queue_size=10
    )
    rospy.sleep(0.3)
    t0 = time.monotonic()
    while time.monotonic() - t0 < repeat_s:
        tmp.publish(neutral_msg)
        rospy.sleep(0.2)
    rospy.sleep(2.0)


# ══════════════════════════════════════════════════════════════════════════════
# CATEGORY A — COMMS / TIMING
# ══════════════════════════════════════════════════════════════════════════════


def test_1_write_only(pub, duration=60.0):
    _hdr(f"TEST 1 · Write-Only Sustained Publish Rate  ({duration}s)")
    msg = make_msg(5, get_neutral(5))
    times = []
    rate = rospy.Rate(100)
    bat = read_bat()
    print("  Running 100 Hz write loop …")
    t0 = time.monotonic()
    while time.monotonic() - t0 < duration and not rospy.is_shutdown():
        a = time.monotonic()
        pub.publish(msg)
        times.append((time.monotonic() - a) * 1e3)
        rate.sleep()
    t = np.array(times)
    hz = len(t) / (time.monotonic() - t0)
    print(
        f"  n={len(t)}  hz={hz:.2f}  mean={np.mean(t):.3f}ms  p99={np.percentile(t,99):.2f}ms  max={np.max(t):.2f}ms"
    )
    save_result(
        "test1_write_only",
        dict(
            n=len(t),
            actual_hz=float(hz),
            mean_ms=float(np.mean(t)),
            p99_ms=float(np.percentile(t, 99)),
            max_ms=float(np.max(t)),
            std_ms=float(np.std(t)),
            battery_mv_at_start=bat,
        ),
    )


def test_2_batch(pub, duration=60.0):
    _hdr(f"TEST 2 · 12-Servo Batch Publish Rate  ({duration}s)")
    msg = SetBusServoState()
    msg.duration = 0.01
    for i in range(1, 13):
        s = BusServoState()
        s.present_id = [1, i]
        s.position = [1, get_neutral(i)]
        msg.state.append(s)
    times = []
    rate = rospy.Rate(100)
    bat = read_bat()
    print("  Running 100 Hz 12-servo batch loop …")
    t0 = time.monotonic()
    while time.monotonic() - t0 < duration and not rospy.is_shutdown():
        a = time.monotonic()
        pub.publish(msg)
        times.append((time.monotonic() - a) * 1e3)
        rate.sleep()
    t = np.array(times)
    hz = len(t) / (time.monotonic() - t0)
    print(
        f"  n={len(t)}  hz={hz:.2f}  mean={np.mean(t):.3f}ms  p99={np.percentile(t,99):.2f}ms  max={np.max(t):.2f}ms"
    )
    save_result(
        "test2_batch",
        dict(
            n=len(t),
            actual_hz=float(hz),
            mean_ms=float(np.mean(t)),
            p99_ms=float(np.percentile(t, 99)),
            max_ms=float(np.max(t)),
            std_ms=float(np.std(t)),
            battery_mv_at_start=bat,
        ),
    )


def test_8_rtt(pub, srv, servo_id=5, n=300):
    _hdr(f"TEST 8 · Round-Trip Latency & Jitter  (servo={servo_id}, n={n})")
    cmd = GetBusServoCmd()
    cmd.id = servo_id
    cmd.get_position = 1
    msg = make_msg(servo_id, get_neutral(servo_id))
    rtts = []
    gaps = []
    prev = time.monotonic()
    bat = read_bat()
    for _ in range(n):
        if rospy.is_shutdown():
            break
        pub.publish(msg)
        tw = time.monotonic()
        try:
            r = srv([cmd])
            tr = time.monotonic()
            if r.success:
                rtts.append((tr - tw) * 1e3)
                gaps.append(tr - prev)
                prev = tr
        except Exception:
            pass
    r = np.array(rtts)
    poll_hz = 1.0 / np.mean(gaps[1:]) if len(gaps) > 1 else 0.0
    print(
        f"  n={len(r)}  mean={np.mean(r):.2f}ms  std={np.std(r):.2f}ms  "
        f"p5={np.percentile(r,5):.1f}ms  p95={np.percentile(r,95):.1f}ms  poll_hz={poll_hz:.1f}"
    )
    print(
        f"  ➜ DR_LATENCY_RANGE suggestion: ({np.percentile(r,5):.0f}, {np.percentile(r,95):.0f}) ms"
    )
    save_result(
        "test8_rtt",
        dict(
            n=len(r),
            mean_ms=float(np.mean(r)),
            std_ms=float(np.std(r)),
            min_ms=float(np.min(r)),
            max_ms=float(np.max(r)),
            p5_ms=float(np.percentile(r, 5)),
            p95_ms=float(np.percentile(r, 95)),
            effective_poll_hz=float(poll_hz),
            battery_mv_at_start=bat,
        ),
    )


# ══════════════════════════════════════════════════════════════════════════════
# CATEGORY B — ACTUATOR DYNAMICS
# ══════════════════════════════════════════════════════════════════════════════


def test_4_voltage_sweep(pub, srv, servo_id=4, freq=2.0, duration=15.0):
    _hdr(f"TEST 4 · Loaded Sine Sweep + Phase Shift  (servo={servo_id}, freq={freq}Hz)")
    cmd = GetBusServoCmd()
    cmd.id = servo_id
    cmd.get_position = 1
    amp_rad = 0.25
    base = get_neutral(servo_id)
    times = []
    actuals = []
    bat_samples = []
    bat = read_bat()
    msg = SetBusServoState()
    msg.duration = 0.01
    s = BusServoState()
    s.present_id = [1, servo_id]
    msg.state = [s]
    rate = rospy.Rate(100)
    t0 = time.monotonic()
    while time.monotonic() - t0 < duration and not rospy.is_shutdown():
        t = time.monotonic() - t0
        tgt = servo_to_rad(base, base) + amp_rad * math.sin(2 * math.pi * freq * t)
        s.position = [1, int(clamp_pos(servo_id, rad_to_servo(tgt, base)))]
        msg.state = [s]
        pub.publish(msg)
        if read_bat() is not None:
            bat_samples.append(read_bat())
        try:
            r = srv([cmd])
            if r.success and r.state and r.state[0].position:
                actuals.append(r.state[0].position[0])
                times.append(time.monotonic() - t0)
        except rospy.ServiceException as e:
            print(f"  ServiceException: {e}")
            break
        rate.sleep()
    tgt_units = [
        rad_to_servo(
            servo_to_rad(base, base) + amp_rad * math.sin(2 * math.pi * freq * t), base
        )
        for t in times
    ]
    amp_tgt = rad_to_servo(amp_rad, base) - base
    amp_act = float(np.std(actuals) * math.sqrt(2))
    amp_pct = amp_act / amp_tgt * 100 if amp_tgt > 0 else 0.0
    lag_ms = phase_shift_ms(times, actuals, tgt_units) if len(times) > 10 else None
    bat_stats = (
        dict(mean_mv=float(np.mean(bat_samples)), min_mv=float(np.min(bat_samples)))
        if bat_samples
        else {}
    )
    print(
        f"  samples={len(actuals)}  amplitude_pct={amp_pct:.1f}%  phase_lag={lag_ms:.1f}ms"
    )
    if bat_stats:
        print(
            f"  battery: mean={bat_stats['mean_mv']:.0f}mV  min={bat_stats['min_mv']:.0f}mV"
        )
    save_result(
        "test4_sine_sweep",
        dict(
            servo_id=servo_id,
            freq_hz=freq,
            amplitude_pct=amp_pct,
            phase_shift_ms=lag_ms,
            battery=bat_stats,
            battery_mv_at_start=bat,
            n_samples=len(actuals),
        ),
    )


def test_5_preemption(pub, srv, servo_id=5):
    _hdr(f"TEST 5 · Command Preemption  (servo={servo_id})")
    bat = read_bat()
    base = get_neutral(servo_id)
    low, high = SAFE_LIMITS.get(servo_id, (base - 300, base + 300))
    pub.publish(make_msg(servo_id, base, 0.5))
    rospy.sleep(1.0)
    print(f"  Sending target A={high} (500ms) …")
    pub.publish(make_msg(servo_id, high, 0.5))
    print("  Waiting 50ms …")
    rospy.sleep(0.05)
    print(f"  Sending target B={low} (500ms) …")
    pub.publish(make_msg(servo_id, low, 0.5))
    cmd = GetBusServoCmd()
    cmd.id = servo_id
    cmd.get_position = 1
    positions = []
    t0 = time.monotonic()
    while time.monotonic() - t0 < 1.0:
        try:
            r = srv([cmd])
            if r.success and r.state and r.state[0].position:
                positions.append(r.state[0].position[0])
        except Exception:
            pass
    mx = max(positions) if positions else 0
    passed = mx <= base + ((high - base) * 0.4)
    print(
        f"  Max position reached: {mx}  →  {'✅ PREEMPTED' if passed else f'❌ FAILED (continued to {high})'}"
    )
    save_result(
        "test5_preemption",
        dict(
            servo_id=servo_id,
            max_pos_reached=mx,
            passed=passed,
            battery_mv_at_start=bat,
        ),
    )


def test_6_bode(pub, srv, servo_id=5, joint="thigh"):
    _hdr(f"TEST 6 · Frequency Response (Bode)  (joint={joint}, servo={servo_id})")
    bat = read_bat()
    amp_rad = 0.2
    results = []
    BODE_FREQS_EXTENDED = [0.25, 0.5, 1.0, 1.5, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0, 10.0]
    for f in BODE_FREQS_EXTENDED:
        n_cycles = 10
        window_s = n_cycles / f
        base = get_neutral(servo_id)
        print(f"  Sweeping {f} Hz ({n_cycles} cycles, {window_s:.1f}s window) ...")
        t0 = time.monotonic()
        times = []
        actuals = []
        msg = SetBusServoState()
        msg.duration = 0.01
        s = BusServoState()
        s.present_id = [1, servo_id]
        msg.state = [s]
        rate = rospy.Rate(100)
        while time.monotonic() - t0 < window_s and not rospy.is_shutdown():
            t = time.monotonic() - t0
            tgt = servo_to_rad(base, base) + amp_rad * math.sin(2 * math.pi * f * t)
            s.position = [1, int(clamp_pos(servo_id, rad_to_servo(tgt, base)))]
            pub.publish(msg)
            pos, _ = poll_pos(srv, servo_id)
            if pos:
                actuals.append(pos)
                times.append(time.monotonic() - t0)
            rate.sleep()
        tgt_units = [
            rad_to_servo(
                servo_to_rad(base, base) + amp_rad * math.sin(2 * math.pi * f * t), base
            )
            for t in times
        ]
        amp_tgt = rad_to_servo(amp_rad, base) - base
        amp_act = float(np.std(actuals) * math.sqrt(2)) if len(actuals) > 10 else 0
        gain_db = (
            20 * math.log10(amp_act / amp_tgt) if (amp_tgt > 0 and amp_act > 0) else -99
        )
        lag_ms = phase_shift_ms(times, actuals, tgt_units) if len(times) > 10 else 0
        phase_deg = -(lag_ms / 1000.0) * f * 360.0
        results.append(
            {
                "freq_hz": f,
                "gain_db": gain_db,
                "phase_deg": phase_deg,
                "n_cycles": n_cycles,
                "window_s": window_s,
                "n_samples": len(actuals),
            }
        )
        print(
            f"    gain={gain_db:.2f} dB  phase={phase_deg:.1f}°  samples={len(actuals)}"
        )
        if gain_db > 0.05:
            print(
                f"    WARN: Positive gain at {f} Hz — may be amplitude estimator bias."
            )
    neg3db_freq = None
    for i in range(len(results) - 1):
        if results[i]["gain_db"] >= -3.0 and results[i + 1]["gain_db"] < -3.0:
            neg3db_freq = (results[i]["freq_hz"] + results[i + 1]["freq_hz"]) / 2.0
            break
    print(
        f"\n  -3 dB bandwidth: {'~'+str(neg3db_freq)+' Hz' if neg3db_freq else 'not reached — extend BODE_FREQS_EXTENDED'}"
    )
    save_result(
        f"test6_bode_{joint}",
        dict(
            joint=joint,
            servo_id=servo_id,
            bode=results,
            neg3db_bandwidth_hz=neg3db_freq,
            battery_mv_at_start=bat,
        ),
    )


def test_7_step(pub, srv, servo_id=5, joint="thigh"):
    _hdr(f"TEST 7 · Step Response  (joint={joint}, servo={servo_id})")
    bat = read_bat()
    base = get_neutral(servo_id)
    pub.publish(make_msg(servo_id, base - 100, 0.5))
    rospy.sleep(1.0)
    print(f"  Sending instantaneous step {base - 100} → {base + 100} ...")
    pub.publish(make_msg(servo_id, base + 100, 0.0))
    t0 = time.monotonic()
    times = []
    actuals = []
    while time.monotonic() - t0 < 0.5:
        pos, t = poll_pos(srv, servo_id)
        if pos:
            actuals.append(pos)
            times.append(t - t0)
    actuals = np.array(actuals)
    if len(actuals) < 5:
        print("  ❌ Failed to collect enough samples.")
        return
    final_val = np.mean(actuals[-5:])
    start_val = actuals[0]
    span = final_val - start_val
    t_10 = times[np.argmax(actuals >= start_val + 0.10 * span)]
    t_90 = times[np.argmax(actuals >= start_val + 0.90 * span)]
    rise_time_ms = (t_90 - t_10) * 1000.0 if span > 0 else 0
    overshoot_pct = (
        max(0, (np.max(actuals) - final_val) / span * 100) if span > 0 else 0
    )
    settling_time_ms = None
    for i in range(len(actuals) - 1, -1, -1):
        if abs(actuals[i] - final_val) > 0.02 * span:
            if i + 1 < len(times):
                settling_time_ms = times[i + 1] * 1000.0
            break
    bw_estimate = 0.35 / (rise_time_ms / 1000.0) if rise_time_ms > 0 else 0
    print(
        f"  Rise time: {rise_time_ms:.1f} ms  Overshoot: {overshoot_pct:.1f}%  BW(slew-est): {bw_estimate:.1f} Hz"
    )
    if settling_time_ms:
        print(f"  Settling (2%): {settling_time_ms:.1f} ms")
    save_result(
        f"test7_step_{joint}",
        dict(
            joint=joint,
            servo_id=servo_id,
            rise_time_ms=rise_time_ms,
            overshoot_pct=overshoot_pct,
            settling_time_ms=settling_time_ms,
            bandwidth_hz_slew_est=bw_estimate,
            note="bandwidth_hz is slew-rate estimate only; compare with test6_bode neg3db_bandwidth_hz",
            battery_mv_at_start=bat,
        ),
    )


def test_9_backlash(pub, srv, joint="calf"):
    servo_id = JOINT_MAP.get(joint, 4)
    _hdr(f"TEST 9 · Friction/Backlash (joint={joint}, servo={servo_id})")
    bat = read_bat()

    def settle_and_sample(target, n_samples=20, settle_s=1.5):
        """Command target, wait for servo to settle, return mean position over n_samples."""
        pub.publish(make_msg(servo_id, target, 0.5))
        rospy.sleep(settle_s)  # wait for full settle before sampling
        samples = []
        for _ in range(n_samples):
            pos, _ = poll_pos(srv, servo_id)
            if pos is not None:
                samples.append(pos)
            rospy.sleep(0.02)
        return float(np.mean(samples)) if samples else None

    base = get_neutral(servo_id)
    print(
        f"  Measuring settled position at target={base} approached from BELOW ({base-50} -> {base}) ..."
    )
    pub.publish(make_msg(servo_id, base - 50, 1.0))
    rospy.sleep(1.5)  # move to lower bound
    pos_from_below = settle_and_sample(base)

    print(
        f"  Measuring settled position at target={base} approached from ABOVE ({base+50} -> {base}) ..."
    )
    pub.publish(make_msg(servo_id, base + 50, 1.0))
    rospy.sleep(1.5)  # move to upper bound
    pos_from_above = settle_and_sample(base)

    if pos_from_below is None or pos_from_above is None:
        print("  ❌ Failed to collect settled samples.")
        backlash_units = 0.0
        backlash_rad = 0.0
    else:
        backlash_units = float(abs(pos_from_above - pos_from_below))
        backlash_rad = float(backlash_units * RAD_PER_UNIT)
        print(f"  Approached from below: {pos_from_below:.2f} units")
        print(f"  Approached from above: {pos_from_above:.2f} units")
        print(f"  Backlash: {backlash_units:.2f} units ({backlash_rad:.5f} rad)")
        if backlash_units < 1.0:
            print(
                "  NOTE: Result < 1 encoder unit — below quantisation floor. True backlash is [0, 0.00419] rad."
            )

    save_result(
        f"test9_backlash_{joint}",
        dict(
            servo_id=servo_id,
            joint=joint,
            backlash_rad=backlash_rad,
            backlash_units=backlash_units,
            pos_from_below=pos_from_below,
            pos_from_above=pos_from_above,
            battery_mv_at_start=bat,
        ),
    )

    # Compute linkage backlash if both locations measured
    db = load_db()
    if "test9_backlash_calf" in db and "test9_backlash_thigh" in db:
        c = db["test9_backlash_calf"]["latest"].get("backlash_rad", 0)
        t_b = db["test9_backlash_thigh"]["latest"].get("backlash_rad", 0)
        linkage_rad = max(0, c - t_b)
        print(f"  ➜ Linkage Backlash: {linkage_rad:.5f} rad")
        save_result(
            "test9_backlash_linkage",
            dict(
                linkage_backlash_rad=linkage_rad,
                timestamp=time.strftime("%Y-%m-%dT%H:%M:%S"),
            ),
        )


# ══════════════════════════════════════════════════════════════════════════════
# CATEGORY C — SENSORS
# ══════════════════════════════════════════════════════════════════════════════


def test_10_imu():
    _hdr("TEST 10 · IMU Static Characterisation")
    if not HAS_IMU:
        print("  ❌ ROS sensor_msgs not installed.")
        return

    bat = read_bat()
    # Probe in priority order — ROSpug driver publishes on imu_raw (private topic → /ros_robot_controller/imu_raw)
    topic = None
    for t in [
        "/ros_robot_controller/imu_raw",
        "/imu/data",
        "/imu/raw",
        "/ros_robot_controller/imu",
    ]:
        try:
            rospy.wait_for_message(t, Imu, timeout=1.5)
            topic = t
            break
        except rospy.ROSException:
            pass

    if not topic:
        print("  ❌ No IMU messages received on standard topics.")
        return

    print(f"  Collecting IMU data for 5s from {topic} (Keep robot stationary!) ...")
    acc = []
    gyro = []
    t0 = time.monotonic()

    def imu_cb(msg):
        acc.append(
            [
                msg.linear_acceleration.x,
                msg.linear_acceleration.y,
                msg.linear_acceleration.z,
            ]
        )
        gyro.append(
            [msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z]
        )

    sub = rospy.Subscriber(topic, Imu, imu_cb)
    while time.monotonic() - t0 < 5.0:
        rospy.sleep(0.1)
    sub.unregister()

    a = np.array(acc)
    g = np.array(gyro)
    acc_mean = np.mean(a, axis=0)
    acc_std = np.std(a, axis=0)
    gyr_mean = np.mean(g, axis=0)
    gyr_std = np.std(g, axis=0)

    print(f"  Gyro bias: {gyr_mean} rad/s")
    print(f"  Gyro noise (std): {gyr_std} rad/s")
    print(f"  Accel noise (std): {acc_std} m/s²")

    save_result(
        "test10_imu",
        dict(
            topic=topic,
            gyro_bias_rad_s=gyr_mean.tolist(),
            gyro_noise_std=gyr_std.tolist(),
            accel_bias_ms2=acc_mean.tolist(),
            accel_noise_std=acc_std.tolist(),
            battery_mv_at_start=bat,
            n_samples=len(a),
        ),
    )


def test_11_encoder(pub, srv, servo_id=5):
    _hdr(f"TEST 11 · Encoder Velocity Noise  (servo={servo_id})")
    poll_hz = require(
        "test8_rtt",
        "effective_poll_hz",
        "Run Test 8 first. Test 11 requires measured poll rate.",
    )
    bat = read_bat()

    base = get_neutral(servo_id)
    print(f"  Using measured poll rate: {poll_hz:.1f} Hz")
    pub.publish(make_msg(servo_id, base, 1.0))
    rospy.sleep(1.0)

    print("  Polling stationary servo for 2s ...")
    t0 = time.monotonic()
    actuals = []
    times = []
    while time.monotonic() - t0 < 2.0:
        pos, t = poll_pos(srv, servo_id)
        if pos:
            actuals.append(pos)
            times.append(t)

    a = np.array(actuals)
    a_rad = (a - base) * RAD_PER_UNIT

    quant_rad = RAD_PER_UNIT

    # Velocity via finite diff
    dt = 1.0 / poll_hz if poll_hz > 0 else 0.01
    vel = np.diff(a_rad) / dt if dt > 0 else np.zeros_like(a_rad[:-1])
    vel_noise = np.std(vel)

    print(f"  Position Quantisation: {quant_rad:.5f} rad")
    print(f"  Velocity Noise (std): {vel_noise:.4f} rad/s")

    save_result(
        "test11_encoder",
        dict(
            servo_id=servo_id,
            position_quant_rad=quant_rad,
            velocity_noise_std_rad_s=float(vel_noise),
            poll_hz_used=poll_hz,
            battery_mv_at_start=bat,
        ),
    )


# ══════════════════════════════════════════════════════════════════════════════
# CATEGORY D — ELECTRICAL
# ══════════════════════════════════════════════════════════════════════════════


def test_12_electrical():
    _hdr("TEST 12 · Voltage Sag (Idle / Active)")
    bat = read_bat()
    print(f"  NOTE: This robot driver does not report current (A).")
    print(f"  Initial Idle Battery Voltage: {bat} mV")

    print("  Commanding 12 servos to hold position actively for 5s ...")
    msg = SetBusServoState()
    msg.duration = 0.5
    pub = rospy.Publisher(
        "/ros_robot_controller/bus_servo/set_state", SetBusServoState, queue_size=10
    )
    for i in range(1, 13):
        s = BusServoState()
        s.present_id = [1, i]
        s.position = [1, get_neutral(i)]
        msg.state.append(s)
    pub.publish(msg)

    bat_samples = []
    t0 = time.monotonic()
    while time.monotonic() - t0 < 5.0:
        b = read_bat()
        if b:
            bat_samples.append(b)
        rospy.sleep(0.1)

    min_bat = np.min(bat_samples) if bat_samples else bat
    sag = bat - min_bat if bat and min_bat else 0
    print(f"  Min Battery Voltage under hold: {min_bat} mV (Sag: {sag} mV)")

    save_result(
        "test12_electrical",
        dict(
            idle_battery_mv=bat,
            hold_battery_min_mv=float(min_bat),
            hold_battery_sag_mv=float(sag),
            note="Current not available in driver.",
        ),
    )


# ══════════════════════════════════════════════════════════════════════════════
# CATEGORY E — MANUAL / GUIDED
# ══════════════════════════════════════════════════════════════════════════════

# Calf servo definitions for Test 13
_CALF_SERVOS = [
    (6, "FL"),  # Front-Left  calf
    (3, "FR"),  # Front-Right calf
    (12, "BL"),  # Back-Left   calf
    (9, "BR"),  # Back-Right  calf
]


def _run_fourbar_single(pub, srv, servo_id, leg_label):
    """
    Runs the four-bar linkage wizard for a single calf servo.
    Commands the servo through its safe range in ascending then descending order,
    prompts the user to measure physical output angle at each step, and saves
    the result as test13_fourbar_{leg_label} in hw_characterisation.json.

    Returns the result dict, or None if aborted.
    """
    print(f"\n  ─── {leg_label} Calf (Servo ID {servo_id}) ───")
    print(f"  Servo under test: ID {servo_id} ({leg_label} calf)")
    print("  You need a protractor/goniometer or phone clinometer app.")
    print("  At each step, the servo will move and hold. Measure the PHYSICAL")
    print("  output angle of the calf link and type it in (degrees).")
    print("  Press Enter WITHOUT a value to skip this servo.")

    low, high = SAFE_LIMITS.get(servo_id, (200, 800))
    step_size = max(50, (high - low) // 6)
    units = list(range(low, high + 1, step_size))
    if high not in units:
        units.append(high)

    asc = []
    desc = []

    print(f"\n  Ascending Sweep ({low} \u2192 {high})")
    for u in units:
        pub.publish(make_msg(servo_id, u, 1.0))
        rospy.sleep(1.2)
        pos, _ = poll_pos(srv, servo_id)
        print(f"  Commanded: {u:4d}  |  Confirmed: {pos:4d}")
        val = input(f"  [{leg_label}] Output angle (deg) [Enter=skip servo]: ")
        if not val.strip():
            print(f"  Skipping {leg_label} calf.")
            return None
        asc.append(float(val))

    print(f"\n  Descending Sweep ({high} \u2192 {low})")
    for u in reversed(units):
        pub.publish(make_msg(servo_id, u, 1.0))
        rospy.sleep(1.2)
        pos, _ = poll_pos(srv, servo_id)
        print(f"  Commanded: {u:4d}  |  Confirmed: {pos:4d}")
        val = input(f"  [{leg_label}] Output angle (deg) [Enter=skip servo]: ")
        if not val.strip():
            print(f"  Skipping {leg_label} calf.")
            return None
        desc.insert(0, float(val))

    hyst = [abs(d - a) for a, d in zip(asc, desc)]
    max_hyst = max(hyst)
    mean_curve = [(a + d) / 2.0 for a, d in zip(asc, desc)]

    print(f"  [{leg_label}] Max hysteresis : {max_hyst:.2f}\u00b0")
    if max_hyst > 1.0:
        print(f"  WARN: Hysteresis >1\u00b0. Use mean curve for MuJoCo kinematics.")

    result = dict(
        servo_id=servo_id,
        leg=leg_label,
        input_units=units,
        output_curve_ascending=asc,
        output_curve_descending=desc,
        output_curve_mean=mean_curve,
        hysteresis_deg=hyst,
        linkage_hysteresis_max_deg=max_hyst,
    )
    save_result(f"test13_fourbar_{leg_label}", result)
    return result


def test_13_fourbar(pub, srv):
    """
    Four-bar linkage wizard: sweeps all 4 calf servos (FL, FR, BL, BR),
    collects user-measured physical output angles, and saves per-servo results
    plus a combined test13_fourbar_all summary.
    """
    _hdr("TEST 13 \u00b7 Four-Bar Linkage Wizard \u2014 All Calf Servos")
    print("  This test sweeps all four calf servos sequentially.")
    print("  For each servo you will measure the physical output angle at each")
    print("  commanded PWM step using a protractor or phone clinometer.")
    print("  You may skip individual servos by pressing Enter at the first prompt.")

    all_results = {}
    for servo_id, leg_label in _CALF_SERVOS:
        result = _run_fourbar_single(pub, srv, servo_id, leg_label)
        if result is not None:
            all_results[leg_label] = result

    if not all_results:
        print("  No calf data collected — aborting Test 13.")
        return

    # Combined summary: list mean curves per leg
    combined = {
        leg: {
            "servo_id": r["servo_id"],
            "input_units": r["input_units"],
            "output_curve_mean": r["output_curve_mean"],
            "linkage_hysteresis_max_deg": r["linkage_hysteresis_max_deg"],
        }
        for leg, r in all_results.items()
    }
    save_result("test13_fourbar_all", combined)
    print(f"  \u2705  All-calf summary saved as test13_fourbar_all.")


def test_14_mass():
    _hdr("TEST 14 · Mass / Inertia Wizard")
    print("  Enter link masses in grams (g) when prompted. [skip=Enter]")
    links = ["Base (incl Jetson/Battery)", "Thigh", "Calf"]
    data = {}
    for l in links:
        v = input(f"  Mass of {l} (g): ")
        if not v.strip():
            return
        data[l] = float(v) / 1000.0  # to kg

    save_result("test14_mass", data)


def test_15_friction():
    _hdr("TEST 15 · Contact Friction Wizard")
    print("  Tilt the robot on the surface until it slips. Enter the slip angle.")
    v = input("  Slip angle (deg): ")
    if not v.strip():
        return
    ang = float(v)
    mu = math.tan(math.radians(ang))
    print(f"  Estimated friction coefficient (μ) = {mu:.3f}")
    save_result("test15_friction", dict(slip_angle_deg=ang, friction_coeff=mu))


def test_16_torque_wizard():
    _hdr("TEST 16 · Torque Constant Wizard (Manual Entry)")
    print("  Since no bidirectional mass rig is available, enter measured Kt.")
    v = input("  Enter calibrated Kt (Nm/A) [skip=Enter]: ")
    if not v.strip():
        return
    save_result(
        "test16_torque_constant",
        dict(Kt_cw_nm_per_a=float(v), Kt_ccw_nm_per_a=float(v), note="Manual entry"),
    )


def test_17_compliance_wizard():
    _hdr("TEST 17 · Joint Compliance Wizard (Manual Entry)")
    v = input("  Enter measured joint stiffness (Nm/rad) [skip=Enter]: ")
    if not v.strip():
        return
    save_result(
        "test17_compliance", dict(stiffness_nm_per_rad=float(v), note="Manual entry")
    )


def test_21_bode_under_load(pub, srv):
    _hdr("TEST 21 · Bode Under Load (12-servo bus contention on ALL servos)")
    bat_start = read_bat()
    amp_rad = 0.2
    BODE_FREQS_EXTENDED = [0.25, 0.5, 1.0, 1.5, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0, 10.0]

    # Pre-compute neutral positions for all 12 servos to hold robot steady
    all_servos = list(range(1, 13))
    neutrals = {sid: get_neutral(sid) for sid in all_servos}

    # Build batch message template
    msg = SetBusServoState()
    msg.duration = 0.01
    states = []
    for sid in all_servos:
        s = BusServoState()
        s.present_id = [1, sid]
        s.position = [1, int(neutrals[sid])]
        states.append(s)
    msg.state = states

    all_results = {"metadata": {"battery_start_mv": bat_start}, "servos": {}}

    for test_servo_id in all_servos:
        print(f"\n--- Testing Servo {test_servo_id} ---")
        base = neutrals[test_servo_id]
        results = []

        for f in BODE_FREQS_EXTENDED:
            n_cycles = 10
            window_s = n_cycles / f
            print(f"  Sweeping {f} Hz ({n_cycles} cycles, {window_s:.1f}s window) ...")
            t0 = time.monotonic()
            times = []
            actuals = []
            rate = rospy.Rate(100)

            loop_count = 0
            while time.monotonic() - t0 < window_s and not rospy.is_shutdown():
                t = time.monotonic() - t0
                tgt = servo_to_rad(base, base) + amp_rad * math.sin(2 * math.pi * f * t)

                # Send commands to ALL 12 servos at ~33 Hz to mimic real trot load,
                # but command the test servo at 100 Hz for precise bode plotting.
                if loop_count % 3 == 0:
                    msg.state[test_servo_id - 1].position = [
                        1,
                        int(clamp_pos(test_servo_id, rad_to_servo(tgt, base))),
                    ]
                    pub.publish(msg)
                else:
                    msg_single = make_msg(test_servo_id, rad_to_servo(tgt, base), 0.01)
                    pub.publish(msg_single)

                pos, _ = poll_pos(srv, test_servo_id)
                if pos:
                    actuals.append(pos)
                    times.append(time.monotonic() - t0)

                loop_count += 1
                rate.sleep()

            tgt_units = [
                rad_to_servo(
                    servo_to_rad(base, base) + amp_rad * math.sin(2 * math.pi * f * t),
                    base,
                )
                for t in times
            ]
            amp_tgt = rad_to_servo(amp_rad, base) - base
            amp_act = float(np.std(actuals) * math.sqrt(2)) if len(actuals) > 10 else 0
            gain_db = (
                20 * math.log10(amp_act / amp_tgt)
                if (amp_tgt > 0 and amp_act > 0)
                else -99
            )
            lag_ms = phase_shift_ms(times, actuals, tgt_units) if len(times) > 10 else 0
            phase_deg = -(lag_ms / 1000.0) * f * 360.0
            results.append(
                {
                    "freq_hz": f,
                    "gain_db": gain_db,
                    "phase_deg": phase_deg,
                    "n_cycles": n_cycles,
                    "window_s": window_s,
                    "n_samples": len(actuals),
                }
            )
            print(f"    gain={gain_db:.2f} dB  phase={phase_deg:.1f}°")

        neg3db_freq = None
        for i in range(len(results) - 1):
            if results[i]["gain_db"] >= -3.0 and results[i + 1]["gain_db"] < -3.0:
                neg3db_freq = (results[i]["freq_hz"] + results[i + 1]["freq_hz"]) / 2.0
                break
        print(
            f"  -3 dB bandwidth under load for servo {test_servo_id}: {'~'+str(neg3db_freq)+' Hz' if neg3db_freq else 'not reached'}"
        )

        all_results["servos"][test_servo_id] = {
            "neg3db_bandwidth_hz": neg3db_freq,
            "bode": results,
        }

    bat_end = read_bat()
    all_results["metadata"]["battery_end_mv"] = bat_end

    import os, json
    script_dir = os.path.dirname(os.path.abspath(__file__))
    out_path = os.path.join(script_dir, 'Actuator_bandwidth.json')
    with open(out_path, 'w') as f:
        json.dump(all_results, f, indent=2)
    print(f"\n✅ All 12 servos tested. Saved to {out_path}")


# ══════════════════════════════════════════════════════════════════════════════
# MAIN RUNNER
# ══════════════════════════════════════════════════════════════════════════════

if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--test", type=str, required=True, help='Test number to run (1-17), or "all"'
    )
    parser.add_argument(
        "--servo", type=int, default=5, help="Servo ID for single-servo tests"
    )
    parser.add_argument("--freq", type=float, default=2.0, help="Frequency for Test 4")
    parser.add_argument(
        "--joint",
        type=str,
        choices=["hip", "thigh", "calf"],
        default="thigh",
        help="Joint for Tests 6, 7, 9",
    )
    args = parser.parse_args()

    if args.test == "all":
        print("\n=== RUNNING FULL SUITE ===")
        print("Phase 1: Suspended in Air (Tests 8, 1, 2, 11, 7, 6, 4, 5, 9)")
        pub, srv = setup_ros()
        test_8_rtt(pub, srv, args.servo)
        test_1_write_only(pub)
        test_2_batch(pub)
        test_11_encoder(pub, srv, JOINT_MAP["thigh"])
        for jname in JOINT_MAP:
            sid = JOINT_MAP[jname]
            test_7_step(pub, srv, sid, jname)
        for jname in JOINT_MAP:
            sid = JOINT_MAP[jname]
            test_6_bode(pub, srv, sid, jname)
        test_4_voltage_sweep(pub, srv, JOINT_MAP["thigh"], args.freq)
        test_5_preemption(pub, srv, JOINT_MAP["thigh"])
        for jname in JOINT_MAP:
            test_9_backlash(pub, srv, jname)

        print("\n=== PHASE 1 COMPLETE ===")
        go_to_stand()

        _hdr("PAUSE: PLACE ROBOT ON GROUND")
        print(
            "  The robot should now be standing on the ground to bear its own weight."
        )
        print("  This is required for Test 12 (Voltage Sag).")
        _pause("Is the robot securely on the ground?")

        test_12_electrical()
        test_10_imu()

        print("\n=== AUTOMATED TESTS COMPLETE. BEGINNING MANUAL WIZARDS ===")
        test_13_fourbar(pub, srv)
        test_14_mass()
        test_15_friction()
        test_16_torque_wizard()
        test_17_compliance_wizard()
        sys.exit(0)

    t = int(args.test)
    if t <= 13 or t == 21:
        pub, srv = setup_ros()

    if t == 1:
        test_1_write_only(pub)
    elif t == 2:
        test_2_batch(pub)
    elif t == 4:
        test_4_voltage_sweep(pub, srv, args.servo, args.freq)
    elif t == 5:
        test_5_preemption(pub, srv, args.servo)
    elif t == 6:
        test_6_bode(pub, srv, args.servo)
    elif t == 7:
        test_7_step(pub, srv, args.servo)
    elif t == 8:
        test_8_rtt(pub, srv, args.servo)
    elif t == 9:
        test_9_backlash(pub, srv, args.joint)
    elif t == 10:
        test_10_imu()
    elif t == 11:
        test_11_encoder(pub, srv, args.servo)
    elif t == 12:
        test_12_electrical()
    elif t == 13:
        test_13_fourbar(pub, srv)
    elif t == 14:
        test_14_mass()
    elif t == 15:
        test_15_friction()
    elif t == 16:
        test_16_torque_wizard()
    elif t == 17:
        test_17_compliance_wizard()
    elif t == 21:
        test_21_bode_under_load(pub, srv)
    else:
        print(f"Unknown test: {t}")
