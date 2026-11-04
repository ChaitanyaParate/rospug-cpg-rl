#!/usr/bin/env python3
"""
diag_servo_readback.py — Standalone servo position readback diagnostic.

PURPOSE
-------
Determines WHICH of three failure modes is preventing servo position readback
in pug_rl_node.py:
  Case 1: No read command is ever sent          → code fact
  Case 2: Reply is sent by servo but dropped    → bus-turnaround / timing issue
  Case 3: No bus time left in control period    → scheduling / congestion issue

Run this script directly on the Jetson Nano WITHOUT launching ROS:
  python3 diag_servo_readback.py

It tests readback under three progressively more generous timing conditions to
isolate whether the issue is turnaround timing or something deeper.

WHAT TO EXPECT
--------------
If readback works under any condition:
  → The fix is to match that timing in pug_rl_node.py. Case 2 confirmed.

If readback fails even with a 500ms wait and isolated bus:
  → The STM32 SDK has a turnaround bug, or the UART RX line is not wired.
    Examine board.enable_reception() and the direction-pin logic.

If readback works standalone but fails during the RL loop:
  → IMU poll thread is colliding on the bus. Case 3 confirmed.
    Fix: gate IMU reads and servo reads to non-overlapping time slots.
"""

import time
import sys
import statistics

# ── Board SDK Import ──────────────────────────────────────────────────────────
try:
    from ros_robot_controller.ros_robot_controller_sdk import Board
except ImportError:
    print("ERROR: ros_robot_controller_sdk not found.")
    print("Run this script on the Jetson Nano inside the catkin workspace.")
    sys.exit(1)

# ── Config ────────────────────────────────────────────────────────────────────
SERVO_IDS     = list(range(1, 13))  # All 12 servos
TEST_SERVO_ID = 1                   # Single servo used for timing sweep tests

# Turnaround delays to sweep (seconds).
# These are the delays AFTER issuing the write command before attempting a read.
# Dynamixel protocol specifies ~500 µs return delay; Hiwonder boards may need more.
TURNAROUND_DELAYS = [
    0.000,   # 0 ms   — what the RL loop effectively uses (no explicit delay)
    0.001,   # 1 ms
    0.005,   # 5 ms
    0.010,   # 10 ms  — current pug_rl_node retry gap
    0.020,   # 20 ms
    0.050,   # 50 ms
    0.100,   # 100 ms
    0.500,   # 500 ms — effectively isolated, rules out any congestion
]

RETRIES_PER_TEST = 5  # Attempts per delay level


def divider(char="─", width=60):
    print(char * width)


def test_isolated_single_servo(board, servo_id, delay_s, retries):
    """
    Issue a read command to a single servo with a specific pre-read delay.
    Returns (success: bool, latency_ms: float | None, raw_value: int | None).
    """
    for attempt in range(retries):
        time.sleep(delay_s)
        t0 = time.perf_counter()
        try:
            val = board.bus_servo_read_position(servo_id)
            latency_ms = (time.perf_counter() - t0) * 1000.0
            if val is not None and len(val) > 0:
                return True, latency_ms, int(val[0])
        except Exception as e:
            print(f"      ❌ Error during read: {repr(e)}")
            if "has no attribute" in str(e):
                sys.exit(1)
    return False, None, None


def test_all_servos_single_shot(board, delay_s):
    """
    Attempt to read all 12 servos with a fixed delay between each.
    Returns a dict {servo_id: value_or_None}.
    """
    results = {}
    for sid in SERVO_IDS:
        time.sleep(delay_s)
        try:
            val = board.bus_servo_read_position(sid)
            results[sid] = int(val[0]) if (val is not None and len(val) > 0) else None
        except Exception as e:
            print(f"  ❌ Error during read: {repr(e)}")
            if "has no attribute" in str(e):
                sys.exit(1)
            results[sid] = None
    return results


def main():
    print()
    divider("═")
    print("  SERVO READBACK DIAGNOSTIC — diag_servo_readback.py")
    divider("═")
    print()
    print(f"  Board SDK: ros_robot_controller_sdk")
    print(f"  Target servo for timing sweep: ID {TEST_SERVO_ID}")
    print(f"  Retries per timing level:      {RETRIES_PER_TEST}")
    print()

    # ── Init Board ────────────────────────────────────────────────────────────
    print("[1/4] Initializing Board()...")
    try:
        board = Board()
        board.enable_reception()
        print("      ✅ Board connected.")
    except Exception as e:
        print(f"      ❌ Board init failed: {e}")
        sys.exit(1)

    print()
    time.sleep(0.5)  # Let bus settle after init

    # ── TEST A: Timing Sweep on Single Servo ─────────────────────────────────
    divider()
    print("[2/4] TEST A: Turnaround timing sweep on servo ID", TEST_SERVO_ID)
    print("      (No write command issued — servo is at whatever position it holds)")
    divider()
    print(f"  {'Delay':>10s} | {'Result':>8s} | {'Latency':>10s} | {'PWM Value':>10s}")
    print(f"  {'-'*10} | {'-'*8} | {'-'*10} | {'-'*10}")

    first_working_delay = None
    for delay in TURNAROUND_DELAYS:
        ok, latency, val = test_isolated_single_servo(
            board, TEST_SERVO_ID, delay, RETRIES_PER_TEST
        )
        status = "✅ OK" if ok else "❌ FAIL"
        lat_str = f"{latency:.2f} ms" if latency is not None else "—"
        val_str = str(val) if val is not None else "—"
        print(f"  {delay*1000:>8.1f}ms | {status:>8s} | {lat_str:>10s} | {val_str:>10s}")
        if ok and first_working_delay is None:
            first_working_delay = delay

    print()
    if first_working_delay is not None:
        print(f"  ✅ RESULT: Readback works. Minimum working delay = {first_working_delay*1000:.1f} ms.")
        print(f"     → This is a CASE 2 (turnaround timing) failure in the RL loop.")
        print(f"     → Fix: Add a {first_working_delay*1000:.1f}ms sleep in pug_rl_node.py before bus_servo_get_position().")
    else:
        print("  ❌ RESULT: Readback failed at ALL delay levels.")
        print("     → NOT a simple timing issue. Investigate below.")

    print()
    time.sleep(0.5)

    # ── TEST B: Read All 12 Servos (50ms gap) ────────────────────────────────
    divider()
    print("[3/4] TEST B: Read all 12 servos with 50ms gap (generous, isolated)")
    divider()
    results = test_all_servos_single_shot(board, delay_s=0.050)
    n_ok = sum(1 for v in results.values() if v is not None)
    for sid in SERVO_IDS:
        val = results[sid]
        status = f"✅ {val:>5d} PWM" if val is not None else "❌ no reply"
        print(f"  Servo {sid:>2d}: {status}")
    print()
    print(f"  {n_ok}/12 servos responded.")
    if n_ok == 12:
        print("  ✅ Full readback possible. RL loop congestion is the problem (Case 3).")
    elif n_ok > 0:
        print("  ⚠ Partial readback. Check IDs of non-responding servos — may be power/wiring.")
    else:
        print("  ❌ Still zero responses. SDK turnaround or hardware issue. Check:")
        print("     1. Is board.enable_reception() properly toggling the direction pin?")
        print("     2. Is the UART RX line physically connected?")
        print("     3. Check the SDK source for bus_servo_get_position() return path.")

    print()
    time.sleep(0.5)

    # ── TEST C: Simulate RL Loop Congestion ─────────────────────────────────
    divider()
    print("[4/4] TEST C: Simulate RL loop (write all 12, then immediately read back)")
    print("      (Mimics pug_rl_node._step_hardware() behavior)")
    divider()

    # Build neutral command (PWM 500 for all)
    neutral_cmds = [[sid, 500] for sid in SERVO_IDS]

    # Write all 12 servos
    try:
        board.bus_servo_set_position(0.02, neutral_cmds)
        print("  Wrote neutral PWM 500 to all 12 servos.")
    except Exception as e:
        print(f"  ❌ Write failed: {e}")

    # Now try to read back immediately (0ms delay — worst case)
    print()
    print("  Reading back immediately (0ms delay):")
    results_0ms = test_all_servos_single_shot(board, delay_s=0.0)
    n_0ms = sum(1 for v in results_0ms.values() if v is not None)
    print(f"  {n_0ms}/12 responded at 0ms delay.")

    # Wait 20ms then retry
    time.sleep(0.020)
    print("  Reading back after 20ms delay:")
    results_20ms = test_all_servos_single_shot(board, delay_s=0.002)
    n_20ms = sum(1 for v in results_20ms.values() if v is not None)
    print(f"  {n_20ms}/12 responded at 20ms delay.")

    # Final summary
    print()
    divider("═")
    print("  SUMMARY")
    divider("═")
    if first_working_delay is None and n_ok == 0:
        print("  Failure Mode: UNKNOWN / HARDWARE")
        print("  Action: Inspect SDK source and physical UART RX wiring.")
    elif first_working_delay is not None:
        print(f"  Failure Mode: CASE 2 — Turnaround timing")
        print(f"  Action: Add {first_working_delay*1000:.1f}ms delay before read in pug_rl_node.py.")
    elif n_ok == 12 and n_20ms > 0:
        print("  Failure Mode: CASE 3 — Bus congestion with IMU thread")
        print("  Action: Serialise IMU reads and servo reads (use a shared bus lock).")
    print()


if __name__ == "__main__":
    main()
