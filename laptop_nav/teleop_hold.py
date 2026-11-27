#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
teleop_hold.py -- Hold-to-Move ("Deadman") Keyboard Teleop for ROSpug (ROS 2 Jazzy)
===================================================================================
Publishes /cmd_vel at 20 Hz (RELIABLE + VOLATILE QoS) ONLY while movement keys
are actively held down, followed by a brief 0.5 s zero-velocity stop burst on release
(or when Space/X/S is pressed). While idle, stays silent so autonomous navigation
nodes are never overridden.

Primary UI: compact Tkinter window using OS KeyPress/KeyRelease events with
45 ms X11 auto-repeat debouncing (zero stutter while holding, instant stop on lift).
Fallback UI (--terminal or headless): smart cbreak terminal listener with two-stage
deadman timeout (0.60 s initial repeat gap, 0.14 s steady hold timeout).
"""

from __future__ import annotations

import argparse
import os
import select
import signal
import sys
import threading
import time
from typing import Optional

try:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
    from geometry_msgs.msg import Twist
    HAS_ROS2 = True
except ImportError:
    rclpy = None
    Node = object
    HAS_ROS2 = False


def normalize_key(keysym: str) -> str:
    k = str(keysym).strip().lower()
    aliases = {
        "up": "w",
        "kp_up": "w",
        "down": "s",
        "kp_down": "s",
        "left": "q",
        "kp_left": "q",
        "right": "e",
        "kp_right": "e",
        " ": "space",
        "plus": "=",
        "equal": "=",
        "kp_add": "=",
        "minus": "-",
        "underscore": "-",
        "kp_subtract": "-",
        "escape": "esc",
    }
    return aliases.get(k, k)


class HoldKeyState:
    """Thread-safe deadman key-state tracker computing [vx, vy, wz] from held keys."""

    MOVE_KEYS = ("w", "s", "a", "d", "q", "e", "space", "x")

    def __init__(self, speed_vx: float = 0.16, speed_vy: float = 0.06, speed_wz: float = 0.30):
        self.speed_vx = max(0.08, min(0.26, float(speed_vx)))
        self.speed_vy = max(0.02, min(0.08, float(speed_vy)))
        self.speed_wz = max(0.10, min(0.45, float(speed_wz)))
        self.held: set[str] = set()
        self._stop_burst_ticks: int = 0
        self._lock = threading.Lock()

    def arm_stop_burst(self, ticks: int = 10) -> None:
        """Arm a short zero-velocity burst so releasing keys or hitting Stop brakes cleanly."""
        with self._lock:
            self._stop_burst_ticks = max(self._stop_burst_ticks, int(ticks))

    def press(self, raw_key: str) -> Optional[str]:
        k = normalize_key(raw_key)
        with self._lock:
            if k in ("=",):
                self.speed_vx = round(min(0.26, self.speed_vx + 0.02), 2)
                return f"speed_vx={self.speed_vx:.2f}"
            if k in ("-",):
                self.speed_vx = round(max(0.08, self.speed_vx - 0.02), 2)
                return f"speed_vx={self.speed_vx:.2f}"
            if k in ("space", "x", "s"):
                self.held.discard("w")
                self.held.discard("a")
                self.held.discard("d")
                self.held.discard("q")
                self.held.discard("e")
                self.held.add(k)
                self._stop_burst_ticks = max(self._stop_burst_ticks, 10)
                return "stop"
            if k in self.MOVE_KEYS:
                self.held.add(k)
                return k
        return None

    def release(self, raw_key: str) -> None:
        k = normalize_key(raw_key)
        with self._lock:
            self.held.discard(k)

    def clear(self) -> None:
        with self._lock:
            if self.held:
                self._stop_burst_ticks = max(self._stop_burst_ticks, 10)
            self.held.clear()

    def _compute_unlocked(self) -> tuple[float, float, float, list[str]]:
        held_sorted = sorted(self.held)
        if not self.held or "space" in self.held or "x" in self.held or "s" in self.held:
            return 0.0, 0.0, 0.0, held_sorted

        vx = self.speed_vx if "w" in self.held else 0.0
        vy = 0.0
        if "a" in self.held and "d" not in self.held:
            vy = self.speed_vy
        elif "d" in self.held and "a" not in self.held:
            vy = -self.speed_vy

        wz = 0.0
        if "q" in self.held and "e" not in self.held:
            wz = self.speed_wz
        elif "e" in self.held and "q" not in self.held:
            wz = -self.speed_wz

        return float(vx), float(vy), float(wz), held_sorted

    def compute_cmd(self) -> tuple[float, float, float, list[str]]:
        with self._lock:
            return self._compute_unlocked()

    def next_publish_cmd(self, stop_burst_ticks: int = 10) -> Optional[tuple[float, float, float]]:
        """Return velocity command while active or stopping, else None when idle."""
        with self._lock:
            if "space" in self.held or "x" in self.held or "s" in self.held:
                self._stop_burst_ticks = max(self._stop_burst_ticks, int(stop_burst_ticks))
                return 0.0, 0.0, 0.0
            vx, vy, wz, _ = self._compute_unlocked()
            if abs(vx) > 1e-4 or abs(vy) > 1e-4 or abs(wz) > 1e-4:
                self._stop_burst_ticks = max(self._stop_burst_ticks, int(stop_burst_ticks))
                return vx, vy, wz
            if self._stop_burst_ticks > 0:
                self._stop_burst_ticks -= 1
                return 0.0, 0.0, 0.0
            return None


if HAS_ROS2:

    class HoldTeleopNode(Node):
        def __init__(self, key_state: HoldKeyState, rate_hz: float = 20.0):
            super().__init__("rospug_hold_teleop")
            self.key_state = key_state
            self._stop_burst_ticks = max(5, int(round(0.5 * max(rate_hz, 5.0))))
            qos = QoSProfile(
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.VOLATILE,
                history=HistoryPolicy.KEEP_LAST,
                depth=10,
            )
            self.pub = self.create_publisher(Twist, "/cmd_vel", qos)
            self.timer = self.create_timer(1.0 / max(rate_hz, 5.0), self._tick)
            self._pub_check_timer = self.create_timer(1.0, self._check_other_publishers)

        def _check_other_publishers(self):
            self._pub_check_timer.cancel()
            if self.count_publishers("/cmd_vel") > 1:
                self.get_logger().info(
                    "Another /cmd_vel publisher is active (e.g., autonomous navigation); "
                    "teleop stays silent while idle and only overrides while keys are held."
                )

        def _tick(self):
            cmd = self.key_state.next_publish_cmd(stop_burst_ticks=self._stop_burst_ticks)
            if cmd is None:
                return
            vx, vy, wz = cmd
            msg = Twist()
            msg.linear.x = vx
            msg.linear.y = vy
            msg.angular.z = wz
            self.pub.publish(msg)

        def publish_zero_burst(self):
            msg = Twist()
            for _ in range(5):
                try:
                    self.pub.publish(msg)
                except Exception:
                    break
                time.sleep(0.01)


def _run_tk_ui(key_state: HoldKeyState, node: "HoldTeleopNode", stop_event: threading.Event) -> None:
    import tkinter as tk

    root = tk.Tk()
    root.title("ROSpug Hold-to-Move Teleop (Deadman)")
    root.geometry("460x285")
    root.configure(bg="#181b20")
    root.resizable(False, False)

    pending_releases: dict[str, str] = {}

    status_var = tk.StringVar(value="STOPPED [0.00, 0.00, 0.00]")
    keys_var = tk.StringVar(value="Held keys: none")
    speed_var = tk.StringVar(value=f"Walk speed: {key_state.speed_vx:.2f} m/s  (+ / - to adjust)")

    status_lbl = tk.Label(
        root,
        textvariable=status_var,
        font=("Monospace", 13, "bold"),
        bg="#7f1d1d",
        fg="#ffffff",
        pady=10,
    )
    status_lbl.pack(fill="x", padx=12, pady=(12, 8))

    tk.Label(root, textvariable=keys_var, font=("Monospace", 10), bg="#181b20", fg="#e5e7eb").pack()
    tk.Label(root, textvariable=speed_var, font=("Monospace", 10), bg="#181b20", fg="#93c5fd").pack(pady=(2, 8))

    legend = (
        "HOLD KEY TO MOVE — RELEASE TO STOP IMMEDIATELY\n\n"
        "  [W / Up]   Forward      [Q / Left]  Turn Left\n"
        "  [A]        Crab Left    [E / Right] Turn Right\n"
        "  [D]        Crab Right   [SPACE/S]   Instant Stop\n"
        "  [+ / -]    Speed +/-    [ESC]       Quit Safely\n\n"
        "Tip: Click this window to drive; clicking away stops robot."
    )
    tk.Label(
        root,
        text=legend,
        justify="left",
        font=("Monospace", 9),
        bg="#23272e",
        fg="#d1d5db",
        padx=12,
        pady=10,
    ).pack(fill="both", expand=True, padx=12, pady=(0, 12))

    def _on_key_press(event):
        k = normalize_key(event.keysym)
        if k == "esc":
            _on_close()
            return
        after_id = pending_releases.pop(k, None)
        if after_id is not None:
            root.after_cancel(after_id)
        key_state.press(event.keysym)

    def _finalize_release(k: str):
        pending_releases.pop(k, None)
        key_state.release(k)

    def _on_key_release(event):
        k = normalize_key(event.keysym)
        prev = pending_releases.pop(k, None)
        if prev is not None:
            root.after_cancel(prev)
        # 45 ms debounce absorbs X11 auto-repeat KeyRelease+KeyPress pairs without stutter,
        # while stopping the robot ~45 ms after releasing the key.
        pending_releases[k] = root.after(45, lambda key=k: _finalize_release(key))

    def _on_focus_out(_event):
        for aid in list(pending_releases.values()):
            try:
                root.after_cancel(aid)
            except Exception:
                pass
        pending_releases.clear()
        key_state.clear()

    def _refresh_ui():
        if stop_event.is_set():
            root.destroy()
            return
        vx, vy, wz, held = key_state.compute_cmd()
        moving = (abs(vx) > 1e-4) or (abs(vy) > 1e-4) or (abs(wz) > 1e-4)
        status_var.set(f"{'MOVING ' if moving else 'STOPPED'} [{vx:+.2f}, {vy:+.2f}, {wz:+.2f}]")
        status_lbl.configure(bg="#14532d" if moving else "#7f1d1d")
        keys_var.set(f"Held keys: {', '.join(held) if held else 'none'}")
        speed_var.set(f"Walk speed: {key_state.speed_vx:.2f} m/s  (+ / - to adjust)")
        root.after(50, _refresh_ui)

    def _on_close():
        key_state.clear()
        node.publish_zero_burst()
        stop_event.set()
        root.destroy()

    root.bind("<KeyPress>", _on_key_press)
    root.bind("<KeyRelease>", _on_key_release)
    root.bind("<FocusOut>", _on_focus_out)
    root.protocol("WM_DELETE_WINDOW", _on_close)
    root.after(50, _refresh_ui)
    root.focus_force()
    root.mainloop()


def _run_terminal_ui(key_state: HoldKeyState, stop_event: threading.Event) -> None:
    import termios
    import tty

    if not sys.stdin.isatty():
        raise RuntimeError("stdin is not a TTY; run inside an interactive terminal or with DISPLAY set.")

    print("\n" + "=" * 72)
    print("  ROSpug HOLD-TO-MOVE TERMINAL TELEOP (release key -> auto-stop)")
    print("=" * 72)
    print("  Hold [W] Forward  [A/D] Crab L/R  [Q/E] Turn L/R  [SPACE] Stop")
    print("  [+/-] Speed (+/- 0.02 m/s)   [Ctrl+C / ESC] Quit")
    print("=" * 72)

    old_settings = termios.tcgetattr(sys.stdin)
    active_key: Optional[str] = None
    last_rx = 0.0
    repeat_seen = False

    try:
        tty.setcbreak(sys.stdin.fileno())
        while not stop_event.is_set():
            rlist, _, _ = select.select([sys.stdin], [], [], 0.04)
            now = time.monotonic()
            if rlist:
                ch = sys.stdin.read(1)
                if not ch:
                    break
                # Consume ANSI arrow escape sequences
                if ch == "\x1b":
                    if select.select([sys.stdin], [], [], 0.01)[0]:
                        seq2 = sys.stdin.read(2)
                        arrow_map = {"[A": "w", "[B": "s", "[C": "e", "[D": "q"}
                        k = arrow_map.get(seq2, "")
                    else:
                        break
                elif ch == " ":
                    k = "space"
                else:
                    k = normalize_key(ch)

                if k in ("=", "-"):
                    key_state.press(k)
                elif k in ("space", "x", "s"):
                    key_state.clear()
                    key_state.arm_stop_burst(10)
                    active_key = None
                    repeat_seen = False
                elif k in ("w", "a", "d", "q", "e"):
                    if active_key != k:
                        key_state.clear()
                        key_state.press(k)
                        active_key = k
                        repeat_seen = False
                    else:
                        repeat_seen = True
                    last_rx = now

            if active_key is not None:
                # X11/Ubuntu initial key-repeat delay is 500 ms, then ~30 ms repeat rate.
                timeout_s = 0.14 if repeat_seen else 0.60
                if (now - last_rx) > timeout_s:
                    key_state.clear()
                    active_key = None
                    repeat_seen = False

            vx, vy, wz, held = key_state.compute_cmd()
            sys.stdout.write(
                f"\r  cmd=[{vx:+.2f}, {vy:+.2f}, {wz:+.2f}]  speed={key_state.speed_vx:.2f}  held={held or ['STOP']}   "
            )
            sys.stdout.flush()
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old_settings)
        key_state.clear()
        print("\n[teleop_hold] Stopped cleanly.")


def main(argv=None):
    parser = argparse.ArgumentParser(description="Hold-to-move keyboard teleop for ROSpug")
    parser.add_argument("--vx", type=float, default=0.16, help="Forward speed (m/s, default 0.16)")
    parser.add_argument("--vy", type=float, default=0.06, help="Lateral speed (m/s, default 0.06)")
    parser.add_argument("--wz", type=float, default=0.30, help="Yaw rate (rad/s, default 0.30)")
    parser.add_argument("--rate-hz", type=float, default=20.0, help="Publish rate Hz (default 20)")
    parser.add_argument("--terminal", action="store_true", help="Force terminal mode instead of Tk window")
    args, ros_args = parser.parse_known_args(argv)

    if not HAS_ROS2:
        raise RuntimeError("rclpy is not available; source ROS 2 Jazzy setup.bash first.")

    rclpy.init(args=ros_args)
    key_state = HoldKeyState(speed_vx=args.vx, speed_vy=args.vy, speed_wz=args.wz)
    node = HoldTeleopNode(key_state, rate_hz=args.rate_hz)
    stop_event = threading.Event()

    def _sig_handler(_signum, _frame):
        key_state.clear()
        stop_event.set()

    signal.signal(signal.SIGINT, _sig_handler)
    signal.signal(signal.SIGTERM, _sig_handler)

    spin_thread = threading.Thread(target=lambda: _spin_loop(node, stop_event), daemon=True)
    spin_thread.start()

    use_tk = (not args.terminal) and bool(os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY"))
    try:
        if use_tk:
            try:
                _run_tk_ui(key_state, node, stop_event)
            except Exception as exc:
                print(f"[teleop_hold] Tk window unavailable ({exc}); falling back to terminal mode.")
                _run_terminal_ui(key_state, stop_event)
        else:
            _run_terminal_ui(key_state, stop_event)
    except KeyboardInterrupt:
        pass
    finally:
        stop_event.set()
        key_state.clear()
        node.publish_zero_burst()
        spin_thread.join(timeout=1.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def _spin_loop(node: "HoldTeleopNode", stop_event: threading.Event) -> None:
    while rclpy.ok() and not stop_event.is_set():
        rclpy.spin_once(node, timeout_sec=0.05)


if __name__ == "__main__":
    main(sys.argv[1:])

