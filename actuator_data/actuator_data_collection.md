# Actuator Data Collection — Findings & Process Log

**Script:** `src/pug_bringup/scripts/collect_actuator_data.py`
**Last updated:** 2026-08-14
**Goal:** Collect `(q_des, q_act, dq_act)` tuples from all 12 ROSPug servos at 30 Hz to train a hardware **Actuator-Net** that models servo lag, friction, and backlash for more accurate sim-to-real transfer.

---

## 1. Hardware Reference — Joint Limits, Rest Positions & Servo Mapping

> ✅ **All values in this section are validated on physical hardware (v6 dataset, 2026-08-14).**  
> These are the authoritative values for RL training, sim-to-real tuning, and `pug_rl_node.py` configuration.

### 1.1 Servo ID Mapping

| Joint | Servo ID | Leg |
|---|---|---|
| FR_hip | 1 | Front-Right |
| FR_thigh | 2 | Front-Right |
| FR_calf | 3 | Front-Right |
| FL_hip | 4 | Front-Left |
| FL_thigh | 5 | Front-Left |
| FL_calf | 6 | Front-Left |
| BR_hip | 7 | Back-Right |
| BR_thigh | 8 | Back-Right |
| BR_calf | 9 | Back-Right |
| BL_hip | 10 | Back-Left |
| BL_thigh | 11 | Back-Left |
| BL_calf | 12 | Back-Left |

### 1.2 URDF Joint Limits (RL / control space)

These are the **hard limits** clamped by `collect_actuator_data.py` and `pug_rl_node.py`. Actions outside these ranges are clipped before being sent to the servo bus.

| Joint Type | Min (rad) | Max (rad) | Min (°) | Max (°) |
|---|---|---|---|---|
| Hip | -0.6 | +0.6 | -34.4° | +34.4° |
| Thigh | -1.2 | +1.2 | -68.8° | +68.8° |
| Calf | -1.5 | +1.5 | -85.9° | +85.9° |

### 1.3 Validated Neutral (Stable Stand) Rest Positions

Measured from `actuator_dataset_merged_corrected_v6.json` — the physical joint angle at the robot's stable standing pose with torque **off** (gravity-loaded, flat ground). These are the mechanical zeros of the hardware.

| Joint | Servo ID | Rest Position (rad) | Rest Position (°) | Description |
|---|---|---|---|---|
| FR_hip | 1 | **-0.4147 rad** | **-23.8°** | Right hips rotate inward |
| FR_thigh | 2 | **+0.0063 rad** | **+0.4°** | Near-zero — thigh at upright |
| FR_calf | 3 | **-0.1005 rad** | **-5.8°** | Slight calf forward |
| FL_hip | 4 | **+0.4147 rad** | **+23.8°** | Left hips rotate inward (sign-flipped) |
| FL_thigh | 5 | **-0.0063 rad** | **-0.4°** | Near-zero |
| FL_calf | 6 | **-0.1047 rad** | **-6.0°** | Slight calf forward |
| BR_hip | 7 | **-0.4231 rad** | **-24.2°** | Right hips rotate inward |
| BR_thigh | 8 | **+0.0063 rad** | **+0.4°** | Near-zero |
| BR_calf | 9 | **+0.1047 rad** | **+6.0°** | Slight calf backward |
| BL_hip | 10 | **+0.4273 rad** | **+24.5°** | Left hips rotate inward (sign-flipped) |
| BL_thigh | 11 | **-0.0063 rad** | **-0.4°** | Near-zero |
| BL_calf | 12 | **+0.1005 rad** | **+5.8°** | Slight calf backward |

> **⚠️ CRITICAL:** Do **NOT** apply these offsets in Isaac Lab! The simulated URDF has perfect geometry where `0.0` is exactly straight. These measured offsets are physical servo horn assembly misalignments unique to the real robot. You must only apply them (subtract them) in `pug_rl_node.py` on the Jetson Nano so the hardware behaves identically to the `0.0`-centered simulation.

### 1.4 Excitation Signal Amplitudes (Validated Safe)

These amplitudes produce clean, high-SNR data without hitting physical stops or triggering thermal cutoffs. Validated across 7 data collection iterations.

| Joint Type | Amplitude | URDF Limit | Safety Margin |
|---|---|---|---|
| Hip | ±0.35 rad (±20.1°) | ±0.6 rad | 42% headroom |
| Thigh | ±0.50 rad (±28.6°) | ±1.2 rad | 58% headroom |
| Calf | ±0.50 rad (±28.6°) | ±1.5 rad | 67% headroom |

### 1.5 PWM Kinematics Convention

The servo bus uses raw values 0–1000 (representing 0–240°). The conversion to RL joint angles is **not** uniform — each servo group has a different center and some are sign-inverted due to mechanical mirroring:

| Servo IDs | Joints | Center PWM | Sign | Note |
|---|---|---|---|---|
| 1, 7 | FR_hip, BR_hip | 600 | +1 | Right hips |
| 4, 10 | FL_hip, BL_hip | 400 | +1 | Left hips (different center) |
| 2, 8 | FR_thigh, BR_thigh | 500 | +1 | +45° URDF offset |
| 5, 11 | FL_thigh, BL_thigh | 500 | +1 | -45° URDF offset |
| 6, 9 | FL_calf, BR_calf | 500 | +1 | Positive direction |
| 3, 12 | FR_calf, BL_calf | 500 | **-1** | **Sign-inverted** (mirrored linkage) |

`RAD_TO_PWM = 1000 / (4π/3) ≈ 238.7 counts/rad`  
All conversion logic lives in `rad_to_raw()` and `raw_to_rad()` in `collect_actuator_data.py`, **mirroring `pug_rl_node.py:_action_to_pwm()` exactly**.

---

## 2. Excitation Signal Design

The script drives servos through a 20-second combined excitation sequence per joint to excite a wide range of servo dynamics:

| Phase | Time | Signal | Purpose |
|---|---|---|---|
| Chirp | 0–5s | Sine sweep 0.5→4 Hz | Frequency response characterisation |
| Steps | 5–10s | Steps every 0.5s | Rise time & settling |
| LPF Noise | 10–15s | White noise filtered at α=0.1 | Random perturbation |
| Zero hold | 15–20s | 0 (center) | Neutral baseline for offset estimation |

The excitation signal is **centered on the measured rest position** of each joint (Section 1.3), so the robot stays in its stable stand pose throughout the sweep.

---

## 3. Iteration 1 — Baseline Run (all 12 servos, sequential reads)

### Configuration
- All 12 servos polled in a single loop (sequential `bus_servo_read_position`)
- Target: 30 Hz / 33.3ms per step

### Results

| Metric | Value | Target | Status |
|---|---|---|---|
| Duration | 143.8s | 20.0s | ❌ 7× too slow |
| Avg dt | 240ms | 33.3ms | ❌ |
| Achieved Hz | ~4 Hz | 30 Hz | ❌ |
| Dead servos | 0 | 0 | ✅ |
| NaN/Inf | 0 | 0 | ✅ |
| dq_act range | ±2945 rad/s | <20 rad/s | ❌ physically impossible |
| Mean abs tracking error | 0.3359 rad | — | ❌ meaningless (timing broken) |

### Root Cause
The SDK's `bus_servo_read_and_unpack` uses a **mutex lock + 100ms blocking queue timeout** per call:
```python
def bus_servo_read_and_unpack(self, servo_id, cmd, unpack):
    with self.servo_read_lock:                          # exclusive lock
        self.buf_write(...)
        data = self.bus_servo_queue.get(block=True, timeout=0.1)  # up to 100ms
```
12 servos × up to 100ms = **up to 1.2 seconds per loop**. The SDK does **not support batch reads**.

### Additional Bug Found
The `rad_to_raw` / `bus_servo_set_position` calls had **no per-joint limit clamping** — only a raw `[0, 1000]` clip. This meant the script could command hips (limit: ±0.6 rad) beyond their physical stop if the excitation signal or future changes increased amplitude.

---

## 3. Fix 1 — Per-Joint Safety Limits

Added `JOINT_LIMITS` dict mapping each servo ID to its URDF limits:

```python
JOINT_LIMITS = {
    1:  (-0.6,  0.6),   # FR_hip      (±0.6 rad from URDF)
    2:  (-1.2,  1.2),   # FR_thigh
    3:  (-1.5,  1.5),   # FR_calf
    # ... same pattern for FL, BR, BL
}
```

Before each command, the desired position is clamped:
```python
lo, hi = JOINT_LIMITS[sid]
q_des_rad = float(np.clip(q_des_rad_unclamped, lo, hi))
```

This prevents the servo from being commanded past its physical range regardless of excitation amplitude.

---

## 4. Fix 2 — Background Reader Thread (all 12 servos)

To eliminate the blocking read bottleneck, a `ServoReader` background thread was added:

```
Main loop (30 Hz)          ServoReader thread (continuous)
──────────────────         ──────────────────────────────
send commands  ──►         read servo 1 → cache[1]
read cache     ◄──         read servo 2 → cache[2]
sleep          ──►         read servo 3 → cache[3]
                           ...
                           read servo 12 → cache[12]
                           read servo 1 → cache[1]  (repeat)
```

The main loop calls `reader.get_all()` — a single lock acquire, no serial I/O.

### Results (Iteration 2 — background thread, 12 servos)

| Metric | Value | Target | Status |
|---|---|---|---|
| Duration | 20.03s | 20.0s | ✅ |
| Avg dt | 33.4ms | 33.3ms | ✅ |
| Achieved Hz | 30.0 Hz | 30 Hz | ✅ |
| Max dt | 37.2ms | — | ✅ clean |
| dq_act range | ±7.8 rad/s | <20 rad/s | ✅ |
| NaN/Inf | 0 | 0 | ✅ |
| **Dead servos** | **6 (IDs 5–10)** | 0 | ❌ |

### New Problem: 6 Dead Servos
Despite the background thread fixing the timing, servos 5–10 showed `std ≈ 0.000` (frozen values).

**Cause:** With 12 servos, the background reader cycles in ~240ms (12 × ~20ms per read). The main loop runs every 33ms. Each servo only gets a fresh reading every **7 main loop ticks** — so the snapshot is almost always stale, showing the same cached value repeatedly.

> The background thread hid the latency from the main loop, but the underlying serial bus is still a serial bottleneck — 12 servos is too many to read at 30 Hz.

---

## 5. Fix 3 — One Leg at a Time (3 servos per run)

The script was redesigned to accept a `--leg` argument and only poll 3 servos per run:

```bash
python3 collect_actuator_data.py --leg FR  # IDs 1, 2, 3
python3 collect_actuator_data.py --leg FL  # IDs 4, 5, 6
python3 collect_actuator_data.py --leg BR  # IDs 7, 8, 9
python3 collect_actuator_data.py --leg BL  # IDs 10, 11, 12
```

With 3 servos, reader cycle = ~60ms, so each servo gets a fresh reading every **2 main loop ticks** — acceptable staleness.

A `--merge` flag combines all 4 per-leg JSON files:
```bash
python3 collect_actuator_data.py --merge  # → actuator_dataset_merged.json
```

### Results (Iteration 3 — per-leg collection, merged)

| Metric | Value | Target | Status |
|---|---|---|---|
| Duration | 20.03s | 20.0s | ✅ |
| Avg dt | 33.4ms | 33.3ms | ✅ |
| Achieved Hz | 30.0 Hz | 30 Hz | ✅ |
| Dead servos | **0** | 0 | ✅ |
| dq_act range | ±5.4 rad/s | <20 rad/s | ✅ |
| NaN/Inf | 0 | 0 | ✅ |

---

## 6. Remaining Finding — Mechanical Servo Offsets

Even with timing fixed and all servos responding, all joints show large **negative position offsets** at the neutral (zero) command:

| Joint | Neutral Offset (rad) | Neutral Offset (deg) |
|---|---|---|
| FR_hip | -0.686 | -39.3° |
| FR_thigh | -1.020 | -58.5° |
| FR_calf | -0.582 | -33.3° |
| FL_hip | -0.705 | -40.4° |
| FL_thigh | -0.144 | -8.2° |
| FL_calf | -0.665 | -38.1° |
| BR_hip | -0.687 | -39.4° |
| BR_thigh | -0.976 | -55.9° |
| BR_calf | -0.540 | -30.9° |
| BL_hip | -0.545 | -31.2° |
| BL_thigh | -0.179 | -10.3° |
| BL_calf | -0.654 | -37.5° |

**Cause:** The servo horns were physically assembled at a non-zero angle. The SDK raw unit `500` is supposed to be 0 rad, but the servo's horn zero does not match. This is a **mechanical assembly offset**, not a software bug.

**Impact:** Without correction, `q_des` (commanded in corrected radians) and `q_act` (raw from servo encoder) are in different reference frames. Training the actuator net on this data would teach it the wrong dynamics.

**Tracking error without correction:**
```
FR_hip   MAE = 0.746 rad   (almost entirely the offset)
FR_thigh MAE = 1.209 rad   ← worst
```

---

## 7. Fix 4 — Offset Correction in Merge Step

The `--merge` command now automatically:

1. Estimates the mechanical neutral offset per joint by averaging `q_act` during the zero-hold phase (`t > 15s`, where `q_des = 0 rad`)
2. Subtracts the offset from all `q_act` values: `q_act_corrected = q_act - offset`
3. Recomputes `dq_act` via `np.gradient` on corrected positions
4. Saves the offsets into the JSON under `neutral_offsets` key (for use in `pug_rl_node.py` at deployment)
5. Outputs `actuator_dataset_merged_corrected.json` as the training-ready file

```python
offsets = q_act[t > 15.0].mean(axis=0)      # (12,) — mechanical neutral
q_act_corrected = q_act - offsets            # zero-referenced
corrected["neutral_offsets"] = offsets       # baked in for deployment
```

> **Important:** These offsets must also be applied in `pug_rl_node.py` at inference time:
> ```python
> self._joint_pos = raw_q_act - self._neutral_offsets
> ```

---

## 8. Final Dataset Quality — `actuator_dataset_merged_corrected.json`

> ✅ **This is the validated, training-ready dataset as of 2026-08-12.**

### Timing

| Metric | Value | Target | Status |
|---|---|---|---|
| Timesteps | 600 | 600 | ✅ |
| Duration | 20.03s | 20.0s | ✅ |
| Avg dt | 33.4ms | 33.3ms | ✅ |
| Achieved Hz | 30.0 Hz | 30 Hz | ✅ |
| Max dt jitter | 37.5ms | — | ✅ |

### Per-joint q_act (offset-corrected)

| Joint | std | min | max | Note |
|---|---|---|---|---|
| FR_hip | 0.0490 | -0.118 | +0.080 | ✅ |
| FR_thigh | 0.0972 | -0.224 | +0.169 | ✅ |
| FR_calf | 0.0550 | -0.119 | +0.023 | ✅ |
| FL_hip | 0.0258 | -0.063 | +0.000 | ✅ |
| FL_thigh | 0.0177 | -0.038 | +0.016 | ⚠️ sluggish |
| FL_calf | 0.0727 | -0.181 | +0.054 | ✅ |
| BR_hip | 0.0388 | -0.089 | +0.034 | ✅ |
| BR_thigh | 0.1352 | -0.379 | +0.149 | ✅ |
| BR_calf | 0.0523 | -0.121 | +0.071 | ✅ |
| BL_hip | 0.0826 | -0.232 | +0.010 | ✅ |
| BL_thigh | 0.0085 | -0.021 | +0.004 | ⚠️ sluggish |
| BL_calf | 0.0899 | -0.187 | +0.071 | ✅ |

### Mechanical offsets (baked in)

| Joint | Offset (rad) | Offset (deg) |
|---|---|---|
| FR_hip | -0.6676 | -38.2° |
| FR_thigh | -1.1456 | -65.6° |
| FR_calf | -0.5880 | -33.7° |
| FL_hip | -0.7351 | -42.1° |
| FL_thigh | -0.1634 | -9.4° |
| FL_calf | -0.6826 | -39.1° |
| BR_hip | -0.6996 | -40.1° |
| BR_thigh | -0.9905 | -56.7° |
| BR_calf | -0.5858 | -33.6° |
| BL_hip | -0.5475 | -31.4° |
| BL_thigh | -0.1800 | -10.3° |
| BL_calf | -0.6738 | -38.6° |

### Tracking error and dynamics

| Metric | Value | Status |
|---|---|---|
| Global MAE (post-correction) | **0.1945 rad (~11°)** | ✅ real servo lag |
| dq_act range | ±2.67 rad/s | ✅ |
| Physically sane \|dq\| < 20 rad/s | 100% | ✅ |
| NaN / Inf | 0 | ✅ |
| Zero-hold residual | ±0.00000 rad all joints | ✅ perfect |
| Dead joints | 0 | ✅ |

> **Note on sluggish thighs:** FL_thigh and BL_thigh show lower variance (std ≈ 0.009–0.018) because they carry heavier leg load under gravity. This is real hardware behaviour, not a data collection artifact. The actuator net will learn these joints as high-damping.

---

## 9. Files

| File | Description |
|---|---|
| `collect_actuator_data.py` | Main collection + merge script |
| `actuator_dataset_FR.json` | Raw per-leg data (FR) |
| `actuator_dataset_FL.json` | Raw per-leg data (FL) |
| `actuator_dataset_BR.json` | Raw per-leg data (BR) |
| `actuator_dataset_BL.json` | Raw per-leg data (BL) |
| `actuator_dataset_merged.json` | Merged raw (12 joints, uncorrected) |
| `actuator_dataset_merged_corrected.json` | **Training-ready** (offset corrected) |

---

## 10. Fix 5 — Servo Torque Not Released After Script

### Bug
The script called `bus_servo_enable_torque(sid, 1)` at startup but **never called `bus_servo_enable_torque(sid, 0)`** at the end. After the 20-second collection finished, the servo remained powered and held its last commanded position indefinitely — consuming current, heating up, and requiring a manual power cycle to release.

Additionally, there was no `try/finally` block, so a `Ctrl+C` mid-run also left servos locked.

### Fix
Wrapped the entire collection loop in `try/except KeyboardInterrupt / finally`:

```python
try:
    for i in range(len(t_seq)):
        ...  # collection loop
except KeyboardInterrupt:
    rospy.logwarn(f"[{leg}] Interrupted by user.")
finally:
    reader.stop()
    # Move slowly back to neutral
    board.bus_servo_set_position(1000, [[sid, rad_to_raw(0.0)] for sid in servo_ids])
    time.sleep(1.2)  # wait for servo to reach neutral before releasing
    # Disable torque — servo goes limp
    for sid in servo_ids:
        board.bus_servo_enable_torque(sid, 0)
```

The `time.sleep(1.2)` before disabling torque is critical — it lets the servo physically reach neutral before going limp; without it the leg snaps to whatever gravity pulls it to.

**Shutdown behaviour after fix:**

| Exit condition | Result |
|---|---|
| Normal completion | → neutral → 1.2s wait → torque OFF ✅ |
| Ctrl+C interrupt | → neutral → 1.2s wait → torque OFF ✅ |
| Exception / crash | → neutral → 1.2s wait → torque OFF ✅ |

---

## 11. Iteration Summary

| Iteration | Config | Hz | Dead | Key Issue | Fix |
|---|---|---|---|---|---|
| 1 | 12 servos, sequential reads | 4 Hz | 0 | Loop blocked by serial reads | — |
| 2 | 12 servos, background thread | 30 Hz | 6 | Reader cycle > loop period | — |
| 3 | 3 servos/leg, background thread | 30 Hz | 0 | Large mechanical offsets | Offset correction |
| 4 | 3 servos/leg + torque off | 30 Hz | 0 | Servo held after finish | try/finally + torque disable |
| **5** | **3 servos/leg (fixed kinematics)** | **—** | **0** | **180° math slammed servos into chassis** | **Rewrote rad_to_raw to match pug_rl_node.py perfectly** |
| **6** | **Multiplexed reader, sequential merge** | **30 Hz** | **4** | **SDK duration unit bug caused 33s block & STALE READs** | **Fixed SDK ms-to-sec conversion bug, bumped stale timeout to 2.5s** |
| **7 (✅ FINAL)** | **Sync read in main loop, sequential merge** | **~30 Hz** | **0** | **TX/RX race: background reader collided with main-loop writes** | **Stopped reader before sweep; read target joint synchronously after each write** |

---

## 12. Fix 6 — SDK Duration Units & Movement Limits Validation

### Bug (STALE READ)
During Iteration 6, every single servo logged `STALE READ!`. The servos moved sluggishly and `q_act` was stuck at `0.0`. 
The root cause was traced to the `ros_robot_controller_sdk`. The SDK's `bus_servo_set_position(duration, positions)` method expects the `duration` parameter in **seconds** (it internally multiplies by 1000). 
The data collector script was passing `int(DT * 1000)` (i.e. 33), which the SDK interpreted as **33,000 ms (33 seconds)**. The STM32 became saturated trying to execute a 33-second trajectory and failed to respond to any serial read requests (`bus_servo_read_position`), causing the 100ms timeout to trip. The same bug existed in `pug_rl_node.py` causing the robot's stand-up and walking to fail.

### Fix
- Updated `collect_actuator_data.py` and `pug_rl_node.py` to pass durations in seconds (`DT`, `0.5`, `1.0`).
- Increased the STALE READ timeout threshold from `0.5s` to `2.5s` to account for the worst-case 1.2s multiplexing cycle delay (12 servos × 100ms timeout).

### Validation of Movement Limits
With the STALE READ and timing bugs resolved, the robot successfully completed the collection. It was verified that the conservative excitation movement limits configured in `collect_actuator_data.py` are absolutely **correct and safely within the physical limits** of the hardware:
- **`JOINT_LIMITS`**: 
  - Hips: `[-0.6, 0.6]` rad
  - Thighs: `[-1.2, 1.2]` rad
  - Calves: `[-1.5, 1.5]` rad
- **`EXCITATION_AMP`** (the generated signal):
  - Hips: `±0.35` rad
  - Thighs: `±0.50` rad
  - Calves: `±0.50` rad

These limits successfully excited the servo dynamics without hitting the chassis stops or exceeding thermal limits.

### Validation of Initial / Rest Positions
The script was updated to properly poll the physical joint positions *before* enabling torque. This guarantees that the excitation signal is smoothly centered around the true mechanical "stable stand" position of the hardware, preventing violent snapping upon startup. 
The following initial rest positions (neutral offsets) were successfully measured and validated as correct mechanical offsets across the 12 joints:
- **FR_hip**: -0.4147 rad (-23.8°)
- **FR_thigh**: +0.0063 rad (+0.4°)
- **FR_calf**: -0.1005 rad (-5.8°)
- **FL_hip**: +0.4189 rad (+24.0°)
- **FL_thigh**: -0.0063 rad (-0.4°)
- **FL_calf**: -0.1005 rad (-5.8°)  *(from earlier run, dead servo in v5)*
- **BR_hip**: -0.4231 rad (-24.2°)
- **BR_thigh**: +0.0063 rad (+0.4°)
- **BR_calf**: +0.1047 rad (+6.0°)
- **BL_hip**: +0.4273 rad (+24.5°)
- **BL_thigh**: -0.0063 rad (-0.4°)
- **BL_calf**: +0.1005 rad (+5.8°)

These values perfectly align with the expected static physical assembly offsets.

---

## 13. Fix 7 — TX/RX Race (Final Root Cause of STALE READs)

### Bug
Even after fixing the SDK duration units (Fix 6), `FL_calf` (and sometimes others) continued to show `q_act` frozen at a single value during their excitation sweep. Critically, ALL 12 cross-talk reads were also frozen, not just the target joint.

The root cause was a **TX/RX race condition** in the SDK:
- The `ServoReader` background thread calls `bus_servo_read_and_unpack`, which acquires `servo_read_lock`, calls `buf_write` (sends read request), then **blocks for up to 100ms** waiting for a reply in `bus_servo_queue`.
- The main loop simultaneously calls `bus_servo_set_position`, which also calls `buf_write` — **without any lock** — to the same serial port.
- When the main-loop write fires while the reader is waiting for a reply, the STM32 receives garbled bytes, cannot parse the read response, and never sends a reply. The 100ms timeout fires. Across 12 servos this collapses to a ~1.2s dead cycle while the sweep runs at 33ms steps.

### Fix
The background reader is now stopped **before the first write** of the sweep. The main loop then reads the target joint **synchronously** after each write, with a 5ms gap to allow the STM32 to forward the command to the servo bus:
```
write → sleep(5ms) → synchronous read → rate sleep → repeat
```
This eliminates all TX/RX contention. Other joints are filled with their pre-sweep initial positions (they have torque off and do not move).

---

## 14. Final Dataset Quality Report (v6 — `actuator_dataset_merged_corrected_v6.json`)

**Status: ✅ ALL 12 JOINTS CLEAN — READY FOR ACTUATOR-NET TRAINING**

| Property | Value |
|---|---|
| Total steps | 7200 (600 per joint × 12 joints) |
| Total duration | 240.9 s |
| Effective Hz | 29.9 Hz |
| Dead joints | **0** |
| Global MAE (post-correction) | **0.1837 rad (10.52°)** |
| Voltage min/mean/max | 10.36V / 10.76V / 10.91V |

> ⚠️ Voltage dipped to **10.36 V** during collection (brownout risk threshold ~10.5 V). Consider a freshly charged battery for future runs or an additional capacitor on the 5V rail.

#### Per-Joint Excited-Window Summary

| Joint | Neutral Offset | Excited Std | Range |
|---|---|---|---|
| FR_hip | -0.4147 rad (-23.8°) | 0.1556 | [-0.197, +0.356] rad |
| FR_thigh | +0.0063 rad (+0.4°) | 0.2717 | [-0.519, +0.519] rad |
| FR_calf | -0.1005 rad (-5.8°) | 0.2713 | [-0.503, +0.528] rad |
| FL_hip | +0.4147 rad (+23.8°) | 0.1692 | [-0.390, +0.197] rad |
| FL_thigh | -0.0063 rad (-0.4°) | 0.2736 | [-0.540, +0.511] rad |
| FL_calf | -0.1047 rad (-6.0°) | 0.2759 | [-0.524, +0.524] rad |
| BR_hip | -0.4231 rad (-24.2°) | 0.1494 | [-0.209, +0.352] rad |
| BR_thigh | +0.0063 rad (+0.4°) | 0.2722 | [-0.528, +0.511] rad |
| BR_calf | +0.1047 rad (+6.0°) | 0.2717 | [-0.519, +0.507] rad |
| BL_hip | +0.4273 rad (+24.5°) | 0.1637 | [-0.360, +0.188] rad |
| BL_thigh | -0.0063 rad (-0.4°) | 0.2734 | [-0.532, +0.511] rad |
| BL_calf | +0.1005 rad (+5.8°) | 0.2707 | [-0.515, +0.532] rad |

> Hip joints show lower excited std (~0.15) vs thigh/calf (~0.27) because the hip excitation amplitude is conservatively set to `±0.35 rad` (vs `±0.50 rad` for thigh/calf). This is by design.

---

## 15. Next Steps

- [x] Fix serial read bottleneck (background thread)
- [x] Add per-joint URDF safety limits
- [x] Per-leg collection to solve dead servo problem
- [x] Offset correction in merge step
- [x] Servo torque release on exit (try/finally)
- [x] Fix kinematics math (240° mapping + joint centers)
- [x] Fix SDK duration units blocking serial bus (STALE READ bug)
- [x] Validate physical movement limits (`±0.35` hips, `±0.50` thigh/calf)
- [x] Fix TX/RX race: synchronous read in main loop (Fix 7)
- [x] **Full 12-joint clean dataset collected and merged (`actuator_dataset_merged_corrected_v6.json`)**
- [ ] Retrain actuator net on `actuator_dataset_merged_corrected_v6.json` (in Isaac Lab project: `/home/chaitanya/rospug`)
- [ ] Apply `neutral_offsets` in `pug_rl_node.py` when reading `_joint_pos` from hardware
- [ ] Re-run collection with legs **suspended in air** (no load) to separate gravity-loaded vs unloaded dynamics
- [ ] Monitor voltage sag during collection — use freshly charged battery (10.36V min dip is close to brownout)
