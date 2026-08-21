# ROSpug Hardware Characterisation — RL Parameter Reference

> **Source:** `src/pug_bringup/scripts/hw_characterisation.json`  
> **Measured:** 2023-03-02 (~21:04–21:12 local, Jetson clock unset — actual date July 2026)  
> **Robot:** Hiwonder ROSpug quadruped — 12× HTS-30HS bus servos, 11.1V 3S LiPo  
> **Purpose:** Ground-truth hardware parameters for MuJoCo domain randomisation and RL policy training

---

## ⚠️ Critical Caveats Before Using Any Number Below

- **All actuator dynamics were measured UNLOADED (robot suspended in air).** Loaded response under gravity and ground-reaction torque will be slower. Do not treat these as final values — label as `provisional_unloaded` in your code until a loaded rerun is done.
- **Bode data is from a single leg.** All three joints were tested, but only one servo per joint type. Manufacturing spread across 12 units is not characterised yet.
- **Battery drained ~330 mV** across the run (11358 → 11038 mV). Tests near the end of Phase 1 (especially Bode-calf and Test 4) ran at lower voltage than the start. Reload a full battery for a clean rerun.

---

## Section 1 — Communications & Timing

> **Tests:** 8 (RTT), 1 (Write-Only), 2 (Batch), 11 (Encoder)

### Round-Trip Time — Test 8 (n=300 polls)

| Metric | Value |
|--------|-------|
| Mean RTT | **21.0 ms** |
| Std (jitter) | **6.7 ms** |
| Min | 11.5 ms |
| p5 (5th percentile) | **17.3 ms** |
| p95 (95th percentile) | **30.8 ms** |
| Max spike | **111.4 ms** |
| **Effective read rate** | **46.9 Hz** |

**Key fact:** The UART bus is half-duplex. Writing is cheap (see below), reading costs a full round-trip. The effective servo position observation rate is **~47 Hz**, not 100 Hz.

The p5–p95 range **(17.3–30.8 ms)** is your empirical `DR_LATENCY_RANGE`. The 111 ms max spike is a scheduling outlier — include it in your environment's max-latency buffer size but don't train against it as a typical value.

```python
# pug_env.py — replace current DR_LATENCY_RANGE
DR_LATENCY_RANGE     = (17, 31)   # ms, empirical p5–p95 from Test 8
EFFECTIVE_POLL_HZ    = 46.9       # Hz — real observation update rate
LATENCY_MAX_SPIKE_MS = 111.4      # ms — worst-case single measurement
```

> ✅ **Resolved (July 2026):** `DR_LATENCY_RANGE` corrected to `(17, 31)` ms matching Test 8 p5–p95. Stale `"5–25 ms"` comment removed.

---

### Write-Only Publish Rate — Test 1 (100 Hz, 60 s, n=6001)

| Metric | Value |
|--------|-------|
| Achieved Hz | **100.0 Hz** ✅ |
| Mean IPC latency | 0.317 ms |
| p99 latency | 0.790 ms |
| Max spike | 4.7 ms |

Publishing a single servo command at 100 Hz is clean. The Jetson publish overhead is negligible. Max 4.7 ms spike is Jetson OS scheduler jitter — not a hardware limit.

---

### 12-Servo Batch Publish — Test 2 (100 Hz, 60 s, n=6000)

| Metric | Value |
|--------|-------|
| Achieved Hz | **100.0 Hz** ✅ |
| Mean IPC latency | 0.911 ms |
| p99 latency | 1.844 ms |
| Max spike | 16.1 ms |

3× the single-servo cost, still within the 10 ms step budget at 100 Hz. The STM32 is not backlogging. The 16 ms max spike is occasional — negligible in training.

```python
# RL observation: can command at 100 Hz, but only READ at ~47 Hz
COMMAND_HZ           = 100    # Hz — achievable write rate
OBSERVATION_HZ       = 46.9  # Hz — achievable read rate (RTT limited)
```

---

### Encoder / Position Quantisation — Test 11

| Metric | Value |
|--------|-------|
| Position quantisation | **0.004189 rad** (= 1 servo unit = 0.240°) |
| Velocity noise at standstill | 0.0 rad/s (below 1 count) |
| Velocity quantisation during motion | **0.197 rad/s** (1 count / poll_dt at 46.9 Hz) |

The encoder never moved 1 count during the 2 s static window → standstill noise is below the quantisation floor. However, velocity is computed from finite differences of position, so during motion the minimum observable velocity noise is:

```
velocity_noise = 1 unit × RAD_PER_UNIT × poll_hz
               = 0.004189 × 46.9 = 0.197 rad/s
```

```python
# pug_env.py — observation noise for velocity
ENCODER_QUANT_RAD        = 0.004189   # rad per encoder count
VELOCITY_OBS_NOISE_RAD_S = 0.197      # rad/s — minimum observable during motion
```

---

## Section 2 — Actuator Dynamics: Step Response

> **Test 7** — Large step (400→600 units = 48°) on each joint, unloaded, suspended.  
> ⚠️ These are **slew-rate-limited** estimates, NOT small-signal bandwidth. See Section 3 for Bode.

### Step Response Summary (Unloaded, Large Signal)

| Joint | Servo | Rise Time | Overshoot | Settling (2%) | Slew-BW est. |
|-------|-------|-----------|-----------|---------------|-------------|
| **Hip** | 6 | **120.3 ms** | 1.0% | 237.3 ms | 2.9 Hz |
| **Thigh** | 5 | **78.4 ms** | 2.0% | 231.9 ms | 4.5 Hz |
| **Calf** | 4 | **100.7 ms** | 0.0% | 221.6 ms | 3.5 Hz |

**Inter-joint variation is significant:**
- Thigh is 35% faster than Hip on rise time (78 vs 120 ms). This is likely a combination of load profile and inertia, not servo unit variation — all use the same HTS-30HS model.
- Calf overshoot = 0% (no ringing at all). Hip and Thigh have mild ringing (1–2%).

**The slew-rate-est bandwidth (2.9–4.5 Hz) is NOT the servo's linear bandwidth.** See Bode results — the true -3 dB bandwidth is ~5.5 Hz on all joints. The step response was a large-signal test and hit the servo's velocity limit. To confirm: rerun Test 7 at 25, 50, 100, 200 unit step sizes — if rise time scales with step size, you're slew-limited.

```python
# pug_env.py — PROVISIONAL, UNLOADED ONLY
# Do NOT use as final values. Loaded response will be slower.
STEP_RISE_TIME_MS = {
    'hip':   120.3,   # ms, unloaded large-signal
    'thigh':  78.4,
    'calf':  100.7,
}
STEP_SETTLING_MS = {
    'hip':   237.3,   # ms — ~2.3 policy steps at 100Hz before joint reaches target
    'thigh': 231.9,
    'calf':  221.6,
}
```

---

## Section 3 — Actuator Dynamics: Frequency Response (Bode)

> **Test 6** — 10-cycle sine sweep per frequency, 0.25–10 Hz, amplitude = 0.2 rad, all joints unloaded.

### -3 dB Bandwidth Summary

| Joint | -3 dB Bandwidth |
|-------|----------------|
| Hip | **5.5 Hz** (interpolated between 5 Hz at -2.55 dB and 6 Hz at -4.42 dB) |
| Thigh | **5.5 Hz** (interpolated between 5 Hz at -2.43 dB and 6 Hz at -3.85 dB) |
| Calf | **5.5 Hz** (interpolated between 5 Hz at -2.99 dB and 6 Hz at -4.52 dB) |

All three joints share the same -3 dB bandwidth of **5.5 Hz**. This is consistent with the same servo model (HTS-30HS) across all positions. Manufacturing variation is not the dominant factor here.

### Detailed Bode Table (All Joints)

| Freq (Hz) | Hip gain (dB) | Hip phase (°) | Thigh gain (dB) | Thigh phase (°) | Calf gain (dB) | Calf phase (°) |
|-----------|-------------|--------------|----------------|----------------|---------------|---------------|
| 0.25 | +0.19 | -4.4° | +0.14 | -4.7° | +0.11 | -5.5° |
| 0.5 | +0.17 | -9.9° | +0.07 | -11.0° | +0.08 | -11.3° |
| 1.0 | +0.08 | -22.3° | +0.09 | -24.8° | +0.12 | -24.8° |
| 1.5 | +0.04 | -34.0° | +0.14 | -40.0° | +0.09 | -36.2° |
| 2.0 | -0.02 | -47.5° | +0.09 | -57.6° | +0.05 | -51.8° |
| 3.0 | -0.36 | -75.6° | -0.31 | -96.1° | -0.52 | -85.3° |
| 4.0 | -1.01 | -108.0° | -1.43 | -123.8° | -1.25 | -119.5° |
| 5.0 | -2.55 | -145.8° | -2.43 | -163.8° | -2.99 | -153.0° |
| **6.0** | **-4.42** | -185.8° | **-3.85** | -205.2° | **-4.52** | +172.8°† |
| 7.0 | -6.33 | -209.2° | -6.33 | +118.4°† | -6.50 | +136.1°† |
| 8.0 | -7.77 | -244.8° | -6.56 | +106.6°† | -8.06 | +95.0°† |
| 10.0 | -10.01 | +61.2°† | -11.38 | -291.6° | -8.56 | +25.2°† |

†Phase values showing positive or large-magnitude values at high frequency indicate phase wrapping (≥180° lag aliased by the estimator). The gain values are reliable; phase above 5 Hz should be used with caution.

**RL implications:**
- CPG gait sinusoids ≤ 1.5 Hz: tracking is essentially perfect (< 0.2 dB attenuation, < 40° phase lag)
- CPG at 2 Hz: up to 58° phase lag on thigh — each leg is physically ~⅙ cycle behind the intended command
- Commands faster than 3 Hz: significant attenuation begins; the servo cannot faithfully follow

```python
# pug_env.py — PROVISIONAL, UNLOADED ONLY
ACTUATOR_BANDWIDTH_3DB_HZ = 5.5     # Hz — consistent across all 3 joint types
CPG_MAX_TRACKABLE_HZ      = 1.5     # Hz — above this, phase lag >40° on at least one joint
ACTUATOR_PHASE_LAG_AT_2HZ = {
    'hip':   47.5,   # degrees
    'thigh': 57.6,
    'calf':  51.8,
}
```

---

## Section 4 — Backlash / Deadband

> **Test 9** — Approach target=500 from below (450→500) and from above (550→500), settle 1.5s, average 20 samples, compare.

### Backlash Results

| Joint | Servo | From Below | From Above | Backlash (units) | Backlash (rad) |
|-------|-------|------------|------------|-----------------|----------------|
| **Hip** | 6 | 500.05 | 500.00 | **0.05** | **0.00021 rad** |
| **Thigh** | 5 | 500.00 | 499.95 | **0.05** | **0.00021 rad** |
| **Calf** | 4 | 500.00 | 499.60 | **0.40** | **0.00168 rad** |
| Linkage (calf−thigh) | — | — | — | — | **0.00147 rad** |

**Hip and Thigh:** 0.05 units = below 1 encoder count (1 unit = 0.00419 rad). The true backlash is somewhere in [0, 0.00419] rad — this is below the measurement resolution. The gearboxes on hip and thigh are extremely tight.

**Calf (Internal Gearbox):** 0.40 units backlash — 8× larger than hip/thigh, but still sub-unit (< 0.00419 rad). This is a real measurement; the calf showed consistent directional asymmetry (from-above lands lower than from-below). This is likely slight play in the four-bar linkage transmission rather than the servo gearbox itself.

**Linkage Backlash (Measured via Test 13):** The manual Test 13 (four-bar wizard) measured physical hysteresis at the output link. 
- FL: 4.0° max
- FR: 3.0° max
- BL: 4.0° max
- BR: 5.0° max

This is significantly larger than the internal encoder backlash (0.4 units ~ 0.1°). The ~3-5° play is pure mechanical slop in the linkage joints. The mean curve should be used for kinematics, but the policy will have to learn to bridge this deadband during leg sweep reversals.

```python
# pug_env.py
JOINT_BACKLASH_RAD = {
    'hip':     0.00021,    # rad — likely zero, below encoder resolution
    'thigh':   0.00021,    # rad — likely zero, below encoder resolution
    'calf':    0.08726,    # rad — 5.0° max measured physical linkage play
}
```
---

## Section 5 — Sine Sweep Amplitude & Phase (Test 4)

> Servo 5 (thigh), 2 Hz sine, 0.2 rad amplitude, ~15 s, unloaded.

| Metric | Value |
|--------|-------|
| Amplitude preserved | **100.9%** (≈ 100%) |
| Phase shift at 2 Hz | **74 ms** |
| Battery mean/min during test | 11190 / 10979 mV |

Amplitude is fully preserved at 2 Hz on the thigh servo. The 74 ms phase shift is consistent with the Bode -57.6° measurement at 2 Hz (57.6°/360° × 500 ms = 80 ms — within measurement noise of 74 ms).

> **Battery alert:** Test 4 ran with the battery at ~11.2V (after ~50 min of testing). The min voltage dipped to **10979 mV (≈ 11.0V)** under the sine load. This is near the low-cell-voltage threshold for a 3S LiPo (3.67V/cell). Rerun Test 4 on a fresh battery to get an uncontaminated latency measurement.

---

## Section 6 — Command Preemption (Test 5)

| Metric | Value |
|--------|-------|
| Target commanded | 800 (full extension) |
| Preempt issued after | 50 ms |
| Max position reached | **511** |
| Result | ✅ **PASSED** |

The servo reversed at position 511 — only 11 units (2.6°) past neutral. The HTS-30HS firmware has no trajectory lock — new commands preempt immediately. This confirms that the RL policy's 100 Hz streaming delta-commands will be executed without queuing artifacts.

```python
# RL architecture note: no command buffer needed on the servo side.
# Send target at every policy step; the servo will always execute the latest.
COMMAND_PREEMPTION_WORKS = True
```

---

## Section 7 — Electrical Baseline (Test 12)

> ⚠️ This test ran with the battery already at 11.2V (depleted from prior tests).  
> Rerun on a full battery (≥12.4V) for a clean baseline.

| Metric | Value | Note |
|--------|-------|------|
| Idle battery at test start | 11166 mV | ~90% depleted vs full |
| Min under 12-servo hold (5s) | **10999 mV** | Sag of **167 mV** |
| Voltage sag | **167 mV** | ~1.5% of supply |

The 167 mV sag is much larger than the 49–54 mV seen in earlier runs. This is because the battery was already depleted — internal resistance increases as LiPo voltage drops, so sag is expected to be higher. This number should not be used as the baseline sag value.

```python
# PROVISIONAL — battery was depleted at time of measurement
# Rerun on fresh battery before committing
VOLTAGE_SAG_MV_UNLOADED_DEPLETED = 167   # mV at ~11.2V battery
# Expected on fresh battery: ~50-60 mV based on earlier run
```

---

## Section 8 — IMU Static Characterisation (Test 10)

> Collected on `/ros_robot_controller/imu_raw` | n=250 samples at standstill on flat surface.

### Gyroscope

| Axis | Bias (rad/s) | Bias (°/s) | Noise std (rad/s) | Noise (°/s) |
|------|-------------|-----------|------------------|------------|
| X | +0.01169 | **+0.67°/s** | 0.00229 | 0.13°/s |
| Y | -0.00525 | **-0.30°/s** | **0.01423** | **0.82°/s** |
| Z | -0.00133 | -0.08°/s | 0.00261 | 0.15°/s |

Y-axis gyro has 6× higher noise than X and Z. This is the roll axis during standing — the most critical axis for balance. Investigate whether this is mechanical vibration during collection or inherent to this IMU axis.

### Accelerometer

| Axis | Measured mean (m/s²) | Expected | Bias | Noise std |
|------|---------------------|---------|------|-----------|
| X (forward) | 0.046 | 0.0 | **+0.046 m/s²** | **0.238 m/s²** |
| Y (lateral) | 0.589 | 0.0 | **+0.589 m/s²** | 0.033 m/s² |
| Z (vertical) | 9.859 | 9.807 | +0.052 m/s² ≈ OK | 0.162 m/s² |

Z-axis correctly reads gravity (9.86 ≈ g). X-axis noise (0.238 m/s²) is the largest — this is the fore-aft (locomotion) direction and will dominate velocity estimation error during walking.

**Y-axis bias of 0.589 m/s²** is large and consistent across all three runs. This is either a calibration offset in the IMU firmware or a persistent board misalignment. Do not zero this out in software without understanding the source.

### Driver Covariance Mismatch

The ROS driver hardcodes `linear_acceleration_covariance = [0.0004, ...]`.  
Measured X-axis variance = 0.238² = **0.0566** — **141× larger** than the hardcoded value.  
Any downstream EKF/Kalman filter using these covariances is running with wrong noise assumptions.

```python
# pug_env.py — IMU noise model for DR and observation normalisation
IMU_GYRO_BIAS_RAD_S    = [0.01169, -0.00525, -0.00133]
IMU_GYRO_NOISE_STD     = [0.00229,  0.01423,  0.00261]
IMU_ACCEL_BIAS_MS2     = [0.046,    0.589,    0.052]
IMU_ACCEL_NOISE_STD    = [0.238,    0.033,    0.162]
# Note: Y accel bias of 0.589 m/s² is anomalously large — investigate before using
```

```

---

## Section 9 — Actuator Specifications vs. Simulation Limits

> **Servo Model:** Hiwonder HTS-30HS (11.1V/12V rated)

| Parameter | Datasheet Spec | SI Conversion | MuJoCo / Empirical Match |
|-----------|----------------|---------------|--------------------------|
| **Stall Torque** | 30 kg·cm (at 12V) | **2.94 Nm** | `actuatorfrcrange="-2.9 2.9"` in `pug_scene.xml` |
| **Speed (No-load)** | 0.10 sec / 60° | **10.47 rad/s** | Confirms slew-rate limits seen in Test 7 (~78ms rise times) |
| **Resolution** | 0°–240° / 1000 units | **0.004188 rad/unit** | Matches Test 11 quantisation exactly (0.004189 rad) |

### ⚠️ Torque Limit Warning for RL Training
While the manufacturer spec matches the MuJoCo `2.9 Nm` limit, **do not trust this value for dynamic locomotion**.
1. **Voltage Sag:** 2.94 Nm is measured at a perfect 12V. Under load, the battery sags to ~11.0V (Test 12), proportionally reducing maximum torque.
2. **Stall vs. Dynamic:** 2.9 Nm is the absolute limit where the motor stalls and overheats. The *continuous dynamic torque* available during a 2 Hz walking gait is significantly lower (typically 50-70% of stall).

**Recommendation:** Retain the `[-2.9, 2.9]` limits in simulation, but apply a strong **torque/energy penalty** in the RL reward function to prevent the policy from exploiting superhuman stall torques that the physical robot cannot sustain.

## Section 10 — Four-Bar Kinematic Map (Test 13)

> **Test 13** — Manual angular measurement (via clinometer) of all four calf output links across the full PWM range.

### Key Discovery: Inverted Servo Mounting

*(Note: The physical linking bar of the four-bar mechanism is **9 cm** long).*

The physical measurement revealed a major sim-to-real divergence: **the back-leg mounting inversion applies to the FR and BR servos**.

| Leg | PWM direction | Neutral @ PWM 500 | Angular range |
|---|---|---|---|
| **FL** | ↑ PWM → ↓ angle | **80.7°** (1.408 rad) | 114° → 39.5° |
| **FR** | ↑ PWM → ↑ angle | **80.7°** (1.408 rad) | 39° → 133° |
| **BL** | ↑ PWM → ↓ angle | **84.0°** (1.467 rad) | 122.5° → 48° |
| **BR** | ↑ PWM → ↑ angle | **83.2°** (1.453 rad) | 37.5° → 123° |

- **FL and BL** are "normal-mount": Their angle **decreases** as PWM increases.
- **FR and BR** are "inverted-mount": Their angle **increases** as PWM increases.

Previous logic incorrectly assumed only `front=True/False` mattered and applied a post-hoc mirror around neutral for back legs. The true hardware requires using the **measured piecewise ascending LUT directly for FR/BR**, and **reversing the LUT for FL/BL**.

### Hardware LUT (Non-Linearity)

The calf linkage strongly distorts the linear servo output. The `deg/PWM-unit` slope varies significantly:
- FL/BL max slope: ~0.35°/unit (highly responsive)
- FL/BL min slope: ~0.13°/unit (mechanically dampened near fold limits)
- FR/BR max slope: ~0.33°/unit
- FR/BR min slope: ~0.19°/unit

A linear coefficient (like the old `CALF_RAD_TO_PWM * 2.0`) physically cannot drive the calf to its limits because of this dampening. A piecewise-linear lookup table (`_CALF_LUT` in `pug_rl_node.py`) perfectly reconstructs the non-linear transfer function.

### Exact Characterisation Arrays (Test 13 Mean Curves)

**FL (Servo 6) - Descending**
- **PWM:** `[370, 420, 470, 520, 570, 620, 660]`
- **Angle (°):** `[114.0, 102.0, 88.5, 75.5, 61.5, 49.0, 39.5]`

**FR (Servo 3) - Ascending**
- **PWM:** `[340, 398, 456, 514, 572, 630, 688, 690]`
- **Angle (°):** `[39.0, 54.5, 67.0, 85.0, 101.0, 118.0, 133.0, 133.0]`

**BL (Servo 12) - Descending**
- **PWM:** `[355, 405, 455, 505, 555, 605, 620]`
- **Angle (°):** `[122.5, 105.0, 93.5, 83.0, 67.0, 50.0, 48.0]`

**BR (Servo 9) - Ascending**
- **PWM:** `[345, 395, 445, 495, 545, 595, 645, 650]`
- **Angle (°):** `[37.5, 52.5, 65.5, 82.0, 94.5, 104.0, 117.5, 123.0]`

---

## Summary — `pug_env.py` Constants (Provisional)

```python
# ══════════════════════════════════════════════════════════════════════
# ROSpug Hardware Ground Truth — PROVISIONAL, UNLOADED, SINGLE-LEG
# Source: hw_characterisation.json, measured July 2026
#
# DO NOT COMMIT AS PRODUCTION until:
#   1. Loaded rerun of Tests 6, 7 (robot standing, bearing weight)
#   2. Test 7 amplitude sweep (25/50/100/200 units) to confirm slew vs BW
#   3. Fresh-battery rerun of Tests 12 and 4
#   4. DR_LATENCY_RANGE code contradiction resolved (line 142 vs line 643)
# ══════════════════════════════════════════════════════════════════════

# --- Comms / Timing ---
DR_LATENCY_RANGE          = (17, 31)    # ms, RTT p5–p95 (Test 8) ✅ active in pug_env.py
EFFECTIVE_POLL_HZ         = 46.9        # Hz, true observation rate
COMMAND_HZ                = 100         # Hz, achievable write rate
LATENCY_MAX_SPIKE_MS      = 111.4       # ms, worst-case observed

# --- Encoder ---
ENCODER_QUANT_RAD         = 0.004189    # rad per count (1 unit)
VELOCITY_OBS_NOISE_RAD_S  = 0.197       # rad/s, min observable via finite diff

# --- Actuator Bandwidth (Bode, small-signal, unloaded) ---
ACTUATOR_BANDWIDTH_3DB_HZ = 5.5         # Hz, consistent across all joints
CPG_MAX_TRACKABLE_HZ      = 1.5         # Hz, above this lag >40° on thigh

# --- Actuator Step Response (large-signal, unloaded — likely slew-limited) ---
# STEP_RISE_TIME_MS = {'hip': 120.3, 'thigh': 78.4, 'calf': 100.7}  # provisional

# --- Backlash ---
JOINT_BACKLASH_RAD = {
    'hip':   0.00021,    # rad — at/below encoder resolution
    'thigh': 0.00021,    # rad — at/below encoder resolution
    'calf':  0.00168,    # rad — confirmed real (directional asymmetry)
}
LINKAGE_BACKLASH_RAD      = 0.00147     # rad — four-bar calf linkage play

# --- Electrical ---
# VOLTAGE_SAG_MV = 167  # depleted battery run — rerun for clean baseline

# --- IMU ---
IMU_GYRO_BIAS_RAD_S   = [0.01169, -0.00525, -0.00133]  # ✅ active in _apply_domain_rand
IMU_GYRO_NOISE_STD    = [0.00229,  0.01423,  0.00261]  # ✅ active in _apply_domain_rand
IMU_ACCEL_BIAS_MS2    = [0.046,    0.589,    0.052]     # ✅ X/Y axes active (Z=gravity, skipped)
IMU_ACCEL_NOISE_STD   = [0.238,    0.033,    0.162]     # ✅ X/Y axes active (clipped ±1.5 m/s²)
```

---

## Remaining Work

| Priority | Item | Action |
|---------|------|--------|
| ✅ Done | DR_LATENCY_RANGE code fix | Corrected to (17, 31) ms — Test 8 p5–p95 |
| ✅ Done | IMU noise DR | Wired into `_apply_domain_rand` (gyro bias + accel bias, X/Y) |
| ✅ Done | Calf backlash in MuJoCo | `backlash="0.08726"` (5°) derived from physical Test 13 |
| 🔴 High | Loaded actuator dynamics | Rerun Tests 6, 7 with robot on ground |
| 🔴 High | Fresh-battery electrical | Rerun Test 12 on full charge |
| 🟡 Medium | Step amplitude sweep | Rerun Test 7 at 25/50/100/200 units to confirm BW vs slew-rate |
| 🟡 Medium | Y-axis accel bias investigation | Determine if 0.589 m/s² is hardware or firmware |
| 🟡 Medium | Y-axis gyro noise root cause | 6× noisier than X/Z — vibration or sensor? |
| ✅ Done | Four-bar kinematic map | Test 13 completed on all 4 legs; revealed FR/BR sign inversion and 3-5° hysteresis |
| 🟢 Lower | Multi-servo validation | Rerun Tests 6, 7, 9 on 2+ more servos to check spread |
| 🟢 Lower | Link masses | Test 14 (scale) — Validate CAD masses in `pug_scene.xml` (CAD=2.038kg, servo mass unaccounted) |
| 🟢 Lower | Friction coefficient | Test 15 (tilt surface) — Validate `0.8` in `pug_scene.xml` |
| 🟢 Lower | Torque constant Kt | Test 16 (empirical moment-arm rig — NOT datasheet) |
| 🟢 Lower | Joint compliance | Test 17 (mass rig) |
