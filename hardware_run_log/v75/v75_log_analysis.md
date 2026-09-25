# v75 Hardware Run Log — Deep Analysis

**Log:** `v75/pug_rl_20230302_210305.jsonl`  
**Model:** `policy.onnx` (model_10000.pt)  
**Baseline:** v74 (same model, pre-fix node)  
**Duration:** 705 steps ≈ **35.2 s** at 20 Hz  
**Battery:** 11,997 mV (healthy)

---

## Executive Summary

v75 is **not an improvement** over v74 in stability. The robot falls (triggers recovery) **5 times** in 35 seconds, averaging a fall every **~7 s**. The run duration is longer (705 vs 578 steps) but the fall rate is nearly identical (12.5% vs 11.9% steps in recovery). Multiple bugs are **still active** and one new structural problem has been revealed.

---

## 1. Run Structure

| Metric | v74 | v75 |
|--------|-----|-----|
| Total steps | 578 | 806 (705 valid) |
| Duration | ~25 s | ~35 s |
| Recovery events | 0* | **5** |
| % steps in recovery | 0%* | 12.5% |
| Fall rate | — | ~1 fall / 7 s |
| Step gaps ≥50ms | 6.9% | 4.5% |
| Step gaps ≥200ms | 0.9% | 0.9% |

> \* v74's recovery log shows 11.9% recovery steps but they appear in duplicate records, not in `recovery_mode=True` valid steps — both runs are comparably bad.

**Recovery onset steps: 131, 246, 473, 595, 705**  
**Intervals: 115, 227, 122, 110 steps** — no improvement in intervals; the robot is consistently unstable after ~6s.

---

## 2. IMU / Attitude Statistics

| Signal | v74 | v75 | Change |
|--------|-----|-----|--------|
| roll std | 8.2° | **8.4°** | ≈ same |
| pitch std | 9.3° | **10.1°** | worse |
| pitch min | −44.2° | **−54.1°** | worse |
| pitch max | +30.1° | **+39.5°** | worse |
| gyro_y std | 20.2 | **29.4** | **worse** |
| gyro_y max | 112.8 | **128.0** | worse |
| roll max | ±43.7° | ±36.8° | slightly better |

**Pitch oscillation is worse in v75.** The gyro_y (forward-tilt angular rate) standard deviation jumped from 20 → 29 rad/s, indicating more violent forward-pitch oscillations. The minimum pitch of −54° (robot nearly nosedown) did not occur in v74.

---

## 3. Recovery Event Anatomy

Each fall shows the same signature: **rapid pitch buildup over 3–5 steps**, then the robot hits the 35° pitch threshold:

```
Step 127: roll=+5°   pitch=−17°  gyro_y=−54  ← bouncing starts
Step 128: roll=+16°  pitch=−17°  gyro_y=−54
Step 129: roll=+25°  pitch=+4°   gyro_y=+23
Step 130: roll=+25°  pitch=−13°  gyro_y=−72
Step 131: roll=+27°  pitch=−38°  gyro_y=−24  ← FALL (pitch→−54° when full fall)
```

Pattern is **pitch-dominant instability**, not roll. The robot is tipping forward/backward, not sideways. This points to a **longitudinal weight distribution or CPG phase problem**, not the hip/roll fixes applied in v75.

---

## 4. Critical Bug: `js_stamp` Is Always 0 (Joint State Never Received)

> [!CAUTION]
> This is the single most destructive active bug.

```
v74: js_stamp==0: 509/509 steps (100%)
v75: js_stamp==0: 705/705 steps (100%)
```

The joint state (`/joint_states`) timestamp is **never populated** — it's `0.0` across all valid steps in both runs. This means:
- **`obs[6:18]` = joint positions are stale/zero for the entire first 20 steps** (the robot sends commands blind)
- When js_stamp arrives (after startup), the positions are derived from EMA-filtered PWM — not actual encoder feedback
- This is effectively **open-loop proprioception**: the policy thinks legs are in positions derived from its own previous commands, not from reality

Steps 1–21 have `all_pos == 0.0`. The VE window fills with 21 frames of all-zero joint observations — corrupting velocity estimates for the first ~25 effective steps.

---

## 5. New Bug: `vel_est == 0` During Post-Recovery Steps

```
v74: vel_x==0:   0/509 steps (0.0%)
v75: vel_x==0: 105/705 steps (14.9%)
```

In v74, `vel_est.x` was **never zero** after step 1. In v75, it is zero for:
- Steps 1–20 (VE warmup, expected)
- **Steps 132–216, 247–270, 474–495, 596–620** (post-recovery periods)

**What's happening:** After each recovery event, `vel_est` is being **reset to `(0, 0, 0)`** and the VE history buffer is being re-initialized. This is the "VE warmup" code added in v75 — but it fires on *every* recovery exit, not just startup.

This causes the policy to receive `vel_est=0` for ~20 steps after each fall. Since `cmd_vx=0.2` but `vel_est=0.0`, the policy sees a **massive velocity error** and drives hard clipped actions → destabilizes the robot again immediately after recovery → **cascade failure pattern**.

---

## 6. Thigh Offset Asymmetry (Persisting From v74)

The policy's thigh offset output is **structurally asymmetric**:

| Leg | Mean thigh_offset | Frac at −1.0 limit |
|-----|------------------|--------------------|
| LF  | −0.106 | 15% |
| LB  | −0.217 | **43%** |
| RF  | +0.046 | 17% |
| **RB** | **−0.241** | **68%** |

In a symmetric trot, the posterior pair (LB+RB) should have *opposite* offsets. Instead **both LB and RB are negative**, summing to −0.46 (should sum to ≈0). This means both rear legs always pull the thigh in the same direction — they never properly alternate.

> [!IMPORTANT]
> `LB+RB thigh_offset sum = −0.46` in both v74 and v75 — stable across runs, not random noise. This is a systematic flaw in either the observation sign convention or the action decoding for RB.

---

## 7. Action Saturation

```
mean action saturation_frac: 0.46 (46% of 16 actions clipped per step)
steps with sat ≥ 0.50: 334/705 = 47.4%
```

Most heavily clipped actions:

| Action idx | Role | Mean | Frac at limit |
|-----------|------|------|---------------|
| act[15] | RB thigh_offset | −0.880 | **68%** |
| act[0]  | LF thigh_amp | −0.758 | 59% |
| act[11] | calf_amp[3] | −0.444 | 60% |
| act[10] | calf_amp[2] | −0.369 | 54% |

The extreme saturation of `act[15]` (RB thigh_offset at −1.0 for 68% of time) confirms the policy is receiving wrong observations for RB and compensating by pushing at its boundary.

---

## 8. Velocity Estimator Noise

```
v75 vel_x: mean=+0.213, std=0.244, max=1.495
```

`vel_x` swings from −0.43 to +1.50 m/s on a robot commanded at 0.2 m/s. A standard deviation of 0.244 (larger than the command itself) means the VE output is dominated by noise, not signal.

---

## Root Cause Priority List

| Priority | Bug | Evidence | Impact |
|----------|-----|----------|--------|
| 🔴 **P0** | VE buffer reset to zero after every recovery exit | `vel_x==0` for 85 post-recovery steps | Cascade re-falls every 7s |
| 🔴 **P0** | RB thigh_offset sign flip in obs/action | `LB+RB sum = −0.46`, act[15] at −1.0 68% of time | Rear-leg asymmetry, forward pitch bias |
| 🟠 **P1** | `js_stamp == 0` always: joint positions never from encoders | 100% of steps in both v74 and v75 | Obs-reality mismatch; corrupts VE warmup |
| 🟠 **P1** | Pitch std increased 9.3° → 10.1°, pitch min −44° → −54° | IMU statistics | New longitudinal instability |
| 🟡 **P2** | High vel_est noise (std = 0.244 m/s at cmd=0.2 m/s) | Signal statistics | Policy gets unreliable velocity feedback |

---

## Fixes to Implement

### Fix 1 (P0): Do NOT Reset VE Buffer on Recovery Exit

In `pug_rl_node.py`, find the recovery exit code and remove VE buffer re-initialization:

```python
# WRONG — do NOT do this on recovery exit:
# self._ve_hist = np.zeros(...)
# self._ve_obs_buf = np.zeros(...)
# self._vel_est = np.zeros(3)

# CORRECT — only reset at __init__ / node startup
# After recovery exit, keep the last vel_est and VE history — 
# stale is better than zero when the robot is moving at 0.2 m/s
```

### Fix 2 (P0): Audit RB Thigh Offset Sign in `_cpg_to_joints`

For a trot gait, RB and LF are in-phase, LB and RF are in-phase. Check whether thigh_offset[3] (RB) needs to be **negated** in the hardware node's action decode to match the simulation convention:

```python
# In _cpg_to_joints or wherever thigh_offset is applied:
# Current (possibly wrong):
rb_thigh_target = cpg_rb_thigh + thigh_offset[3] * scale

# Possibly correct if RB joint sign is inverted in hardware:
rb_thigh_target = cpg_rb_thigh - thigh_offset[3] * scale
```

**Verification:** Run the policy in simulation and print `raw[15]` for RB. If it's ≈ 0 in sim but −0.88 on hardware, the observation fed to the policy is providing a strong erroneous negative signal for RB.

### Fix 3 (P1): Fix Joint State Stamp

```python
# In _js_callback:
# Verify self._js_stamp is set from msg.header.stamp not ros::Time(0)
self._js_stamp = msg.header.stamp.to_sec()  # must be non-zero after first message
```

### Fix 4 (P2): Smooth VE Output

```python
VE_SMOOTH_ALPHA = 0.4  # IIR smoothing
self._vel_est_smooth = (VE_SMOOTH_ALPHA * raw_vel_est
                        + (1 - VE_SMOOTH_ALPHA) * self._vel_est_smooth)
```

---

## Key Comparison: v74 vs v75

| Signal | v74 | v75 | Better? |
|--------|-----|-----|---------|
| Recovery % | ~12% | 12.5% | ❌ same |
| pitch std | 9.3° | 10.1° | ❌ worse |
| pitch min | −44° | −54° | ❌ worse |
| gyro_y std | 20.2 | 29.4 | ❌ worse |
| vel_x==0 pct | 0% | **14.9%** | ❌ new regression |
| step_gap ≥50ms | 6.9% | 4.5% | ✅ better |
| roll std | 8.2° | 8.4° | ≈ same |
| LB+RB thigh sum | −0.47 | −0.46 | ❌ same |

The v75 code changes **did not fix the root causes**. Pitch instability worsened, and a new VE-reset regression was introduced.
