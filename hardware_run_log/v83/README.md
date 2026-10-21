# v83 Hardware Run Log
> **Archived run snapshot:** This page records one historical run or experiment; its settings and interpretation are not current operating instructions. Keep its measurements tied to the named artifacts, and consult the repository README plus the active source/configuration for current behavior.


**Date:** 2026-09-28  
**File:** `pug_rl_20230302_210143.jsonl`  
**Steps:** 180 (with action) | **Duration:** 12.4 s  
**Battery:** 11.91 V  
**Outcome:** ❌ Worse than v82 — spinning intensified (gyro_z max 125.5 rad/s)

---

## Observed Behaviour

- Still spinning aggressively (gyro_z max_abs = 125.5 rad/s, mean = +12.9)
- Diagonal correlation LF↔RB = **−0.72** (should be +, they're completely anti-phase)
- FR_thigh leaning **backward** (mean PWM = 279.6, below center 300)
- BR_thigh leaning **forward** (mean PWM = 358.5, above center 300)
- FR and BR fighting each other → maximum yaw torque on right side

---

## Root Cause: Double Sign Error on thigh_offset

### The v82 fix introduced a new offset asymmetry

The v82 fix changed FL/BL thighs from `+(ctrl)` to `-(ctrl)` in `_action_to_pwm`.
This correctly fixed the **oscillation direction** for left thighs, but broke the
**thigh_offset** direction for FR/BR:

```
_cpg_to_joints:   ctrl[j_thigh] = ts*(amp*theta) - thigh_offset[i]  ← v81 negation

_action_to_pwm:
  FR/BR: pwm = +(ctrl)*RAD + 300  → offset contribution = −offset*RAD
              positive offset → PWM DOWN from 300 → BACKWARD ❌
  FL/BL: pwm = -(ctrl)*RAD + 700  → offset contribution = +offset*RAD  
              positive offset → PWM DOWN from 700 → FORWARD ✅ (correct by double negation)
```

Result: FL/BL leans correct direction, FR/BR leans **backward** → robot spins.

### Correct fix (v84)

Remove the negation in `_cpg_to_joints` (revert `−` to `+` for `thigh_offset`).
With `+thigh_offset` and the current `_action_to_pwm`:

```
FR/BR: pwm = +(ts*theta + offset)*RAD + 300  → positive offset → PWM UP → FORWARD ✅
FL/BL: pwm = -(ts*theta + offset)*RAD + 700  → positive offset → PWM DOWN → FORWARD ✅
```

Both legs: **positive thigh_offset = lean forward** — matches Isaac Lab convention exactly.

---

## Per-Servo PWM Summary

| Servo | Joint | Center | Mean PWM | Bias | Direction |
|---|---|---|---|---|---|
| ID1 | FR_hip | 500 | 501.0 | +1.0 | Neutral ✅ |
| ID2 | FR_thigh | 300 | **289.0** | **−11.0** | **Backward ❌** |
| ID3 | FR_calf | 500 | 524.2 | +24.2 | Slight bend |
| ID4 | FL_hip | 500 | 501.2 | +1.2 | Neutral ✅ |
| ID5 | FL_thigh | 700 | **683.5** | **−16.5** | **Forward ✅** |
| ID6 | FL_calf | 500 | 484.6 | −15.4 | Slight bend |
| ID7 | BR_hip | 500 | 496.3 | −3.7 | Neutral ✅ |
| ID8 | BR_thigh | 300 | **358.5** | **+58.5** | **Forward ✅** |
| ID9 | BR_calf | 500 | 527.0 | +27.0 | Slight bend |
| ID10 | BL_hip | 500 | 499.5 | −0.5 | Neutral ✅ |
| ID11 | BL_thigh | 700 | **666.9** | **−56.6** | **Forward ✅** |
| ID12 | BL_calf | 500 | 484.3 | −15.7 | Slight bend |

FR_thigh is the only thigh leaning backward. All others lean forward.
FR and BR on the **same side** are fighting each other — pure spin torque.

---

## Diagonal Analysis

| Pair | Correlation | Expected | Status |
|---|---|---|---|
| LF ↔ RB (diagonal 1) | −0.723 | > +0.5 | ❌ Anti-phase |
| RF ↔ LB (diagonal 2) | −0.459 | > +0.5 | ❌ Anti-phase |

Both trot diagonals are anti-correlated — gait coordination completely broken.

---

## Fix Applied (for v84)

**File:** `pug_rl_node.py` — `_cpg_to_joints()`

```python
# BEFORE (v81/v82/v83 — wrong sign):
ctrl[j_thigh] = (ts * (curr_thigh_amp * theta[cpg_thigh])) - thigh_offset[i]

# AFTER (v83 fix — correct for both +(ctrl) and -(ctrl) legs):
ctrl[j_thigh] = (ts * (curr_thigh_amp * theta[cpg_thigh])) + thigh_offset[i]
```

Combined with v82's `-(ctrl)` for FL/BL in `_action_to_pwm`, the full chain is now:

| Leg | `_cpg_to_joints` | `_action_to_pwm` | Offset effect | Physical |
|---|---|---|---|---|
| FR/BR | `ts*theta + offset` | `+(ctrl)+300` | `+offset*RAD` | forward ✅ |
| FL/BL | `ts*theta + offset` | `-(ctrl)+700` | `−(ts*theta+offset)*RAD` → positive offset = PWM down | forward ✅ |
