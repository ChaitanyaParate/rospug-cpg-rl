# v82 Hardware Run Log
> **Archived run snapshot:** This page records one historical run or experiment; its settings and interpretation are not current operating instructions. Keep its measurements tied to the named artifacts, and consult the repository README plus the active source/configuration for current behavior.


**Date:** 2026-09-28  
**File:** `pug_rl_20230302_210158.jsonl`  
**Steps:** 255 (with action) | **Duration:** 18.5 s  
**Battery:** 11.94 V  
**Outcome:** ❌ Very bad movement — heavy spinning, large pitch/roll excursions

---

## Observed Behaviour

- All four legs moving, but violently asymmetric
- Heavy yaw spinning (gyro_z max_abs = 103.2 rad/s, mean = −0.52)
- Large pitch excursions (max_abs = 49.5°), large roll (max_abs = 34.7°)
- No recovery_mode triggered — motion degraded too fast
- Action saturation modest (mean=0.441, >0.9: 0%) — policy not saturated

---

## Root Cause: Left/Right Thigh PWM Axis Asymmetry

### Physical Ground Truth (README L455–L462)

| Servo | Center PWM | PWM ↑ → | `+(ctrl)` effect |
|---|---|---|---|
| FR_thigh (ID2) | 300 | → **forward** ✅ | correct |
| FL_thigh (ID5) | 700 | → **backward** ❌ | wrong |
| BR_thigh (ID8) | 300 | → **forward** ✅ | correct |
| BL_thigh (ID11) | 700 | → **backward** ❌ | wrong |

Right thighs (center=300): `ctrl+` → PWM increases → forward ✅  
Left thighs (center=700): `ctrl+` → PWM increases → **backward** ❌

### Why the Previous Fix (v81) Didn't Solve It

The v81 fix negated `thigh_offset` in `_cpg_to_joints` (`-thigh_offset[i]`) and reverted to `+(ctrl)` in `_action_to_pwm`. This correctly fixed the *static lean* for right legs (FR/BR, center=300), but the left legs (FL/BL, center=700) still had their full CPG oscillation direction inverted. v82 ran with unchanged code from v81 and showed the same failure.

### Progression

| Version | FL/BL thigh mapping | Result |
|---|---|---|
| v80 | `-(ctrl)` | All thighs inverted → backward but coordinated |
| v81 | `+(ctrl)` + negate offset in `_cpg_to_joints` | Partial fix (right legs OK, left legs oscillation backward) |
| v82 | Same as v81 | Same failure — heavy spinning |

---

## Fix Applied (for v83)

**File:** `pug_rl_node.py` — `_action_to_pwm()`

```python
# BEFORE (v81/v82 — wrong):
pwm[5] = +(ctrl[4]) * RAD_TO_PWM + 700  # FL_thigh
pwm[7] = +(ctrl[5]) * RAD_TO_PWM + 700  # BL_thigh

# AFTER (v83 fix — correct):
pwm[5] = -(ctrl[4]) * RAD_TO_PWM + 700  # FL_thigh: -(ctrl) → PWM↓ → forward ✅
pwm[7] = -(ctrl[5]) * RAD_TO_PWM + 700  # BL_thigh: -(ctrl) → PWM↓ → forward ✅
```

`_cpg_to_joints` is **unchanged** — the `-(ctrl)` in `_action_to_pwm` automatically
handles the full ctrl inversion (both oscillation and offset) for left thighs.

---

## Key Metrics

| Metric | Value |
|---|---|
| Steps | 255 |
| Duration | 18.5 s |
| Action saturation mean | 0.441 |
| Saturation >0.9 | 0% |
| Max roll | 34.7° |
| Max pitch | 49.5° |
| Gyro Z max_abs | 103.2 rad/s |
| `\|LF−RB\| thigh_amp` | 0.100 rad (high — diagonal broken) |
| `\|RF−LB\| thigh_amp` | 0.037 rad |
| Recovery steps | 0 / 255 |
