# v85 Hardware Run Log
> **Archived run snapshot:** This page records one historical run or experiment; its settings and interpretation are not current operating instructions. Keep its measurements tied to the named artifacts, and consult the repository README plus the active source/configuration for current behavior.


**Date:** 2026-09-28  
**File:** `pug_rl_20230302_210152.jsonl`  
**Steps:** 236 | **Duration:** 20.5 s  
**Outcome:** ❌ Legs leaning too far backward. Diagonal coordination still broken.

---

## Observed Behaviour

- **Legs leaning backward:** The FL, BL, and BR legs were predominantly leaning backward instead of finding a forward posture or central balance.
- **Trot Diagonals Broken:** 
  - LF↔RB correlation: **−0.731** (should be > +0.5)
  - RF↔LB correlation: **−0.654** (should be > +0.5)
- **Instability:** Mean gyro Z was +1.7 rad/s, peaking at 86.8 rad/s, indicating significant spinning.

---

## Root Cause Analysis: The `thigh_offset` vs `ts` Sign Flipping

The user correctly noticed that the legs were going too far backwards. A careful analysis of how `thigh_offset` is applied in `_cpg_to_joints` revealed the issue.

The PMTG policy outputs `thigh_offset` in simulation joint-space. In the simulation URDF, the left-leg joint polarity is mirrored relative to the right. To move the legs forward, the policy learns to output:
- `rf_offset = +0.2666` (positive = forward)
- `lf_offset = -0.2666` (negative = forward)

In `v84`, `_cpg_to_joints` calculated the thigh control signal as:
`ctrl[j_thigh] = ts * (curr_thigh_amp * theta[cpg_thigh] + thigh_offset[i])`

Because `thigh_offset` was **inside** the `ts` multiplication, the `ts = -1` for the left legs (LF/LB) **flipped the sign** of the policy's offset:
- For LF: `ts * offset = -1 * (-0.2666) = +0.2666` (which translates to PWM > 700 → **BACKWARD**)
- For LB: `ts * offset = -1 * (-0.2332) = +0.2332` (which translates to PWM > 700 → **BACKWARD**)

This incorrect sign inversion caused the left legs to lean backward instead of forward.

*(Note: The policy outputs a negative offset for BR (-0.2527), which results in a PWM of ~240 (below center 300, backward). This is physically correct; the back legs naturally lean backward during stance to push the body forward.)*

---

## Fix Applied (for v86)

**1. Moved `thigh_offset` outside `ts` in `_cpg_to_joints`**

To ensure the offset is correctly applied in the simulation joint-space, it must be placed *outside* the `ts` multiplication:

```python
# BEFORE (v84 bug):
ctrl[j_thigh] = ts * (curr_thigh_amp * theta[cpg_thigh] + thigh_offset[i])

# AFTER (v85 fix):
ctrl[j_thigh] = ts * (curr_thigh_amp * theta[cpg_thigh]) + thigh_offset[i]
```

This prevents `ts` from incorrectly flipping the sign of the policy's learned offset for the left legs.

**2. Added `thigh_offset_pwm` Logging**

To make it easier to diagnose static posture issues in the future, we added `thigh_offset_pwm` to the `action` dictionary in the JSONL logs. This logs the static PWM contribution of the offset per servo, making it instantly clear which direction the offset is pulling the leg.
