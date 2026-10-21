# v84 Hardware Run Log
> **Archived run snapshot:** This page records one historical run or experiment; its settings and interpretation are not current operating instructions. Keep its measurements tied to the named artifacts, and consult the repository README plus the active source/configuration for current behavior.


**Date:** 2026-09-28  
**File:** `pug_rl_20230302_210249.jsonl`  
**Steps:** 212 | **Duration:** 15.3 s  
**Outcome:** ❌ Extremely bad movement — trot gait completely broken, servos out of sync.

---

## Observed Behaviour

- **Trot Diagonals Completely Broken:** 
  - LF↔RB correlation: **−0.312** (should be > +0.5, they should swing together)
  - RF↔LB correlation: **−0.747** (should be > +0.5)
- **Extreme Spinning:** Gyro Z mean was +2.5 rad/s, with spikes up to 79 rad/s.
- The left legs (LF/LB) were oscillating out of phase with the expected trot pattern, effectively making legs on the same side swing together (or similar broken phase relationships).

---

## Root Cause Analysis: The "Double Inversion" Bug

The v82 and v83 fixes attempted to correct thigh servo inversion logic at the `_action_to_pwm` level by changing FL and BL thighs to use `-(ctrl)`. However, comparing against the **safe save point (commit `ffb5a8b`)** revealed a critical misunderstanding of how the CPG controller was originally designed to handle physical axis inversion.

In the PMTG CPG logic (`_cpg_to_joints`), each leg has a `ts` (thigh sign) parameter:
`ts = {lf: -1, lb: -1, rf: +1, rb: +1}`

In the safe save point, the thigh control was calculated as:
`ctrl[j_thigh] = ts * (curr_thigh_amp * theta[cpg_thigh] + thigh_offset[i])`
And `_action_to_pwm` used `+(ctrl)` for **all** thighs.

**Why the v82/v83 fixes broke the gait:**
1. **The Trot Phase:** By introducing `-(ctrl)` for FL/BL in `_action_to_pwm`, we effectively added a *second* inversion to the left legs. The `ts=-1` already inverted the oscillation for the left legs at the CPG level. The extra `-(ctrl)` negated it again. This meant LF and RF ended up swinging in the **same** direction physically, destroying the trot gait.
2. **The Thigh Offset:** In v81, we moved `thigh_offset` outside the `ts` multiplication. This meant the policy's learned offset (which expects `ts=-1` to flip it for the left side) was applied with the wrong sign for half the robot, causing the backward-leaning behavior seen in v83.

---

## Fix Applied (Revert to Safe State)

We completely reverted the thigh logic to match the safe save point:

1. **`_action_to_pwm`**: Reverted FL and BL thighs from `-(ctrl)` back to `+(ctrl)`. All 4 thighs now use `+(ctrl)`. The physical axis inversion is exclusively handled by the CPG `ts` parameter.
2. **`_cpg_to_joints`**: Reverted the thigh control equation to place `thigh_offset` back **inside** the `ts` multiplication:
   `ctrl[j_thigh] = ts * (curr_thigh_amp * theta[cpg_thigh] + thigh_offset[i])`

This ensures that both the dynamic oscillation (`amp * theta`) and the static lean (`thigh_offset`) correctly respect the physical hardware inversion mapped by `ts=-1` for the left legs, matching the PMTG architecture's intended design.
