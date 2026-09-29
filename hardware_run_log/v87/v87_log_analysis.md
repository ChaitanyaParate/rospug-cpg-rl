# V87 Hardware Run Analysis

## Objective
Diagnose the violent, out-of-sync leg movement and heavy oscillation observed in run v87 when the robot was suspended in the air.

## Root Cause Analysis
The issue was caused by a combination of two separate, compounding fixes applied across v82 and v85 that inadvertently created a **double sign inversion** on the left thighs:

1. **v82 Fix (`_action_to_pwm`)**: Flipped the FL and BL thigh mapping from `+(ctrl)` to `-(ctrl)` because the center is 700. This fixed the spinning, but it meant the `ctrl` signal's sign convention changed.
2. **v85 Fix (`_cpg_to_joints`)**: Attempted to fix a thigh offset lean by moving the offset calculation and changing the sign: `ctrl[j_thigh] = ts*(amp*theta) + offset`.

Because `ts` for the left side is `-1`, the original safe code (`ts*(... + offset)`) naturally inverted the offset. When we moved the offset outside and changed signs in both places, the static offset cancelled out correctly, but the **dynamic CPG oscillation (`ts*amp*theta`) was inverted twice**.

This meant the left legs were swinging backward while the right legs were swinging forward, completely breaking the trot gait and causing the massive oscillation observed by the user.

## Resolution: Reverting to the Safe Save Point
The tuning and kinematic mapping logic in `pug_rl_node.py` had become overly complex with stacked fixes (omega scaling, EMA tau tuning, gap caps, and sign flips).

To resolve this, we performed a clean revert to the `ffb5a8b` ("Safe Save Point") logic:
1. **Kinematics Restored**: Restored `_cpg_to_joints` and `_action_to_pwm` exactly to their safe baseline formulas.
2. **Tuning Restored**: Reverted `K_ROLL` (0.4), `action_ema_tau` (0.60), and `pwm_smooth_alpha` (0.65).
3. **Bandaids Removed**: Removed the `HW_OMEGA_SCALE` (0.60) and the `_post_gap_step` CPG phase cap.

**What was kept**: The 16-dim PMTG architecture upgrade. The dynamic `thigh_offset` is still parsed from the policy and passed into the CPG formula, but the formula itself is identical to the stable baseline.

The code is now clean, safe, and ready for the next test run.
