# Run v16
> **Archived run snapshot:** This page records one historical run or experiment; its settings and interpretation are not current operating instructions. Keep its measurements tied to the named artifacts, and consult the repository README plus the active source/configuration for current behavior.


## Observations
- Better and smoother overall movement (improvement from v15).
- Robot still moves backward instead of forward.
- Front left (FL) leg is not lifting, resulting in dragging and causing the robot to turn.

## Analysis

### Issue 1: HW_THIGH_SCALE base value mismatch (silent wrong amplitude)
- **Root Cause:** `HW_THIGH_SCALE = 1.4` was set with the incorrect assumption that the base `THIGH_AMP` (imported from `visualize_gaits.py`) was `0.25 rad`. The actual base is `0.125 rad` (the hardware-safe value set during v12/v13 work).
- **Effect:** `THIGH_AMP = 0.125 * 1.4 = 0.175 rad` instead of the intended `0.35 rad`.
- **Evidence:** v16 log shows FL_thi PWM span = **84 PWM**, which exactly matches the prediction for `0.175 rad` (`2 * 0.175 * 238.73 ≈ 84 PWM`). The intended 0.35 rad would have produced 167 PWM.
- **Consequence:** With `THIGH_AMP = 0.175 rad` and `FRONT_THIGH_OFFSET = 0.15 rad`, the net stance retraction is only `0.175 - 0.15 = 0.025 rad` — the offset still consumes 86% of the amplitude! FL_thi PWM at stance was [694-722], staying above neutral (700) meaning the leg was never actually retracting below the stand position.

### Issue 2: Telemetry misalignment (logging bug)
- The logged `joints.lf_thigh.cmd` iterates `enumerate(self._joint_names)` (leg-ordered) but indexes into `ctrl_policy` which is type-ordered (JOINT_IDX). This means the displayed `cmd` for each joint is reading from a different joint's type-ordered index. The **servo commands are correct** (computed via type-ordered indices), but the **log labels are wrong**. This makes it impossible to directly correlate logged `cmd` to logged `pwm_cmd` without accounting for index reordering.

## Fixes Implemented
- `HW_THIGH_SCALE` corrected from `1.4` to `2.8`: `0.125 * 2.8 = 0.35 rad` actual amplitude.
  - Net stance retraction: `0.35 - 0.15 = 0.20 rad` (12°) — sufficient to lift under load.
  - Predicted FL_thi PWM: stance→648, swing→819. Span = **167 PWM** (vs. 84 in v16).
  - All within safe physical limits [260, 855].
- Updated the override comment to explicitly state the base value (`0.125`) to prevent this mistake recurring.
