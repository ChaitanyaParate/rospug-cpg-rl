# Hardware Run Log — Version 9 (v9)
> **Archived run snapshot:** This page records one historical run or experiment; its settings and interpretation are not current operating instructions. Keep its measurements tied to the named artifacts, and consult the repository README plus the active source/configuration for current behavior.


## 📌 Summary
- **Log File**: `pug_rl_20230302_210154.jsonl` (33 steps)
- **Status**: The robot crab walk was fixed, but it began walking **BACKWARDS** and fell over, triggering the recovery gate repeatedly.

---

## ❌ Root Cause Analysis (Bugs 18 & 19)

In v8 and prior, the array ordering mismatch completely scrambled the signals. For example, FL thigh was being driven by LB thigh signals, and FR thigh was being driven by RF hip signals. Because of this massive scrambling, we could not see the true physical servo directions in action.

Now that v9 correctly routes `ctrl[thigh]` to the thigh servos, the true physical direction of the joints was exposed: **all four thighs and two calves were physically inverted!**

### 1. Thigh Inversion (Walking Backwards)
- **Sim Convention**: Negative target = FWD (left legs), Positive target = FWD (right legs).
- **v9 PWM Formulas**: `+ctrl`. 
- **Physical Reality**: Because the robot walked backwards, it means `+ctrl` caused the thighs to move backwards. To fix this, ALL FOUR THIGHS must use `-(ctrl)`.
  - Right Thighs: `-(+)` = PWM↓ = FWD.
  - Left Thighs: `-(-)` = PWM↑ = FWD.

### 2. Calf Inversion (Extending instead of Lifting)
- **Sim Convention**: Negative target = LIFT (left legs), Positive target = LIFT (right legs).
- **v9 PWM Formulas**: Right calves used `-ctrl`, Left calves used `+ctrl`.
- **Physical Reality**:
  - Right Calves: `-ctrl` → `-(+)` = PWM↓ = UP (Correct!)
  - Left Calves: `+ctrl` → `+(-)` = PWM↓ = DOWN (Incorrect!). The left legs were extending into the ground during swing instead of lifting!
  - **Fix**: ALL FOUR CALVES must use `-(ctrl)`. Left calves with `-ctrl` → `-(-)` = PWM↑ = UP.

---

## 🛠️ Changes Made (Fixes for v10)

1. **Inverted All Thighs**: Changed `PWM[4, 5, 6, 7]` to `-(ctrl)` so they move FORWARD when commanded.
2. **Inverted Left Calves**: Changed `FL_calf` and `BL_calf` to `-(ctrl)` so they LIFT during swing instead of extending.

### The Unified Physical Sign Truth Table

Because the robot is physically symmetric (the left side is a mirror image of the right), the math works out perfectly when **all 8 thigh/calf servos use `-(ctrl)`**:

| Joint | Sim LIFT/FWD Target | `_action_to_pwm` | PWM Effect | Physical Move |
|---|---|---|---|---|
| Right Calves | + (Positive) | `-(+)` | PWM↓ | UP (LIFT) ✓ |
| Left Calves | - (Negative) | `-(-)` | PWM↑ | UP (LIFT) ✓ |
| Right Thighs | + (Positive) | `-(+)` | PWM↓ | FWD ✓ |
| Left Thighs | - (Negative) | `-(-)` | PWM↑ | FWD ✓ |
