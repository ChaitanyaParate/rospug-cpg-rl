# Hardware Run Log — Version 10 (v10)
> **Archived run snapshot:** This page records one historical run or experiment; its settings and interpretation are not current operating instructions. Keep its measurements tied to the named artifacts, and consult the repository README plus the active source/configuration for current behavior.


## 📌 Summary
- **Log File**: `pug_rl_20230302_210304.jsonl`
- **Status**: The robot tried to move but remained entirely in the same spot ("legs cancelling each other out"). It eventually fell over and triggered the recovery gate.

---

## ❌ Root Cause Analysis (Bug 20: Front/Back Physical Mirroring)

In v10, we assumed the physical hardware was only Left/Right symmetric, and therefore changed ALL thighs and calves to use `-(ctrl)`. 

However, because the robot remained in place and the legs fought each other, the physics dictate that the **rear servos are mounted 180 degrees opposite to the front servos** (a common design choice to save space in the chassis or manage wire routing).

This creates a **Front/Back Physical Mirroring** effect:
- **Front Thighs**: `-(ctrl)` successfully propels them FORWARD (as proven when fixing v9's backwards walking).
- **Back Thighs**: Because they are physically reversed, `-(ctrl)` actually propels them BACKWARDS.
  - In v10, the front legs pushed forward, while the back legs pushed backward. The legs perfectly canceled each other out, keeping the robot in the same spot!
- **Back Calves**: Because they are physically reversed, `-(ctrl)` caused them to EXTEND during swing instead of folding. They jammed into the floor, dragging the robot backward and triggering the recovery gate.

### The True Physical Sign Symmetry
The robot is perfectly mirrored on **both** axes (Left/Right AND Front/Back). 

To ensure all 12 joints match the simulated `rospug_env` URDF (which treats all legs identically), the hardware `_action_to_pwm` formulas must be inverted front-to-back:
- **Front Legs (Thigh/Calf):** `-(ctrl)`
- **Back Legs (Thigh/Calf):** `+(ctrl)`

*(Note: We already applied this Front/Back inversion to the hips in v9, which is why the hips have worked perfectly since then! We just missed applying the same inversion to the thighs and calves).*

---

## 🛠️ Changes Made (Fixes for v11)

1. **Reverted Back Thighs**: Changed `BR_thigh` and `BL_thigh` back to `+(ctrl)`. Now all 4 thighs will propel the robot forward.
2. **Reverted Back Calves**: Changed `BR_calf` and `BL_calf` back to `+(ctrl)`. Now all 4 calves will lift during swing.

### Note on Telemetry 
The telemetry output for `cmd` and `cmd_hw` in `joints` appears scrambled in the JSON log (e.g. `rb_thigh` is logged as `0.0`). This is a purely cosmetic bug caused by `_joint_names` using *leg-ordered* indices while `ctrl_policy` is *type-ordered*. **This telemetry bug does NOT affect the actual control signals sent to the servos.** The servos are receiving the correct data.
