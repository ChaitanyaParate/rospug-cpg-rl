# Run v20 (The Sim-to-Real Inversion Fix)
> **Archived run snapshot:** This page records one historical run or experiment; its settings and interpretation are not current operating instructions. Keep its measurements tied to the named artifacts, and consult the repository README plus the active source/configuration for current behavior.


## Observations
- In v20, `FRONT_THIGH_OFFSET` was increased to `0.28` (to match Isaac Lab's effective `-0.30` bias), yet the robot *still* moved backward, and the front legs appeared to be shifted backward instead of forward.
- A deep review of the physical PWM mappings compared to Isaac Lab's URDF revealed a catastrophic mapping error.

## Analysis: The Great Inversion
1. **Isaac Lab URDF Kinematics:**
   - Left legs (`lf_thigh`, `lb_thigh`) have a pitch offset of `+0.785`. A **Negative** joint target moves the leg **FORWARD**.
   - Right legs (`rf_thigh`, `rb_thigh`) have a mirrored pitch offset of `-0.785`. A **Positive** joint target moves the leg **FORWARD**.
2. **Hardware Mappings (`pug_rl_node.py`):**
   - The original `_action_to_pwm` mapped `FL_thi` as `-(ctrl)`, meaning Positive `ctrl` went BACKWARD (Matches Sim).
   - BUT it mapped `FR_thi` as `-(ctrl)`. Since `PWM>300` is FORWARD for `FR`, Positive `ctrl` went BACKWARD (Inverted from Sim).
   - It mapped `BL_thi` as `+(ctrl)`. Since `PWM>700` is FORWARD for `BL`, Positive `ctrl` went FORWARD (Inverted from Sim).
   - It mapped `BR_thi` as `+(ctrl)`. Since `PWM>300` is BACKWARD for `BR`, Positive `ctrl` went BACKWARD (Inverted from Sim).
3. **The Result:**
   - Three of the four legs were mapping CPG targets backwards.
   - When we applied `FRONT_THIGH_OFFSET = 0.28` to `FL` and `FR`, `FL` shifted forward properly, but `FR` shifted backward due to the inversion!
   - During stance, the inverted hardware mapping caused the legs to sweep from Backward to Forward (relative to the body), effectively pushing the robot backward.

## Fixes Implemented
- Completely overhauled `_action_to_pwm` thigh mappings to mirror Isaac Lab physically:
  - `FL_thi` (ID5): `+(ctrl)` -> Matches `-target=FWD`
  - `FR_thi` (ID2): `+(ctrl)` -> Matches `+target=FWD`
  - `BR_thi` (ID8): `-(ctrl)` -> Matches `+target=FWD`
  - `BL_thi` (ID11): `-(ctrl)` -> Matches `-target=FWD`
- Maintained `FRONT_THIGH_OFFSET = 0.28` in `visualize_gaits.py` and `pug_rl_node.py`, which will now correctly shift both front legs into the forward stroke region.
