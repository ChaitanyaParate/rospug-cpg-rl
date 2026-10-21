# Run v15
> **Archived run snapshot:** This page records one historical run or experiment; its settings and interpretation are not current operating instructions. Keep its measurements tied to the named artifacts, and consult the repository README plus the active source/configuration for current behavior.


## Observations
- The front legs were STILL barely active and not swinging forward.

## Analysis
- With the v14 fix, `THIGH_AMP` was 0.20 rad. At stance (`theta = -1`), the formula `ctrl = -1 * (0.20 * (-1) + 0.15)` gives `+0.05 rad`. This is still pushing the thigh backwards from neutral during stance, instead of lifting it forward! The offset (0.15) was consuming 75% of the intended stance retraction.
- **Safety Clipping:** The code was using a generic symmetric clip of `±417 PWM` from center. However, the physical servos have highly asymmetric limits (e.g. FL_thigh physical range is `[230, 885]`, meaning it has a lot of forward range `+185 PWM` but limited backward range `+470 PWM`). The symmetric code clip was allowing commands to theoretically go to 1117 PWM, which would jam the servo gears against the physical hard stop.

## Fixes Implemented
1. **Thigh Swing Amplitude:** Increased `HW_THIGH_SCALE` to 1.4, providing a `THIGH_AMP` of `0.35 rad` (20°). This allows `0.35 - 0.15 = 0.20 rad` of net stance retraction, finally ensuring the front legs can swing forward past neutral and lift under load. This is safe as it uses about 45% of the physical forward thigh range.
2. **Asymmetric Servo Limits:** Replaced the generic `MAX_OFFSET` clipping with per-servo hard limits derived directly from the physical calibrator data (`PWM_LO` and `PWM_HI`), with an additional 30 PWM safety buffer (approx 7°) on each side.
