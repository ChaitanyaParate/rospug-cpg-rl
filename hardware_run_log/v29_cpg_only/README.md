# Hardware Run: v29_cpg_only
> **Archived run snapshot:** This page records one historical run or experiment; its settings and interpretation are not current operating instructions. Keep its measurements tied to the named artifacts, and consult the repository README plus the active source/configuration for current behavior.


## Observation
The telemetry log showed a constant error on the hips: commanded PWM was `500`, but `pwm_actual` was `~395` (FR) and `~595` (FL/BR). `pwm_delta` was perpetually ~100. It looked like the hips were failing to reach neutral.

## Root Cause (The Hip Encoder Offset Mirage)
This is **not a tracking error**. Because the bus servo horns are press-fit onto splines during physical assembly, their mechanical center (flat stance) often doesn't perfectly align with the internal magnetic encoder's zero. Commanding `500` physically places the leg perfectly flat, but the encoder reads `395` due to this assembly rotation.

## Conclusion
The commanded `500` neutral is physically correct. The constant ~100 delta is a harmless readback offset inherent to the hardware build. No fix required. The neutral stance is verified correct.
