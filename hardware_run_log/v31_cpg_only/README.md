# Run v31
> **Archived run snapshot:** This page records one historical run or experiment; its settings and interpretation are not current operating instructions. Keep its measurements tied to the named artifacts, and consult the repository README plus the active source/configuration for current behavior.


## Observations
- Calves (FR and BR) were not expanding. They were completely stuck in the folded position (PWM 438-500) during stance.

## Analysis
- The calf formula used `max(0.0, CALF_AMP * theta - calf_offset)`. During stance (negative `theta`), this clamped output strictly to `0.0` (PWM 500).
- The calves were artificially prevented from pushing down to support the chassis weight.

## Fixes Implemented
- Replaced the flawed `max(0.0, ...)` clamp with active stance-hold logic synced from `visualize_gaits.py`.
- Imported and applied `BACK_CALF_AMP` to ensure rear legs swing adequately for the four-bar linkage geometry.
