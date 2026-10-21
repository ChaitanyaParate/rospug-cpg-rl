# Run v21 (Cubic Polynomial Kinematics & HW Scale Fix)
> **Archived run snapshot:** This page records one historical run or experiment; its settings and interpretation are not current operating instructions. Keep its measurements tied to the named artifacts, and consult the repository README plus the active source/configuration for current behavior.


## Observations
- Despite having correct CPG phases, stable velocity observation, and scaled amplitudes, the calves were still producing weak or non-linear outputs due to the four-bar linkage mechanical advantage distortion.
- The `bench_hardware_limits.py` characterisation (`hw_characterisation.json`) revealed severe linkage non-linearity where moving 100 PWM at the limits produced double the rotation compared to the center.

## Analysis: Four-Bar Linkage Distortion
1. **Physical Constraint:** The four-bar linkage translates the linear rotation of the servo into a complex "S-curve" rotation at the calf output. Simple linear `RAD_TO_PWM` multipliers fail to accurately map requested radians to physical angles.
2. **Cubic Regression Solution:** By performing an Ordinary Least Squares (OLS) 3rd-degree polynomial regression on the physical calibration data, we derived mathematically continuous `Angle -> PWM` formulas (`A*x^3 + B*x^2 + C*x + D`) for each of the four legs, capturing the exact non-linear mechanics with < 2.3° error.

## Fixes Implemented
- Replaced all linear calf PWM multipliers in `_action_to_pwm` with per-leg cubic polynomials.
- Implemented `rad_to_calf_pwm` to correctly map the exact physical joint angles (in radians) into the inverse cubic formulas, providing true physical fidelity between the Isaac Lab policy and the physical robot.
