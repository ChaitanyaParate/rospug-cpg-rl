# Run v19
> **Archived run snapshot:** This page records one historical run or experiment; its settings and interpretation are not current operating instructions. Keep its measurements tied to the named artifacts, and consult the repository README plus the active source/configuration for current behavior.


## Observations
- Robot ran longer (1420 log lines vs 485 in v18) — CPG phase fix improved stability significantly.
- Robot still moves **backward**.

## Analysis

### Issue: FRONT_THIGH_OFFSET too small — thigh stance sweep crosses neutral (root cause of backward motion)

**Context:** In Isaac Lab, the joint position target is computed in two steps:
1. CPG formula: `ctrl = ts * (amp * theta + FRONT_THIGH_OFFSET)` where `FRONT_THIGH_OFFSET = 0.15`
2. Joint application: `target = ctrl + default_joint_pos` where `default_lf_thigh = -0.15 rad`

Net effective target in sim for LF thigh: `ts*(amp*theta + 0.15) + (-0.15)`. At touch-down (theta=+1.0):
- Effective sim target = `-1*(0.35 + 0.15) - 0.15 = -0.65 rad` (well behind neutral)
- All through stance: target stays negative (backward), providing consistent forward push.

**Hardware bug:** The hardware node never adds `default_joint_pos`. So with `FRONT_THIGH_OFFSET=0.15`, the hardware target at touch-down is only `-1*(0.35 + 0.15) = -0.50 rad`, which is 0.15 rad too shallow. This caused the FL thigh to straddle the neutral position during stance — the first half pushed forward (correct), the second half pushed backward (wrong), with near-zero net displacement.

**Evidence from v19 data:**
- TRUE STANCE (calf_theta < 0.54): FL_thi PWM traces a V-shape from 743 → 695 → 799 (spans both sides of neutral 700)
- The robot experiences forward push in first half of stance, then equal backward push in second half → net backward drift

### Fix Applied
- `FRONT_THIGH_OFFSET = 0.15 → 0.28` in `visualize_gaits.py` (ideal is 0.30, using 0.28 for 7 PWM safety margin from the FL_thi hard limit of 855)
- At touch-down (theta=+1): FL_thi PWM ≈ 848 (forward, high)
- At mid-stance (theta=-1): FL_thi PWM ≈ 688 (still forward but retracted)  
- Entire stance sweep is now in the forward-of-baseline region → consistent backward push on ground → forward locomotion ✓

### Other Positive Signs
- CPG phase observation fix (v18) improved stability: robot no longer falls at step 10-11 consistently.
- `saturation_frac` is near zero, delta_thigh values are reasonable (0.3–0.7 raw = 0.075–0.175 rad scaled).
