# v86 Hardware Run Log
> **Archived run snapshot:** This page records one historical run or experiment; its settings and interpretation are not current operating instructions. Keep its measurements tied to the named artifacts, and consult the repository README plus the active source/configuration for current behavior.


**Date:** 2026-09-28  
**File:** `pug_rl_20230302_210148.jsonl`  
**Steps:** 256 | **Duration:** 19.2 s  
**Outcome:** ⚠️ Significant improvement over v85 — thigh offset direction corrected. Trot diagonals are physically positive. Instability remains due to timing gaps.

---

## Observed Behaviour

The thigh offset direction fix from v85 is **confirmed working**:

| Servo | V85 Bias (wrong) | V86 Bias (fixed) |
|-------|-----------------|-----------------|
| FL (center=700) | **+16.5 PWM → BACKWARD** | **−16.8 PWM → FORWARD** ✅ |
| BL (center=700) | **+56.9 PWM → BACKWARD** | **−48.3 PWM → FORWARD** ✅ |
| FR (center=300) | +23.6 PWM → forward | +19.3 PWM → forward ✅ |
| BR (center=300) | −61.0 PWM → backward | −59.2 PWM → backward (expected for stance push) |

`thigh_offset_pwm` logged values (step 2):
- `FR: 363.6` → forward ✅
- `FL: 636.4` → forward ✅  
- `BR: 236.4` → backward (physically correct for back-leg stance push)
- `BL: 636.4` → forward ✅

---

## Gait Correlation Analysis: Correcting the Metric

Previous analyses used **ctrl signal correlation** as a trot metric. This was **incorrect** and misleading.

In the PMTG CPG, the `ts` (thigh sign) parameter is:
- `ts = +1` for RF, RB
- `ts = -1` for LF, LB

This means the ctrl signals for a trot diagonal pair (e.g., LF+RB) are **mathematically anti-correlated by construction**:
- `ctrl[LF] = ts * (amp * θ_LF) + offset = -(amp * θ)` (ts=−1)
- `ctrl[RB] = ts * (amp * θ_RB) + offset = +(amp * θ)` (ts=+1)

Since `θ_LF = θ_RB` in a trot (same diagonal phase), `ctrl[LF]` and `ctrl[RB]` will always have correlation ≈ **−1.0** regardless of whether the gait is correct or not. The negative ctrl correlation was therefore **never a valid bug indicator**.

**The correct metric is physical PWM forward-deviation correlation:**

| Pair | Forward Deviation Corr | Ideal |
|------|----------------------|-------|
| LF_fwd ↔ RB_fwd | **+0.283** | +1.0 |
| RF_fwd ↔ LB_fwd | **+0.701** | +1.0 |

Where "forward deviation" = distance from center in the forward direction (e.g., `700 − PWM[FL]`).

Both are now **positive**, meaning the diagonal pairs are moving forward together. The LF↔RB pair at 0.283 is weaker than ideal, indicating the diagonal coordination is still imperfect but physically the legs are moving in the right direction.

---

## Remaining Issues

### 1. Timing Gaps (Critical)
**22 timing gaps >50ms** were detected, including:
- Step 91: **333.7ms gap** — robot was essentially frozen for 1/3 second mid-run
- Step 181: **229.9ms gap**
- Multiple ~70–90ms gaps

At 50ms control rate (20 Hz), these gaps represent **2–7 missed control cycles**. The CPG phase accumulates through these gaps, causing sudden large joint jumps that destabilize the gait. This is likely the primary remaining source of instability (gyro_z mean=+2.1 rad/s, max=77.5 rad/s).

### 2. Physical Trot Symmetry: LF↔RB vs RF↔LB
The RF↔LB pair has a better score (0.701) than LF↔RB (0.283). This could be related to:
- The LF side having additional per-servo mechanical asymmetry 
- The offset and amplitude learned by the policy slightly favoring the RF↔LB pair

---

## Key Insight: `ts` Sign Convention

This run confirmed the v85 fix is correct. The core convention for the PMTG on hardware is:

| Joint | ts | In `_cpg_to_joints` | In `_action_to_pwm` | Center |
|-------|----|--------------------|--------------------|--------|
| LF/LB thigh | −1 | `ctrl = ts*(amp*θ) + offset` | `+(ctrl)*RAD+700` | 700 |
| RF/RB thigh | +1 | `ctrl = ts*(amp*θ) + offset` | `+(ctrl)*RAD+300` | 300 |

`thigh_offset` must be **outside** `ts*` because the policy outputs it in sim joint-space, where negative values for LF/LB already encode "forward lean" due to the mirrored URDF polarity.
