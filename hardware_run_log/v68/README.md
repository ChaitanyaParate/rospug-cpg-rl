# v68 — New Model Hardware Run (Run 44.3, fresh scratch policy)
> **Archived run snapshot:** This page records one historical run or experiment; its settings and interpretation are not current operating instructions. Keep its measurements tied to the named artifacts, and consult the repository README plus the active source/configuration for current behavior.


**Date:** 2026-09-21  
**Policy:** Run 44.3 fresh-from-scratch checkpoint (new model, `resume_start_iter=0`)  
**Log:** `pug_rl_20230302_210147.jsonl`

---

## Run Summary

| Metric | Value |
|---|---|
| Total steps | 1044 (954 RL + 90 recovery) |
| Duration | 44.3 s |
| Mean ctrl Hz | 23.5 Hz |
| Battery start | 11.61 V |
| Recovery rate | 8.6% (↓ from v67 14.4%) |
| vx tracking | ~88% (0.176 m/s at cmd=0.20) |
| Net yaw torque (hip L−R) | −0.041 (near-zero, no circling exploit!) |
| Hip saturation | 0% (all 4 hips well within limits) |

> **User observation:** "Good leg movement, but still Yaw is very high."

---

## Root Causes

### ✅ Positives
- **No hip circling exploit** — net_yaw_torque dropped from +0.061 (v62) to −0.041 (v68). Hip means: lf=+0.088, lb=−0.036, rf=+0.082, rb=+0.011. Near-zero, symmetric.
- **Recovery rate improved** — from 14.4% (v49) to 8.6%.
- **GPO beta_t confirmed correct** — starts at ~0.11, not jumping to 1.0.

### 🔴 Issue 1 — Massive Calf Saturation (Primary Yaw Driver)

| Dim | Saturation (|raw|≥0.40) |
|---|---|
| calf_rf (dim 10) | **97.7%** |
| calf_lb (dim 9) | **91.7%** |
| calf_rb (dim 11) | 78.8% |
| calf_lf (dim 8) | 73.8% |

The policy logits for all 4 calf dims are hitting the ±1.0 ONNX clip boundary almost every step. With `PMTG_CALF_AMP_MAX = 0.80 rad`, `sigmoid(1.0) = 0.731`, so the actual delivered calf_amp is `0.40 + 0.40 × 0.731 = 0.693 rad`. This is near the max and creates aggressive stance phases. The rapid calf movement drives bus chatter → IMU spikes → high `gyro_z` (mean +2.87 rad/s, p95 = 72 rad/s).

**Fix applied:** `PMTG_CALF_AMP_MAX_FRONT/REAR: 0.80 → 0.65 rad` in `pug_rl_node.py`. This soft-clamps the delivered calf amplitude to 0.583 rad at saturation (`0.40 + 0.25 × 0.731`), leaving more headroom for the policy to modulate calf motion.

### 🔴 Issue 2 — Yaw from Roll/Pitch Falls (Not Bus Chatter)

The 90 recovery steps contain `|roll| > 35°` or `|pitch| > 40°` — **genuine dynamic tilts**, not false-positive bus-chatter gyro spikes. The gyro threshold is correctly set to 200 rad/s. The recovery gate is firing because the aggressive calf motion (issue 1) destabilizes the robot at stance transitions.

Root cause chain: **calf saturates → aggressive foot-strike → body pitches/rolls → recovery gate fires → high gyro during recovery → user observes "high yaw".**

### ⚠️ Issue 3 — Saturation Metric Was Misleading

`saturation_frac` was computed on the EMA-smoothed action at threshold 0.99. EMA blends the logit down, masking genuine saturation. Fixed to use raw ONNX output at threshold 0.95.

---

## Diagonal Symmetry

| Pair | Mean |
|---|---|
| \|LF_thigh − RB_thigh\| | 0.0566 rad (3.2°) |
| \|LB_thigh − RF_thigh\| | 0.0378 rad (2.2°) |
| **Diag asym (mean)** | **0.0472 rad (2.7°)** |

Thigh asymmetry is present but not catastrophic. Compare to v60 (best run, 0.0034 rad). The new policy is less converged.

---

## Fixes Applied After v68

1. **`pug_rl_node.py` — Calf ceiling reduced:** `PMTG_CALF_AMP_MAX_FRONT/REAR: 0.80 → 0.65 rad`
2. **`pug_rl_node.py` — Saturation metric fixed:** `saturation_frac` now uses `raw_action >= 0.95` (raw ONNX output before EMA)

---

## Next Run (v69)

Expected improvements with the calf ceiling fix:
- Calf saturation: 97.7% → <30% (calf_rf no longer pinned at logit ceiling)
- Stance phase less aggressive → fewer destabilizing foot-strikes → lower recovery rate
- Yaw drift should reduce as a secondary effect
