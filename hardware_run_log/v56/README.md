# Hardware Run v56
> **Archived run snapshot:** This page records one historical run or experiment; its settings and interpretation are not current operating instructions. Keep its measurements tied to the named artifacts, and consult the repository README plus the active source/configuration for current behavior.


| Field | Value |
|---|---|
| **Log file** | `pug_rl_20230302_210114.jsonl` |
| **Duration** | 43.2 s |
| **Steps** | 1021 total (903 normal, 118 recovery) |
| **Avg loop rate** | 23.7 Hz |
| **Battery start** | 11.92 V |
| **Model** | New retrained policy (`policy.onnx`) |
| **Recovery events** | 6 at steps: 141, 262, 487, 626, 747, 892 |

## v56 Changes vs v55
- Raised `_PWM_DESYNC_THRESH` from 120 → 150 counts (36°) and required 3 consecutive violations (was 2).
- Extended the `±0.65` hip action cap from rear hips only to **all 4 hips**.
- Added a per-step **hip action rate-limiter** (`MAX_HIP_DELTA=0.25/step`) to prevent step-to-step CPG jumps.

## ❌ Mitigations Working but Degradation Persists

| Metric | v55 | v56 |
|---|---|---|
| Recovery events | 7 in 50s | **6 in 43s** (same rate) |
| `pwm_delta > 100` | frequent | **6.9% of normal steps** (62/903) |
| `pwm_delta` max | >101 (desync) | **140** |
| Hip sat > 0.5 | frequent | **5.9% of steps** |
| Hip hits ±0.65 cap | N/A | lf=27%, rf=41%, lb=31%, rb=27% |

The deployment-side caps (rate-limiter and hard cap) are successfully restricting the physical output values. However, **the recovery gate is still firing via the servo desync check** because the policy's raw commanded intent remains deeply oscillatory and saturated.

Even with the per-step rate-limiter (`MAX_HIP_DELTA=0.25`), the policy commands `+1.0` and `-0.79` into the EMA filter, which steadily winds up the output. The physical servos fall behind the wind-up, generating `pwm_delta` peaks up to 140 counts (which still exceeds the new 150-count threshold when sustained over 3 steps due to the EMA lag effect).

## Root Cause: Policy Attractor

The oscillatory hip saturation pattern (`lf=+1.00, rf=+1.00, lb=-0.79, rb=-0.79`) has been learned by the policy as a stable attractor. 

Deployment-side fixes (clipping, rate-limiting) can only treat the symptom. They degrade the policy's expected state transitions without breaking it out of the attractor. The policy fights the rate-limiter by continuously holding the saturated output.

## Required Isaac Lab Fix (Run 43 queued)

The policy must be retrained to penalize this specific behavior. Two new reward terms were added to `rospug_env.py`:

1. **Hip-weighted Action L2 (`rew_scale_action_l2_hip = -0.25`):**
   Penalizes hip action magnitude (dims 4-7) 5× harder than thigh action magnitude (dims 0-3). 
   `hip=±1.0` costs `-1.0/step` (20% of velocity budget) — strong enough to deter saturation without dominating locomotion.

2. **Hip Action Rate Penalty (`rew_scale_action_rate_hip = -0.50`):**
   Directly penalizes the step-to-step hip delta squared `Σ(Δhip²)`. 
   `Δhip=0.5` costs `-0.125/step` (3% of velocity budget) — suppresses the rapid step-to-step transitions that generate servo tracking overflow.

Both terms are isolated to the hip joints; the thigh joints (which are not saturating or causing hardware issues) are spared heavy regularization.
