# Hardware Run v53
> **Archived run snapshot:** This page records one historical run or experiment; its settings and interpretation are not current operating instructions. Keep its measurements tied to the named artifacts, and consult the repository README plus the active source/configuration for current behavior.


| Field | Value |
|---|---|
| **Log file** | `pug_rl_20230302_210210.jsonl` |
| **Duration** | 54.0 s |
| **Steps** | 1299 |
| **Avg loop rate** | 24.1 Hz |
| **Battery start** | 12.10 V |
| **Recovery gate** | 7 events (steps 141, 404, 545, 743, 890, 1034, 1148) |

## v53 Changes vs v52

| Parameter | v52 | v53 |
|---|---|---|
| Rear hip cap | none | **±0.65 applied before HIP_DELTA_SCALE** |
| Rear trot calf boost | 1.65 × HW_CALF_SCALE | **1.30 × HW_CALF_SCALE** |

## Issues Observed

### 1. Still going in circles (PERSISTENT — requires retraining)

The rear-hip cap reduced saturation from 80% → 0% saturation at ±1.0, but the raw action **mean is still −0.737 (lb) and −0.723 (rb)** — the policy has a deeply trained bias.

| Leg | Mean raw action | Sat@-1.0 | Sat@+1.0 |
|---|---|---|---|
| lf | −0.379 | 47.5% | 10.6% |
| lb | **−0.737** | 0.0% | 0.0% |
| rf | +0.137 | 24.4% | 28.5% |
| rb | **−0.723** | 0.0% | 0.0% |

**Effective yaw rate from rear hip bias:**
- Effective delta per step: `0.65 × 0.20 = 0.13 rad`
- At 24 Hz, 1.25 Hz gait (19.2 steps/cycle): `0.13 × 19.2 × (180/π) ≈ 143°/cycle`
- **Robot yaws ~179°/s — completes a full circle in ~2 seconds**

**Root cause confirmed:** The simulation uses `W_YAW_DRIFT = -0.8` which penalises accumulated heading error, not the **rate** of spinning. In early training episodes the robot hasn't accumulated much yaw yet, so this term provides almost no gradient. The policy learns that saturating rear hips helps in the specific sim terrain geometry and never pays for it.

### 2. Back-right knee touching ground — IMPROVED

Calf boost reduction (1.65 → 1.30) reduced knee pressing frequency from 39.0% → **9.8%** of steps.
`rb_calf cmd_hw` max dropped from 0.634 → **0.513 rad**. Still happens; user confirms acceptable.

## Fix Applied (Retraining Required)

Two new reward terms added to [`pug_env.py`](file:///home/chaitanya/rospug-cpg-rl/pug_rl/pug_env.py):

### `W_YAW_RATE = -3.0` — Yaw rate penalty
```
r_yaw_rate = max(0, |gyro_z| - |cmd_yaw|)
```
Penalises unnecessary spinning every step, regardless of accumulated heading error.
At W=−3.0, gyro_z=1 rad/s → −4500 over 1500-step episode, outweighing W_FWD_VEL×2.5 (~3750).

### `W_HIP_ASYM = -0.5` — Hip action asymmetry penalty
```
r_hip_asym = |mean(lf_hip, lb_hip) - mean(rf_hip, rb_hip)|
```
Penalises the policy for maintaining persistent left-right hip bias.
At W=−0.5, mean imbalance of 1.6 (observed) → −0.4/step → −600 over episode.
