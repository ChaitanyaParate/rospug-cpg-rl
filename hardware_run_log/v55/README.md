# Hardware Run v55
> **Archived run snapshot:** This page records one historical run or experiment; its settings and interpretation are not current operating instructions. Keep its measurements tied to the named artifacts, and consult the repository README plus the active source/configuration for current behavior.


| Field | Value |
|---|---|
| **Log file** | `pug_rl_20230302_210130.jsonl` |
| **Duration** | 50.0 s |
| **Steps** | 1213 total (1080 normal, 133 recovery) |
| **Avg loop rate** | 24.2 Hz |
| **Battery start** | 12.10 V |
| **Model** | New retrained policy (`policy.onnx`) |
| **Recovery events** | 7 at steps: 129, 287, 431, 553, 795, 917, 1051 |

## v55 Changes vs v54
- Added 3-sample per-axis gyro **median filter** (`_ingest_gyro()`) in `pug_rl_node.py`
- Filter applies at ingestion point — policy obs AND recovery gate both see filtered value

## ✅ Improvements vs v54 (Filter Partially Working)

| Metric | v54 | v55 |
|---|---|---|
| gyro_mag > 100: recovery-triggering | many (9 events / 68s) | **2.8% of normal steps** |
| gyro_mag > 200: outright trigger | frequent | **0% of normal steps** (max 185!) |
| Recovery events | 9 in 68s | **7 in 50s** (~same rate, see below) |
| Hip L/R asymmetry \|mean\| | 0.025 | **0.064** (still good vs v51-v53's 0.93) |

The median filter successfully prevents `gyro_mag > 200` (the explicit threshold). However, recovery is **still triggering regularly**.

## ❌ Root Cause: Recovery Triggered by `servo_desync_triggered`, NOT `gyro_mag`

The key finding from the pre-recovery window analysis — the gyro looks completely clean at recovery time:

```
st= 128 | gz=+10.7  gmag= 96.8  | max_pwm_d= 85   ← escalating
st= 129 | gz= -0.7  gmag=  1.0  | max_pwm_d=  0   ← RECOVERY (gyro is CLEAN!)
```

**The gyro is `gmag=1.0` at recovery time** — well below any threshold. This means `gyro_mag > recover_gyro_thresh (200)` is NOT the trigger. The recovery is being triggered by the **servo desync check** (`_servo_desync_count[sid] >= 2`).

### Evidence from every recovery event

| Recovery | Steps before | Servo stuck? | gyro_mag at trigger |
|---|---|---|---|
| Step 129 | max_pwm_d reaches 85 at step 128 | No `>100` but escalating | 1.0 ✅ |
| Step 287 | max_pwm_d=98 at step 286 | None >100 | 2.0 ✅ |
| Step 431 | max_pwm_d=61 consistently | None | 1.8 ✅ |
| Step 553 | max_pwm_d=78 at step 552 | None | 1.1 ✅ |
| **Step 795** | max_pwm_d=**101** steps 790-794 | **servo 8, servo 12** | 0.4 ✅ |
| Step 917 | max_pwm_d=88 consistently | None | 1.3 ✅ |
| Step 1051 | max_pwm_d=87 consistently | None | 1.6 ✅ |

**Step 795 is the smoking gun:** servos 8 and 12 have `|pwm_delta| = 101` for 4+ consecutive steps. This is the exact `_PWM_DESYNC_THRESH` value. The desync counter hits 2 → triggers recovery.

The other 6 events: `max_pwm_d` stays below 101 but creeps up to 85-98. The policy itself oscillates (lf_hip +1.00, lb_hip -0.79, rf_hip +1.00, rb_hip -0.79 pattern visible in the last 2 steps before each recovery), causing large rapid CPG commands → large servo tracking errors → desync counter increment.

## Pattern: Policy Enters Oscillatory High-Saturation Mode Before Each Recovery

Every recovery event is preceded by 3-5 steps of `sat ≥ 0.50` with alternating hip pattern (e.g. `lf=+1.00, rf=+1.00, lb=-0.79, rb=-0.79`). This specific action pattern maximally extends front-left and front-right legs while maximally retracting both rear hips. The CPG swing command is large, the tracking error grows, and the desync counter fires.

This is the **same L/R asymmetry exploit** as v51-v53 but in a different form: instead of both rear hips going negative, now `lf_hip` and `rf_hip` both go to +1.00 simultaneously (left-side full positive, right-side full negative pattern). The `rew_hip_asym` penalty in Isaac Lab targets `|mean(lf,lb) - mean(rf,rb)|`, but this pattern gives `|mean(+1,-0.79) - mean(+1,-0.79)| = 0` — it's L/R balanced but still saturating.

## Required Fixes

### F1 (Immediate): Raise `_PWM_DESYNC_THRESH` or increase debounce count
Current: `_PWM_DESYNC_THRESH = 100 PWM counts`, `desync_count >= 2`. 
Normal backlash (v54: 22 counts mean, 119 max) overlaps with the threshold. 
**Proposed:** Raise to 130 counts (=31°), require 3+ consecutive steps.

### F2 (Retraining): Add per-leg saturation penalty to Isaac Lab
`rew_scale_action_l2` currently penalizes total L2 norm. Add explicit per-leg
simultaneous saturation penalty to discourage the `[+1, -1, +1, -1]` hip pattern
that causes maximum servo stress without forward motion benefit.

### F3 (Already applied but verify): GYRO_CLIP + median filter
Working correctly — gyro_mag never exceeds 200. The recovery gate gyro path is fixed.
