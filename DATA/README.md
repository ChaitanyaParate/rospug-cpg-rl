# DATA — ROSPug CPG-RL Paper Dataset Index

> Organised: 2026-09-09
> All data here is traceable to a specific source file and git commit.
> **Symlinked files** (model checkpoints, TFEvents) point into ~/rospug/logs/ — do not move that directory.

---

## Directory Structure

```
DATA/
├── README.md                              ← This file (index)
├── MISSING_DATA.md                        ← Gap log (what has not been collected yet)
│
├── 01_actuator_characterisation/          § Servo bandwidth, step response, backlash (unloaded)
├── 02_fourbar_linkage/                    § Four-bar PWM→angle curves + hysteresis (all 4 legs)
├── 03_hardware_runs/                      § Post-fix 8-dim RL deployment telemetry
│   ├── v49_first_rl_walk/                    Run 36 model_3500 — 55.1s, 24.4 Hz, 83% vx tracking
│   └── v50_mitigation_test/                  Run 36 model_3500 — 47.4s, 24.1 Hz, mitigation test
├── 04_open_loop_runs/                     § CPG-only hardware runs (no RL policy)
│   ├── v44_stable_trot_walk/                 First stable trot (1158 steps) + walk (1044 steps)
│   └── v45_duty_factor_aligned/              Duty factor fix verification (no flight phase)
├── 05_training_runs/                      § Isaac Lab training runs (params + symlinks)
│   ├── run36_anti_spin/                      2026-09-03, rew_scale_yaw_drift=-30, DR_STAGE=0
│   └── run37_model4000/                      2026-09-08, DR Stage 2, currently deployed
├── 06_obs_normaliser/                     § Observation normaliser (mean/var, 52-dim, model_4000)
├── 07_tensorboard_exports/                § TensorBoard scalars as CSV (1482 + 1014 rows)
│   ├── run36_anti_spin/
│   └── run37_model4000/
└── 08_legacy_sb3_evals/                   § MuJoCo/SB3 evaluation curves (.npz) — archived
```

---

## §01 — Actuator Characterisation

**Source:** src/pug_bringup/scripts/hw_characterisation.json

| File | Description |
|---|---|
| hw_characterisation_all_tests.json | All 20 hardware characterisation tests |

### Test Index

| Key | Test | Key Result |
|---|---|---|
| test6_bode_hip/thigh/calf | Bode sweep | -3 dB = 5.5 Hz (UNLOADED) |
| test7_step_hip/thigh/calf | Step response | Rise 78–120 ms, settle 222–237 ms |
| test8_rtt | RTT | mean=21ms, p5–p95=17–31ms |
| test9_backlash_hip/thigh | Internal servo backlash | 0.00021 rad |
| test9_backlash_calf | Internal servo backlash | 0.00168 rad |
| test9_backlash_linkage | ⚠️ STUB — value=0 | Real data is in §02 |
| test10_imu | IMU static noise | Y-accel bias +0.589 m/s², gyro noise |
| test12_electrical | Voltage sag | 50–170 mV under 12-servo hold |
| test13_fourbar | Four-bar → see §02 | |
| test15_friction | Static/dynamic friction | |

> ⚠️ ALL bandwidth figures are UNLOADED. Loaded bandwidth (12-servo bus active) not yet measured.

---

## §02 — Four-Bar Linkage

**Source:** src/pug_bringup/scripts/hw_characterisation_angles.json

| File | Description |
|---|---|
| fourbar_pwm_angle_curves_all4legs.json | PWM→angle ascending+descending, hysteresis_deg, cubic poly coefficients for FL/FR/BL/BR |

- Global MAE of cubic correction: **0.90°** (regression fit residual only)
- Hysteresis: **3–5°** at linkage output (the physical floor for correction accuracy)
- ⚠️ test9_backlash_linkage in hw_characterisation.json is a stub (=0). True linkage play lives here.
- ❌ Open-loop tracking experiment (linear vs. cubic before/after) NOT YET DONE.

---

## §03 — Hardware RL Runs

### v49_first_rl_walk — Run 36, model_3500

| Metric | Value |
|---|---|
| File | telemetry_1150steps_55s.jsonl |
| Steps | 1,343 (1,150 RL + 193 recovery) |
| Duration | 55.1 s |
| Actual control rate | 24.4 Hz |
| Mean vel_est_x | +0.166 m/s (target 0.20 → 83%) |
| Recovery steps | 193 / 14.4% — bus-chatter gyro spike, NOT real falls |
| pwm_actual coverage | 85.6% |
| Policy commit | dbabc6d (rospug-cpg-rl) |

### v50_mitigation_test — Run 36, model_3500/4000

| Metric | Value |
|---|---|
| File | telemetry_994steps_47s.jsonl |
| Steps | 1,142 (994 RL + 148 recovery) |
| Duration | 47.4 s |
| Actual control rate | 24.1 Hz |
| Mean vel_est_x | +0.165 m/s |
| Recovery steps | 148 / 13.0% — same bus-chatter artifact |

---

## §04 — Open-Loop CPG Runs

### v44_stable_trot_walk
- trot_1158steps_48s.jsonl — first stable hardware trot
- walk_1044steps_43s.jsonl — first stable hardware walk
- Left drift observed (open-loop artefact, RL corrects this)
- Both logs used for ActuatorNet training dataset

### v45_duty_factor_aligned
- trot_duty_corrected.jsonl — duty_factor 0.60–0.65 (≥2 feet grounded at all times)
- walk_duty_corrected.jsonl — duty_factor 0.70–0.75
- Verified flight phase eliminated, kinematic alignment with Isaac Lab confirmed

---

## §05 — Training Runs (Isaac Lab)

### run36_anti_spin — 2026-09-03_15-24-57
- agent_config.yaml, env_config.yaml — full PPO + env config
- model_3500_deployed.pt — symlink to deployed checkpoint
- tensorboard.tfevents — symlink to raw events
- provenance.txt — git commits for both repos
- Key: rew_scale_yaw_drift=-30.0, DR_STAGE=0, 8-dim pure Trot

### run37_model4000 — 2026-09-08_10-50-53
- agent_config.yaml, env_config.yaml
- model_4000_deployed.pt — symlink to currently deployed checkpoint
- tensorboard.tfevents — symlink
- provenance.txt

---

## §06 — Observation Normaliser

| File | Description |
|---|---|
| obs_stats_model4000_52dim.npz | Binary numpy (mean + var, 52 dims) |
| obs_stats_model4000_52dim.json | Human-readable JSON dump |

- Dims 1 and 2 (vy, yaw_rate): var=0.0 — zero-variance from constant-zero training
- Formula: obs_norm = clip((obs - mean) / sqrt(var + 1e-8), -10, +10)

---

## §07 — TensorBoard Exports (CSV)

| File | Rows | Columns |
|---|---|---|
| run36_anti_spin_scalars.csv | 1,482 | 14 |
| run37_model4000_scalars.csv | 1,014 | 14 |

Scalar tags: Train/mean_reward, Train/mean_episode_length, Loss/entropy, Loss/surrogate,
Loss/value, Loss/learning_rate, Policy/mean_std, Perf/total_fps,
Perf/collection_time, Perf/learning_time (+ /time variants)

> ⚠️ Per-reward-term breakdown (rew/velocity, rew/yaw_drift, etc.) NOT exported.
> RSL-RL only logs aggregate reward. Need to add component logging to env.

---

## §08 — Legacy SB3 Evaluations (MuJoCo, ARCHIVED)

| File | Phase | Best Eval Reward |
|---|---|---|
| mixed_phase2_run1_evaluations.npz | Phase 2 | ~3,702 |
| mixed_phase2_run1_continued_evaluations.npz | Phase 2 resume | ~3,909 |
| mixed_phase3_fast_evaluations.npz | Phase 3 | ~3,895 |
| mixed_phase4_speed_evaluations.npz | Phase 4 | 3,889 ± 321 |
| mixed_phase5_cpg_v2_evaluations.npz | Phase 5v2 | 4,059 ± 95 (best MuJoCo) |
| mixed_phase6_hw_sync_evaluations.npz | Phase 6 | ~2,182 |
| mixed_phase7_highspeed_evaluations.npz | Phase 7 | ~1,800 |
| mixed_phase8_gentle_highspeed_evaluations.npz | Phase 8 | ~2,182 |
| lstm_phase1_foundation_evaluations.npz | LSTM Ph1 | ~1,080 |

> These are from the ARCHIVED MuJoCo/SB3 stack (9-dim action space, different architecture).
> Use for historical training curve plots ONLY — not comparable to current Isaac Lab runs.
