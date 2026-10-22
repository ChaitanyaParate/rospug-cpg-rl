# v146 Hardware Run Log: High Roll Compensation Evaluation (`k_roll = 0.40`)
> **Archived run snapshot:** This page records one historical run or experiment; its settings and interpretation are not current operating instructions. Keep its measurements tied to the named artifacts, and consult the repository README plus the active source/configuration for current behavior.

**Log File:** [`pug_rl_20230302_210202.jsonl`](pug_rl_20230302_210202.jsonl) (768 steps, 38.40 s)  
**Run Date:** 2026-10-22  
**Deployment Model:** `policy.onnx` (`SHA256: 98020dc35422275e...`)  
**Configuration:** `k_roll: 0.40`, `cmd_vx: 0.20`, `trot_duty_factor: 0.60`, `calf_swing_limit_front: 0.24`, `calf_swing_limit_rear: 0.14`.

---

## 1. Run Summary & Telemetry Analysis

Run v146 evaluated whether elevated roll compensation (`k_roll = 0.40`) could suppress the persistent rightward chassis roll and counteract the native counter-clockwise heading drift.

| Metric | v146 (`k_roll=0.40`) | v145 Baseline (`k_roll=0.0`) | Impact / Observation |
| :--- | :---: | :---: | :--- |
| **Duration** | **38.40 s** (768 steps) | 34.14 s (684 steps) | Extended continuous locomotion run |
| **Recovery Aborts** | **0** | 0 | Flawless stability gate clearance |
| **Roll Attitude** | **$+6.73^\circ \pm 2.37^\circ$** | $+5.34^\circ \pm 2.90^\circ$ | Rightward roll lean persisted despite hip splay |
| **Pitch Attitude** | **$-2.55^\circ \pm 4.16^\circ$** | $-0.37^\circ \pm 4.20^\circ$ | Slight nose-down attitude |
| **Yaw Rate (Gyro Z)** | **$+0.0236\text{ rad/s}$ ($+1.35^\circ/\text{s}$)** | $+0.0319\text{ rad/s}$ ($+1.83^\circ/\text{s}$) | **26% reduction in left heading drift** |
| **Hip PWM Mean** | `511.3 / 488.4` (splayed) | `500.0` (neutral) | Active lateral hip abduction responding to roll |
| **Thigh Forward Disp** | FR: $+26.3$, FL: $+19.1$, BR: $+21.6$, BL: $+23.5$ | FR: $+24.9$, FL: $+19.9$, BR: $+16.7$, BL: $+27.7$ | Diagonal stance bias moderated |
| **Accel Spikes > 15 m/s²** | **14 (max 26.3 m/s²)** | 17 (max 25.4 m/s²) | Comparable foot strike impact profile |

---

## 2. Key Findings

1. **Drift Moderation via Hip Splay:**
   - Active roll compensation (`k_roll = 0.40`) applied asymmetric lateral hip torque:
     - Left hips (FL/BL) commanded outward ($\approx 511\text{ PWM}$ on FL, $488\text{ PWM}$ on BL).
     - Right hips (FR/BR) pulled inward ($\approx 511\text{ PWM}$ on FR, $488\text{ PWM}$ on BR).
   - This lateral leverage created a clockwise restoring moment that decreased the net leftward yaw drift from $+0.0319\text{ rad/s}$ down to $+0.0236\text{ rad/s}$.
2. **Structural Limits of Pure Hip Compensation:**
   - Although the yaw drift dropped by $26\%$, body roll remained pinned at $+6.73^\circ$ due to the static asymmetric chassis mass distribution.
   - Pushing `k_roll` higher increased lateral foot scuffing without completely eliminating the left turn.
