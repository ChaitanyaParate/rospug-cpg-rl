# Hardware Run v60 — First Successful PMTG Locomotion
> **Archived run snapshot:** This page records one historical run or experiment; its settings and interpretation are not current operating instructions. Keep its measurements tied to the named artifacts, and consult the repository README plus the active source/configuration for current behavior.


## Summary

| Field | Value |
|---|---|
| **Log File** | `pug_rl_20230302_210115.jsonl` |
| **Duration** | 35.7s (1,071 steps @ 30 Hz) |
| **Battery Start / End** | 11.40 V / 11.48 V |
| **Recovery Events** | 5 recovery starts (steps 181, 327, 524, 741, 935) |
| **Result** | ✅ **Best run to date — robot locomotes for full run duration with PMTG policy** |

This is the first run using the new **16-dim PMTG (Policy Modulates Trajectory Generator)** architecture. The action log now shows `thigh_amp`, `hip_signed`, and `calf_amp` per leg instead of the old residual `delta_thigh` / `delta_hip` fields.

---

## Telemetry Analysis (Steps > 90, post-warmup, n=873)

### Action Space (PMTG Decoded Amplitudes)

| Dimension | LF | LB | RF | RB |
|---|---|---|---|---|
| `thigh_amp` mean (rad) | 0.157 | 0.190 | 0.193 | 0.159 |
| `thigh_amp` std  (rad) | 0.026 | 0.040 | 0.039 | 0.030 |
| `hip_signed` mean (rad) | −0.027 | +0.070 | +0.077 | −0.044 |
| `hip_signed` std  (rad) | 0.067 | 0.089 | 0.088 | 0.082 |
| `calf_amp` mean (rad) | 0.630 | 0.556 | 0.606 | 0.581 |

- **Thigh amplitudes are well within bounds** `[0.06, 0.35]` rad — no saturation.
- **Hip amplitudes are small** (`|mean| < 0.08` rad) and not saturating `±0.20` cap.
- **Saturation fraction**: mean 31.5%, max 68.8% — healthy; the policy is not stuck at limits.

### Diagonal Trot Symmetry

| Diagonal Pair | Thigh Asymmetry | Hip Asymmetry |
|---|---|---|
| LF ↔ RB | **0.0034 rad** | 0.0540 rad |
| LB ↔ RF | **0.0051 rad** | 0.0211 rad |

Thigh diagonal symmetry is excellent (< 0.006 rad). Hip symmetry is adequate but shows some learned per-leg bias — this is expected as the policy learns to compensate for hardware mechanical differences without hardcoded constants.

### IMU

| Metric | Value |
|---|---|
| roll_deg  mean ± std | −1.33 ± 7.74 |
| pitch_deg mean ± std | −3.31 ± 8.27 |
| gyro_z mean ± std | +1.59 ± 24.49 |

- High gyro_z std indicates the robot does rotate during recovery events, as expected.
- The `roll_deg` mean of −1.33° and `pitch_deg` mean of −3.31° are within acceptable range.

### PWM Servo Tracking Quality

| Servo | Joint | Mean Span (counts) | Max Span |
|---|---|---|---|
| S6 | lf_thigh | 117.0 | 138 |
| S9 | lf_hip | 114.7 | 132 |
| S3 | lf_calf | 114.2 | 138 |
| S2 | lb_thigh | 90.6 | 103 |
| S11 | rf_thigh | 90.7 | 102 |
| S1 | rf_hip | 101.9 | 125 |
| S10 | rb_hip | 85.0 | 100 |
| S4 | rb_calf | 81.8 | 112 |
| S12 | lb_calf | 100.9 | 121 |
| S7 | rb_thigh | 76.3 | 111 |
| S5 | lb_hip | 57.5 | 69 |
| S8 | rf_calf | 59.2 | 68 |

Left-side servos (lf_thigh S6, lf_hip S9, lf_calf S3) show the highest PWM spans (~110–117 counts), consistent with the left legs doing more mechanical work during the gait. The RF calf (S8) remains the lowest-span servo at 59 counts mean.

---

## What Changed vs v57–v59

| | v57–v59 (Residual, 8-dim) | v60 (PMTG, 16-dim) |
|---|---|---|
| **Action space** | `delta_thigh[4]`, `delta_hip[4]` offsets | `thigh_amp[4]`, `hip_signed[4]`, `calf_amp[4]` absolute |
| **Calf control** | Hardcoded `CALF_AMP × back_calf_amp_mult (2.0625×)` | Policy-learned per-leg `calf_amp[4]` |
| **Saturation** | Policy drove thigh/hip to ±1.0 constantly | Amplitudes bounded by sigmoid/tanh; natural soft clamping |
| **Circling** | Yes — policy asymmetry drove yaw drift | Not observed in this run |
| **Hip hardcaps** | `HIP_CAP`, `MAX_HIP_DELTA` | Removed; tanh bounds to ±0.20 rad |
| **Run duration** | ~30–43s with frequent recovery | 35.7s with only 5 recovery starts |

---

## Issues and Next Steps

1. **Hip asymmetry** (`|LF−RB| hip = 0.054 rad`): The hip signed outputs show the policy has learned a non-zero bias between LF (−0.027) and RB (−0.044) and between LB (+0.070) and RF (+0.077). This is a remnant of the policy compensating for hardware mechanical differences (slightly different servo neutrals or link lengths). The `rew_scale_action_diag_asym` reward should help reduce this with more training.

2. **Left-side PWM spans are higher** than right side (lf_thigh=117 vs rf_thigh=91). This may indicate the left legs are doing more work to maintain balance, possibly due to remaining mechanical asymmetry or the per-leg calf polynomial calibration.

3. **Recovery events**: 5 recovery starts in 35.7s (one every ~7s). This is acceptable for a first PMTG run with only 2000 training iterations, but further training should reduce this.

4. **Next step**: Let the training continue (currently at `DR_STAGE=2`, `resume_start_iter=2000`). Monitor `rew_action_diag_asym` convergence in TensorBoard. Run v61 once the policy reaches iteration 5000+.

Hardware run log: [`hardware_run_log/v60/pug_rl_20230302_210115.jsonl`](pug_rl_20230302_210115.jsonl)
