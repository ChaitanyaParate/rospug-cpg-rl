# Hardware Run v52
> **Archived run snapshot:** This page records one historical run or experiment; its settings and interpretation are not current operating instructions. Keep its measurements tied to the named artifacts, and consult the repository README plus the active source/configuration for current behavior.


| Field | Value |
|---|---|
| **Log file** | `pug_rl_20230302_210239.jsonl` |
| **Duration** | 19.2 s |
| **Steps** | 451 |
| **Avg loop rate** | 23.6 Hz |
| **Model** | `policy.onnx` (model_4000 / run37) |
| **Command velocity** | vx = 0.2 m/s |
| **Battery start** | **12.00 V** ✅ (board.get_battery() fix working) |
| **Battery end** | 12.09 V |
| **Recovery gate triggered** | YES — 2 times (steps 129, 396) |

## v52 Changes vs v51

| Parameter | v51 | v52 |
|---|---|---|
| `HIP_DELTA_SCALE` | 0.28 | 0.20 |
| `THIGH_DELTA_SCALE` | 0.15 | 0.12 |
| `HW_THIGH_SCALE` | 0.90 | 0.95 |
| `HW_CALF_SCALE` | 0.70 | 0.78 |
| `dynamic_duty_factor` (trot) | 0.60–0.65 | 0.55–0.60 |

## Issues Observed

### 1. Still going in circles (NOT fixed)

The lb and rb hip actions are **still saturating at −1.0** despite the scale reduction:

| Leg | Sat@-1.0 | Mean action |
|---|---|---|
| lf | 48.3% | −0.340 |
| lb | **80.7%** | −0.885 |
| rf | 22.9% | +0.171 |
| rb | **82.4%** | −0.912 |

**Root cause:** The policy itself has a structural bias — it consistently demands maximum negative hip on both rear legs. `HIP_DELTA_SCALE` reduction makes the circles slightly tighter but cannot eliminate the bias. The fix requires a **hard rear-hip cap at ±0.65** applied before scaling (implemented in v53).

### 2. Back-right knee touching ground

`rb_calf cmd_hw` reached +0.634 rad (max). During swing phase, `CALF_SIGN['rb'] = +1` makes swing_magnitude positive, and the large `1.65 × HW_CALF_SCALE = 1.287 rad` rear calf amplitude drives `ctrl[11]` strongly positive. In `_action_to_pwm`, this subtracts from the BR linkage neutral angle, extending the knee into the ground.

**Fix (v53):** Reduced rear trot calf boost from `1.65` to `1.30` × HW_CALF_SCALE (= 1.014 rad max swing).

## v53 Fixes Applied

1. **Hard rear-hip cap ±0.65** on lb and rb before `HIP_DELTA_SCALE` multiplication (in run loop, both prev_action and new action paths)
2. **Rear trot calf boost: 1.65 → 1.30** to prevent rb knee extension into ground
