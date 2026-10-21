# v72 Hardware Run Log
> **Archived run snapshot:** This page records one historical run or experiment; its settings and interpretation are not current operating instructions. Keep its measurements tied to the named artifacts, and consult the repository README plus the active source/configuration for current behavior.


> **Status: Shorter than v71 (52.1s vs 76.3s). ctrl_hz=16 did not reduce effective Hz.**

## Run Summary

| | Value |
|---|---|
| **Log file** | `pug_rl_20230302_210126.jsonl` |
| **Model** | Same policy.onnx as v71 |
| **Duration** | **52.1s** (−24s vs v71) |
| **Steps (total)** | **1090** (−433 vs v71) |
| **Effective Hz** | **20.9 Hz** (ctrl_hz=16 not applied!) |
| **Battery start** | 11923 mV (↓128mV vs v71) |
| **Recovery episodes** | 5 |
| **H1 inter-rec** | 11.3s → **H2: 7.7s** (−32% ⚠️) |
| **Mean \|roll\|** | 6.31° (↑1.07° vs v71) |
| **Mean gyro** | 28.57 rad/s (↑3.07 vs v71) |
| **Max wall gap** | **324ms** (best yet — ↓430ms vs v71) |
| **\|net_yaw\|** | **0.0159** (best yet) |
| **FR/BL hip asymmetry** | **12 units** (↓40 vs v71's 52) |

## vs v71

| Metric | v71 | v72 | Winner |
|---|---|---|---|
| Duration | **76.3s** | 52.1s | **v71** |
| Steps | **1523** | 1090 | **v71** |
| Roll stability | **5.24°** | 6.31° | **v71** |
| H2 degradation (inter-rec) | **−0.2s** | −3.6s | **v71** |
| Max wall gap | 754ms | **324ms** | **v72** |
| Hip diagonal balance | 52 units | **12 units** | **v72** |
| Yaw straightness | 0.029 | **0.016** | **v72** |

## Root Cause of Shorter Run

1. 🔴 **ctrl_hz=16 not applied** — effective Hz still 20.9 (same as v71)
2. 🔴 **Battery 128mV lower** — less servo torque, faster instability growth
3. ⚠️ **Post-first-recovery gyro rises +3.75** (v71 dropped −0.95)
4. ⚠️ **Each fall progressively harder**: pre-rec gyro 50→60→61 rad/s

## Before Next Run

1. Charge battery to >12.0V
2. Verify: `rosparam get /pug_rl/ctrl_hz` must read **16**
3. Confirm `startup_ramp_steps=32`, `prepos_steps=16`

## Full Analysis

→ **[v72_log_analysis.md](v72_log_analysis.md)**
