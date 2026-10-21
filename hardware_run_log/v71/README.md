# v71 Hardware Run Log
> **Archived run snapshot:** This page records one historical run or experiment; its settings and interpretation are not current operating instructions. Keep its measurements tied to the named artifacts, and consult the repository README plus the active source/configuration for current behavior.


> **Status: New step-count record (1523 steps). Shorter wall-clock duration than v70 due to higher Hz.**

## Run Summary

| | Value |
|---|---|
| **Log file** | `pug_rl_20230302_210313.jsonl` |
| **Duration** | **76.3s** |
| **Steps (total)** | **1523** (new record) |
| **Effective Hz** | **20.0 Hz** |
| **Battery start** | 12051 mV |
| **Recovery episodes** | 7 |
| **Recovery %** | 8.7% |
| **Mean inter-recovery interval** | 10.0s |
| **Mean \|roll\|** | 5.24° |
| **Mean \|pitch\|** | 5.89° |
| **Mean vx** | 0.051 m/s |
| **Sat frac** | 0.495 |
| **Step latency mean** | **20.2ms** (↓ from 30.9ms in v70) |

## vs v70 RUN2 (Previous Best)

| Metric | v70 | v71 | Winner |
|---|---|---|---|
| Wall-clock duration | **88.4s** | 76.3s | v70 |
| Steps | 1442 | **1523** | **v71** |
| Hz | 16.3 | **20.0** | **v71** |
| Mean \|roll\| | **4.26°** | 5.24° | v70 |
| Step latency | 30.9ms | **20.2ms** | **v71** |
| Hip symmetry | 0.034 | **0.029** | **v71** |
| Orientation degradation | ~flat | ⚠️ increasing | v70 |

> v70 RUN2 remains the **wall-clock record (88.4s)**. v71 holds the **step count record (1523)**.  
> v71's shorter duration is because it ran at 20 Hz (completing 1523 steps in 76s vs v70's 1442 steps in 88s).

## Key Findings

- ✅ Latency improved significantly (20.2ms vs 30.9ms)
- ✅ Hip asymmetry lower — robot walks straighter
- ✅ Late-run recovery interval shortening eliminated
- ⚠️ Roll/pitch/gyro degrade monotonically Q1→Q4 (+1.38°/+1.17°/+7.6 rad/s)
- ⚠️ Servo #10 (BL_hip) persistent weak link: max span 87 vs 139 (FR_hip)
- ⚠️ First recovery at only 6.5s (anomalously short)

## Full Analysis

→ **[v71_log_analysis.md](v71_log_analysis.md)** — full deep-dive with halves/quarters, before/after recovery, servo health, degradation assessment
