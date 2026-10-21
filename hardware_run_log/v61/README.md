# Hardware Run v61
> **Archived run snapshot:** This page records one historical run or experiment; its settings and interpretation are not current operating instructions. Keep its measurements tied to the named artifacts, and consult the repository README plus the active source/configuration for current behavior.


**Date:** 2026-09-15
**Policy:** PMTG 16-dim absolute amplitudes (Iteration 3000 fine-tune)
**Log File:** `pug_rl_20230302_210836.jsonl`

## Summary
This run tested the same 16-dim PMTG architecture as v60. While the run was stable initially, it exhibited **progressive gait degradation over time**, leading to a shorter total run duration (23.5s compared to v60's 35.7s). 

## Telemetry Analysis
A detailed analysis of the action logs revealed the root cause of the degradation:

*   **Duration:** 23.5s (705 steps)
*   **Thigh/Hip Symmetry:** Excellent. Thigh asymmetry was ~0.008 rad and hip asymmetry was ~0.012 rad.
*   **Calf Asymmetry (The Root Cause):** The policy learned a highly asymmetric calf behavior. 
    *   Left-Back (LB) calf commanded healthy mid-range amplitudes (~0.56 rad).
    *   Right-Front (RF) calf was stuck at its absolute minimum bound (0.507 rad) for **25% to 50% of the entire run**.

### Progressive Degradation Mechanism
Because the RF calf was pinned at its minimum limit, the RF foot was barely lifting off the ground and was dragging. 
1. The robot starts relatively stable.
2. As the RF foot drags, the 16-dim `prev_action` observation buffer fills up with this highly asymmetric history.
3. The policy reinforces the asymmetric action based on the biased history, causing the lean and drag to worsen over a 15-20 second window until the robot falls.

### Reward Function Bug Identified
The analysis of this log revealed a critical bug in the training environment (`rospug_env.py`). The diagonal asymmetry penalty (`rew_action_diag_asym`) was only punishing asymmetric thigh and hip movements, but **explicitly ignored the calf**. This allowed the policy to learn the dragging RF foot without incurring any penalties during training.

## Action Items
*   **Fix Applied:** Added `calf_diag_diff` to the `rew_action_diag_asym` penalty in the RL environment to force diagonal feet to lift off by the exact same amount.
*   **Next Steps:** Retrain the policy from scratch (Iteration 0) with the new, fully-symmetric penalty.
