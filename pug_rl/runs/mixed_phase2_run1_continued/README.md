# Phase 2 Continued
> **Archived run snapshot:** This page records one historical run or experiment; its settings and interpretation are not current operating instructions. Keep its measurements tied to the named artifacts, and consult the repository README plus the active source/configuration for current behavior.


**Goal:** Give the Phase 2 baseline policy more time to converge on forward velocity tracking.
**Steps:** +1,000,000 (Total 2M)
**Best Eval Reward:** ~3,909

## What was done
- Resumed training directly from `mixed_phase2_run1/best_model.zip`.
- No parameters or reward weights were changed.

## Outcome
Slight improvement in overall reward (up to 3,909), but forward velocity remained stuck at ~0.10 m/s. It became clear that simply training for more steps was not enough to bridge the velocity gap.
