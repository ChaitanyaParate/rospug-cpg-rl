# Phase 3: Fast Curriculum
> **Archived run snapshot:** This page records one historical run or experiment; its settings and interpretation are not current operating instructions. Keep its measurements tied to the named artifacts, and consult the repository README plus the active source/configuration for current behavior.


**Goal:** Encourage higher forward speeds by widening the commanded velocity range and increasing the forward velocity bonus.
**Steps:** +1,000,000 (Total 3M)
**Best Eval Reward:** ~3,895

## What was done
- Widened `CMD_VX_RANGE` from `[-0.3, 0.4]` to `[-0.1, 0.6]` to expose the policy to higher target speeds.
- Increased `W_FWD_VEL` from `1.5` to `2.5` to strengthen the gradient for forward progress.
- Resumed training from `mixed_phase2_run1_continued/best_model.zip`.

## Outcome
The policy still maxed out at ~0.10 m/s average forward velocity. The rewards remained stable, but the policy was stuck in a "stable but slow" local optimum.
