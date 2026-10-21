# Phase 4: Reward Kernel Tuning
> **Archived run snapshot:** This page records one historical run or experiment; its settings and interpretation are not current operating instructions. Keep its measurements tied to the named artifacts, and consult the repository README plus the active source/configuration for current behavior.


**Goal:** Break the "stable but slow" local optimum by drastically sharpening the velocity tracking penalty and softening secondary stability penalties.
**Steps:** +1,000,000 (Total 4M)
**Best Eval Reward:** 3,889 ± 321 (at step 1.54M)

## What was done
- Sharpened the tracking kernel `σ` from `0.25` to `0.08`.
- Clamped the forward velocity bonus `r_fwd` to non-negative values to prevent contradictory signals from backward steps.
- Softened `W_YAW_DRIFT` (-1.5 → -0.8) and `W_LATERAL_DRIFT` (-3.0 → -1.5) to give the policy headroom to trade stability for speed.
- Resumed from `mixed_phase3_fast`.

## Outcome
- **The policy collapsed at ~2.15M steps.** The jump to `σ=0.08` created a reward cliff that caused policy divergence, exacerbated by outdated `VecNormalize` statistics from Phase 3 (which SB3 kept freshly instantiating due to a bug).
- The `best_model.zip` saved at step 1.54M (before the collapse) achieved an eval reward of ~3,889 and is the best working model of the run.
- Realized the true velocity bottleneck was physical: the CPG stride frequency (1 Hz for Trot) capped the maximum physical speed to ~0.10 m/s.
- `σ` was safely reverted to `0.15` in the codebase for future runs.
