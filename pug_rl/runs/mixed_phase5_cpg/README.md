# Phase 5: Faster CPG (Failed Attempt)
> **Archived run snapshot:** This page records one historical run or experiment; its settings and interpretation are not current operating instructions. Keep its measurements tied to the named artifacts, and consult the repository README plus the active source/configuration for current behavior.


**Goal:** Double the CPG stride frequency to raise the physical velocity ceiling, and resume training to adapt the policy to the new dynamics.
**Steps:** (Aborted)

## What was done
- Halved the Trot period from `1.00s` to `0.50s` in `visualize_gaits.py`, doubling stride frequency to 2.0 Hz.
- Attempted to resume from Phase 4's `best_model.zip` with the `--no-norm` flag to reset reward normalization stats.
- Reduced learning rate to `5e-5`.

## Why it failed
- The `--no-norm` flag completely stripped the `VecNormalize` wrapper, feeding the pre-trained neural network raw, un-normalized `[-12, 12]` LiDAR and joint state values.
- The network expected `[-1, 1]` inputs, so this massive domain shift caused immediate catastrophic failure (eval reward crashed from ~3,800 to ~650).
- Identified a bug in `train_ppo.py` where `VecNormalize` stats were never being loaded on resume. Fixed the bug in the codebase.
