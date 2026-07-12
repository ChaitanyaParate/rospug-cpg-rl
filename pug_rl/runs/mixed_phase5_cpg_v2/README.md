# Phase 5 v2: Faster CPG (Corrected)

**Goal:** Correctly resume Phase 4 with the new 2 Hz CPG dynamics, properly loading the observation normalization stats.
**Steps:** +2,000,000 (Total 6M)

## What was done
- Fixed `train_ppo.py` to automatically load `vecnormalize.pkl` on resume, ensuring the network receives inputs on the correct scale.
- Removed the `--no-norm` flag.
- Training resumed from Phase 4's `best_model.zip` (step 1.54M) to adapt to the new 0.50s Trot period.

## Expected Outcome
The policy now receives correctly normalized observations and can safely unlearn its old 1 Hz timing to adapt to the new 2 Hz physical dynamics, hopefully breaking the 0.10 m/s velocity barrier.
