# Phase 5 v2: Faster CPG (Corrected)
> **Archived run snapshot:** This page records one historical run or experiment; its settings and interpretation are not current operating instructions. Keep its measurements tied to the named artifacts, and consult the repository README plus the active source/configuration for current behavior.


**Goal:** Correctly resume Phase 4 with the new 2 Hz CPG dynamics, properly loading the observation normalization stats.
**Steps:** +2,000,000 (Total 6M)
**Best Eval Reward:** 4,059.2 ± 94.5 (step 2,480,000) 🏆 New all-time project high

## What was done
- Fixed `train_ppo.py` to automatically load `vecnormalize.pkl` on resume, ensuring the network receives inputs on the correct scale.
- Removed the `--no-norm` flag.
- Training resumed from Phase 4's `best_model.zip` (step 1.54M) to adapt to the new 0.50s Trot period.

## Outcome
- Policy immediately received correctly normalized observations and retained its walking ability.
- Eval reward dipped briefly (3,480 at step 1.62M) as the policy adjusted to the new 2 Hz CPG timing, then recovered strongly.
- New all-time eval peak: **4,059.2 ± 94.5** at step 2,480,000.
- Live eval displacement: **(1.83m, -0.14m)** over 15s → avg forward speed **0.122 m/s** (vs ~0.093 m/s in Phase 4).
- 100% survival rate throughout.
- Velocity ceiling bottleneck confirmed resolved: doubling CPG frequency directly enabled faster locomotion.

## Final Eval (using best_model.zip at step 2.48M)
```
Status       : TIMEOUT (survived)
Displacement : (1.830, -0.140)  |d|=1.835m
Mean reward  : ~3,905–4,012 (varies by episode)
Final vx err : ~0.001–0.002 m/s
```

