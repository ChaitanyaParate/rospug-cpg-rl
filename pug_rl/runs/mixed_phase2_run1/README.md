# Phase 2: Mixed Gait Blending (Run 1)
> **Archived run snapshot:** This page records one historical run or experiment; its settings and interpretation are not current operating instructions. Keep its measurements tied to the named artifacts, and consult the repository README plus the active source/configuration for current behavior.


**Goal:** Train a baseline policy that blends Trot and Walk gaits simultaneously using a shared master phase clock.
**Steps:** 1,000,000
**Best Eval Reward:** ~3,702

## What was done
- Implemented the Option B architecture (parallel CPGs driven by a shared phase clock `ω_blend`).
- The action space was expanded to 9-dim: `[4x Δthigh_amp, 4x Δhip_amp, 1x α mixing weight]`.
- First run using the `pug_scene.xml` warehouse environment.

## Changes & Parameters
- `CMD_VX_RANGE`: `[-0.3, 0.4]`
- `W_FWD_VEL`: `1.5`
- Velocity tracking kernel `σ`: `0.25`

## Outcome
The policy successfully learned to survive and blend gaits, achieving a 100% survival rate. Forward velocity reached roughly ~0.10 m/s when commanded 0.30 m/s.
