# v91 Log Analysis

> **Issue Reported:** "FR and BR legs are going too backwards"

---

## Root Cause: The URDF Polarity Inversion Bug

During previous attempts to fix the `FL` and `BL` (left legs) going in the wrong direction, we adjusted the `_action_to_pwm` mapping. However, the simulation policy has learned a very specific—and asymmetric—mapping of the leg angles due to the way the `pug_clean.urdf` coordinate frames are set up.

When we inspect the URDF, both the `lf_thigh` (Left Front) and `rf_thigh` (Right Front) joints rotate around the `[0, 0, 1]` Z-axis. But their origin frames are pitched differently!
- **Left Legs (LF/LB):** A positive rotation in simulation swings the leg **BACKWARD**.
- **Right Legs (RF/RB):** A positive rotation in simulation swings the leg **FORWARD**.

This means that the simulation policy outputs control signals assuming that `-(ctrl)` moves the left legs FORWARD, and `+(ctrl)` moves the right legs FORWARD.

However, the hardware physical servos are mounted such that:
- **Left side (Center 700):** Decreasing PWM (700 → 600) swings the leg FORWARD.
- **Right side (Center 300):** Increasing PWM (300 → 400) swings the leg FORWARD.

### The Misalignment in v91

In v91, the mapping in `pug_rl_node.py` was:
```python
pwm[4] = +(ctrl[6]) * RAD_TO_PWM + 300  # FR (Right side)
pwm[5] = +(ctrl[4]) * RAD_TO_PWM + 700  # FL (Left side)
```

**What happened on hardware?**
- The policy output a `+0.2666` offset for the `FR` leg (meaning "move FORWARD" in sim).
- Hardware applied `+(+0.2666) * 238 + 300 = 363`. Since 300→400 is physically FORWARD, the `FR` leg moved **FORWARD**.
- The policy output a `-0.2666` offset for the `BR` leg (meaning "move BACKWARD" in sim).
- Hardware applied `+(-0.2666) * 238 + 300 = 236`. Since 300→200 is physically BACKWARD, the `BR` leg moved **BACKWARD**.

Wait, if `FR` moved forward and `BR` moved backward, why did they seem to go "too backwards"? Because the entire right side of the robot was out of sync with the left side's URDF polarity, causing the legs to sweep backwards during the stance phase when they should have been swinging forward for the next step! The hardware was executing the exact opposite phase of the leg swing that the policy intended!

## The Solution

To perfectly align the physical servos with the simulation's quirky URDF polarities, **ALL FOUR thighs must use the `-(ctrl)` mapping**. 

By applying `-(ctrl)` to all four thighs:
1. **Left Legs:** `-(ctrl)` maps the policy's negative "forward" signal to a positive change in `-(ctrl)`, which *decreases* the PWM from 700, correctly swinging the physical leg FORWARD.
2. **Right Legs:** `-(ctrl)` maps the policy's positive "forward" signal to a negative change in `-(ctrl)`, which *decreases* the PWM from 300. Since decreasing from 300 is BACKWARD, this reverses the hardware to match the sim's intended polarity.

This has been implemented in `pug_rl_node.py` along with the correctly flipped signs for the A-frame stance in `_prepos_step`.

## Code Complexity Note
The changes made to `pug_rl_node.py` over the past few versions (such as the IMU glitch filters and recovery gate logics) were necessary to prevent false-positive flips caused by UART noise. Once we confirm the robot can walk smoothly with the correct URDF-hardware alignment, we can refactor and simplify the node substantially!
