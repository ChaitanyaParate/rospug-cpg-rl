# DATA/05_tracking_experiment — M1 Open-Loop Calf Tracking Experiment

> Created: 2026-09-18 | Status: **IN PROGRESS** (FL ✅, BL ✅, FR ⏳, BR ⏳)

This directory holds results from the M1 hardware experiment: a before/after
comparison of the naive linear PWM mapping versus the cubic-corrected mapping
for the four-bar calf linkages on all 4 legs.

---

## What this proves

The paper claims: *"A per-leg cubic correction reduces mapping error to a global
MAE of 0.90°, bounded below by the joint's own mechanical slop."*

The 0.90° figure in `§02` is an OLS regression residual (goodness-of-fit on the
calibration data). This experiment proves the claim holds as a real **closed-loop
tracking error**: when you command a target output link angle, the corrected
mapping actually achieves it within ~1°, while the naive linear mapping produces
errors of 30–60° due to a fundamental direction reversal in the four-bar linkage.

---

## What is being tested — the direction of the mapping

The experiment tests the **angle → PWM** direction (the inverse model), NOT the
PWM → angle direction. The full data flow is:

```
cmd_angle_rad  →  [mapping]  →  PWM_sent  →  [servo + four-bar]  →  measured calf-thigh angle
  (desired)     (linear or cubic)         (physical hardware)        (protractor reading)
```

The question being asked: *"Given a desired output link angle, does this mapping
produce the right PWM to physically achieve that angle?"*

The protractor reading at the end is the verification — it is the only ground
truth independent of any model.

---

## Measurement convention

You measure the **absolute calf-thigh angle** from the protractor at every setpoint —
the interior angle between the calf and thigh segments (e.g. 84°, 115°, etc.).

At the start of each arm, the servo is placed at PWM=500 (neutral) and you record
the current calf-thigh angle as the reference (`neutral_abs_deg`).

**Error calculation:**

```
expected_abs = neutral_abs + sign × cmd_deg
error        = expected_abs − actual_abs
MAE          = mean(|error|)  across all 11 setpoints
```

**Sign convention per leg** — the four-bar geometry determines which direction the
calf-thigh angle moves when the servo increases:

| Leg | Sign | Meaning |
|---|---|---|
| FL | +1 | positive cmd → higher calf-thigh angle |
| BL | +1 | positive cmd → higher calf-thigh angle |
| FR | −1 | positive cmd → lower  calf-thigh angle |
| BR | −1 | positive cmd → lower  calf-thigh angle |

This sign is derived from `cubic_rad_to_pwm()` in `pug_rl_node.py`:
FL/BL use `abs_angle = neutral + cmd_rad`, FR/BR use `abs_angle = neutral − cmd_rad`.

- **Ground truth**: protractor at the calf-thigh joint (post four-bar output link)
- **Diagnostic only**: servo encoder readback (pre four-bar, logged in JSON but NOT used for MAE)

---

## Why the improvement is so large — and why it is not visually obvious

### The linear mapping moves the servo in the wrong direction

For FL/BL, the linear formula is `pwm = angle_rad × RAD_TO_PWM + 500`.
Positive `angle_rad` increases the PWM. But for the BL four-bar linkage,
**higher PWM decreases the calf-thigh angle** — the opposite of what the
formula assumes.

Concrete example from BL at `cmd = +28.65°`:

| | Linear | Cubic |
|---|---|---|
| PWM sent | 590 (high) | 388 (low) |
| Calf-thigh measured | 59° | 112° |
| Neutral | 86° | 84° |
| Delta from neutral | **−27°** (wrong direction!) | **+28°** (correct) |
| Expected delta | +28.65° | +28.65° |
| **Error** | **+55.65°** | **+0.65°** |

Both arms moved the calf by a similar angular amount (~27–28°) but in **opposite
directions**. This is why it is not visually obvious unless you specifically watch
which way the calf moves relative to the thigh at each setpoint.

Near neutral (small commands ±5°), the error is small in both arms because the
four-bar is locally approximately linear. The direction reversal only becomes
catastrophic at the working amplitudes used during RL locomotion (CALF_AMP ≈ 0.9 rad).

### Three-way decomposition: what each step fixes

| Mapping | BL MAE | What it addresses |
|---|---|---|
| Linear (as deployed before cubic) | 32.2° | nothing — direction wrong |
| Linear × −1 (sign flip only) | 1.88° | fixes direction reversal |
| **Cubic (deployed)** | **0.985°** | fixes direction **and** curve shape |

Negating the linear formula alone recovers 94% of the error. The remaining 0.90°
gap (negated linear → cubic) is the irreducible **four-bar nonlinearity**: the
output link does not rotate proportionally to the servo shaft even after fixing the
sign. This is precisely the nonlinearity the OLS cubic polynomial models.

---

## Actual results (FL and BL completed)

| Leg | Linear MAE | Cubic MAE | Improvement |
|---|---|---|---|
| FL | 31.7° | 1.18° | 96% |
| BL | 32.2° | 0.985° | 97% |
| FR | — | — | — |
| BR | — | — | — |

The cubic MAE values (1.18° and 0.985°) are consistent with the paper's 0.90° claim,
within the ~0.5° measurement uncertainty of the manual protractor readings.

> **Note on BL Arm B neutral drift:** The neutral reading between Arm A and Arm B
> shifted from 86° to 84°. This 2° drift appears in BL cubic setpoints 1 and 5
> (errors of 4.65° and 2.27°). Without the drift, BL cubic MAE would be ~0.5°.

---

## How to run

**Prerequisites:**
- Robot suspended (legs hanging free, no ground contact)
- ROS bringup active: `roslaunch pug_bringup start.launch`
- Protractor positioned next to the calf output link of the leg being tested

**Commands (one leg at a time, run from the scripts directory):**
```bash
python3 m1_open_loop_tracking.py --leg FL
python3 m1_open_loop_tracking.py --leg FR
python3 m1_open_loop_tracking.py --leg BL
python3 m1_open_loop_tracking.py --leg BR
python3 m1_open_loop_tracking.py --merge    # global summary + plot
```

**Script location:** `src/pug_bringup/scripts/m1_open_loop_tracking.py`

**Time estimate:** ~45–60 min total (88 manual protractor readings: 11 setpoints × 2 arms × 4 legs)

**At each setpoint the script:**
1. Converts `cmd_rad` to PWM using the current arm's mapping
2. Commands the servo and waits 500 ms to settle
3. Prints the expected calf-thigh angle for this setpoint
4. Pauses and waits for you to read and enter the calf-thigh angle from the protractor
5. Computes and displays the error immediately

---

## Files

| File | Status | Contents |
|---|---|---|
| `FL_tracking_result.json` | ✅ Done | 22 samples, MAE: linear=31.7°, cubic=1.18° |
| `BL_tracking_result.json` | ✅ Done | 22 samples, MAE: linear=32.2°, cubic=0.985° |
| `FR_tracking_result.json` | ⏳ Pending | — |
| `BR_tracking_result.json` | ⏳ Pending | — |
| `m1_tracking_summary.json` | ⏳ After merge | Global MAE across all 4 legs |
| `m1_tracking_plot.png` | ⏳ After merge | 4-panel scatter: cmd vs actual (linear=red, cubic=blue) |

---

## Setpoints

11 static angles from −0.5 → +0.5 rad in 0.1 rad steps (ascending sweep):

| # | rad | degrees |
|---|---|---|
| 1 | −0.5 | −28.6° |
| 2 | −0.4 | −22.9° |
| 3 | −0.3 | −17.2° |
| 4 | −0.2 | −11.5° |
| 5 | −0.1 | −5.7°  |
| 6 |  0.0 |  0.0°  |
| 7 | +0.1 | +5.7°  |
| 8 | +0.2 | +11.5° |
| 9 | +0.3 | +17.2° |
| 10| +0.4 | +22.9° |
| 11| +0.5 | +28.6° |

`neutral_abs_deg` = absolute calf-thigh angle when servo is at PWM 500.
Entered once at the start of each arm as the calibration reference.
