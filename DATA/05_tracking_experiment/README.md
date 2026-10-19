# DATA/05_tracking_experiment — Static Calf-Mapping Measurements

> Created: 2026-09-18 | Status: **PILOT DATA COMPLETE; independent validation outstanding**

This directory holds manual static setpoint readings comparing the linear and
deployed cubic angle-to-PWM mappings for all four calf linkages. Each arm used
11 commanded angles per leg. These readings are not the same dataset as the
sparser PWM-to-output-angle sweeps in `DATA/02_fourbar_linkage/` (7 or 8 PWM
samples per leg).

---

## What the measurements support

The current files report a global 0.666° cubic-mapping MAE from an 11-angle
static ascending hardware check. The per-leg cubic coefficients were fitted
from the distinct, sparse PWM/output-angle sweeps in
`DATA/02_fourbar_linkage/`; these 11 output-angle readings are not the fit
points. However, this remains one manual ascending pass, with approximately 1°
reading resolution and no randomized, repeated, descending, loaded, or dynamic
validation. The reported sub-degree residual is therefore below the
measurement resolution. The 1.63° sign-corrected linear comparator is
reconstructed from mirrored linear-arm readings; it was not a separately
executed hardware arm. The large raw-linear error primarily reflects
direction/sign reversal, so it must not be presented as the cubic fit's
isolated benefit.

---

## What is being tested — the direction of the mapping

The experiment tests the **angle → PWM** direction (the inverse model), NOT the
PWM → angle direction. The full data flow is:

```
cmd_angle_rad  →  [mapping]  →  PWM_sent  →  [servo + four-bar]  →  measured calf-thigh angle
  (desired)     (linear or cubic)         (physical hardware)        (protractor reading)
```

The narrow question addressed is: *"At these measured static setpoints, how
closely does each mapping's expected output angle match the manual reading?"*
Independent held-out, randomized, repeated, descending, loaded, and dynamic
validation remains to be done.

The protractor reading is an independent physical observation, but its
approximately 1° resolution limits the interpretation of sub-degree residuals.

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

- **Measurement**: manual protractor reading at the calf-thigh joint (post
  four-bar output link); the documented reading precision is approximately 1°
- **Diagnostic only**: servo encoder readback (pre four-bar, logged in JSON but NOT used for MAE)

---

## Interpreting the raw-linear comparison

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

### Reconstructed sign-corrected comparison

| Mapping | BL MAE | What it addresses |
|---|---|---|
| Linear (as deployed before cubic) | 32.2° | nothing — direction wrong |
| Linear × −1 (sign flip only) | 1.88° | fixes direction reversal |
| **Cubic (deployed)** | **0.595°** | measured in separate static BL check; below reading resolution |

The raw-linear error is dominated by the direction reversal. The sign-corrected
linear value is reconstructed from the same measurements, not a separate
hardware arm. Its difference from the cubic result is below the approximate
manual-reading resolution. These data do not establish that the cubic
refinement improves motion in use; direction-specific held-out measurements
are needed.

---

## Actual results — all 4 legs

> FL and FR were **re-run on 2026-09-21** with better protractor fixturing, eliminating the
> systematic bias seen in the first pass. All figures below reflect the final, corrected measurements.

### Per-leg MAE

| Leg | Neutral (A/B) | Linear MAE | Linear RMSE | Cubic MAE | Cubic RMSE | Raw-linear-to-cubic change* |
|---|---|---|---|---|---|---|
| FL | 84° / 84° | 32.1° | 37.0° | **0.636°** | 0.800° | 98.0% |
| FR | 83° / 83° | 32.7° | 37.8° | **0.531°** | 0.697° | 98.4% |
| BL | 86° / 84° | 32.2° | 37.0° | **0.595°** | 0.843° | 98.2% |
| BR | 85° / 83° | 32.5° | 38.0° | **0.904°** | 1.078° | 97.2% |
| **Global avg** | — | **32.4°** | — | **0.666°** | — | **97.9%** |

> The separate ascending setpoint check reports a global 0.666° cubic-mapping
> MAE. This is below the approximate 1° manual-reading resolution and does not
> establish a precise sub-degree gain, repeatability, or bidirectional accuracy.

---

### Three-way comparison: Linear vs reconstructed −1×Linear vs Cubic

The sign-corrected comparator reuses mirrored readings from the linear arm; it
was not a separately measured mapping arm.

| Leg | Linear MAE | −1×Linear MAE* | Cubic MAE | Negation gain* | Cubic gain over negated* |
|---|---|---|---|---|---|
| FL | 32.1° | 1.44° | 0.636° | 95% | 56% |
| FR | 32.7° | 1.47° | 0.531° | 95% | 64% |
| BL | 32.2° | 1.88° | 0.595° | 94% | 68% |
| BR | 32.5° | 1.72° | 0.904° | 95% | 47% |
| **Global avg** | **32.4°** | **1.63°** | **0.666°** | **95%** | **59%** |

\*The large raw-linear error is primarily a direction/sign error. The cubic
MAEs come from a separate static setpoint check, but are below the approximate
1° manual-reading resolution and were collected in one ascending pass.
Percentage reductions are arithmetic descriptions, not evidence of a
locomotion-relevant gain. (The earlier BL cubic value of 0.985° was stale; the
source JSON and merged summary report 0.595°.)

---

### Neutral drift between arms

| Leg | Neutral A | Neutral B | Drift | Run |
|---|---|---|---|---|
| FL | 84° | 84° | 0° | Re-run 2026-09-21 |
| FR | 83° | 83° | 0° | Re-run 2026-09-21 |
| BL | 86° | 84° | 2° | 2026-09-18 |
| BR | 85° | 83° | 2° | 2026-09-18 |

With improved protractor fixturing (tape/clamp between arms), FL and FR achieved 0° drift.
The 2° residual drift on BL/BR is mechanical and consistent across both runs.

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

**Time estimate:** ~45–60 min total (88 manual protractor readings: 11 setpoints × 2 mappings × 4 legs)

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
| `FL_tracking_result.json` | ✅ Done (re-run 2026-09-21) | 22 samples, MAE: linear=32.1°, cubic=0.636° |
| `FR_tracking_result.json` | ✅ Done (re-run 2026-09-21) | 22 samples, MAE: linear=32.7°, cubic=0.531° |
| `BL_tracking_result.json` | ✅ Done | 22 samples, MAE: linear=32.2°, cubic=0.595° |
| `BR_tracking_result.json` | ✅ Done | 22 samples, MAE: linear=32.5°, cubic=0.904° |
| `m1_tracking_summary.json` | ✅ Done | Global MAE across all 4 legs |
| `m1_tracking_plot.png` | ✅ Done | 4-panel error line plot: Linear (red), −1×Linear (orange), Cubic (blue) |
| `m1_open_loop_tracking.py` | ✅ Script | Experiment script (also in `src/pug_bringup/scripts/`) |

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
