# ROSpug Actuator System Identification & Observer Calibration (H2)

This directory contains the verified, reproducible calibration and held-out evaluation artifacts for the Hiwonder ROSpug 12-DOF quadruped's four calf actuators.

## 1. Calibration Methodology & Key Findings

- **Symmetric Hardware Envelope (Commit `4026b01`):** Re-collected 44 calf trajectories with symmetric `[450, 550]` PWM limits, per-servo neutral calibration (`515` PWM FL; `500` PWM FR/BL/BR), and explicit physical serial-readback provenance flags (`execution_mode: physical_serial_readback`, `mock_enabled: false`).
- **Global Unpinned Optimization:** Identified per-calf 2nd-order parameters via global Differential Evolution over unpinned bounds ($\omega_n \in [5, 50]\text{ rad/s}$, $\zeta \in [0.2, 2.5]$), converging to interior minima (`FL: 19.78 / 0.829`, `FR: 17.35 / 0.763`, `BL: 21.05 / 0.895`, `BR: 13.68 / 0.649`).
- **Discrete Transport Delay Decomposition:** Shifting commands by `+1` control step (`+50 ms`) collapses optimal 1st-order time constants from `86.1–107.9 ms` to `38.7 ms` (FL), `45.0 ms` (FR), `39.6 ms` (BL), and `58.9 ms` (BR), recovering **48.1%–61.4%** of nominal 40-ms held-out MAE and isolating the ~`50 ms` serial transport delay from the ~`39 ms` physical servo response.
- **Sim-to-Real Distribution Alignment:** Evaluates held-out MAE directly across the 5 held-out trajectories per calf and notes that closing the sim-to-real gap requires matching observer and delay dynamics across both training and deployment rather than swapping the observer only at deployment.

---

## 2. Table II: Comprehensive 4-Way Baseline Comparison on Held-Out Data

Evaluated across 5 held-out trajectories per calf (1.0-Hz and 3.0-Hz sinusoids at two amplitudes, plus synthetic gait replay):

| Calf Joint | Nominal 40 ms MAE ($^\circ$) | Tuned 1st-Order MAE ($^\circ$) | Nom + 1Del (50 ms) MAE ($^\circ$) | Model C (2nd-Order) MAE ($^\circ$) | Red. vs Nominal | Red. vs Tuned 1st |
|:---|:---:|:---:|:---:|:---:|:---:|:---:|
| **Front-Left (FL)** | $1.851^\circ$ | $1.432^\circ$ | $0.961^\circ$ | **$0.907^\circ$** | **$-51.0\%$** | **$-36.7\%$** |
| **Front-Right (FR)** | $1.850^\circ$ | $1.292^\circ$ | $0.715^\circ$ | **$0.719^\circ$** | **$-61.1\%$** | **$-44.4\%$** |
| **Back-Left (BL)** | $1.922^\circ$ | $1.350^\circ$ | $0.921^\circ$ | **$0.916^\circ$** | **$-52.3\%$** | **$-32.1\%$** |
| **Back-Right (BR)** | $2.447^\circ$ | $1.710^\circ$ | $1.180^\circ$ | **$0.804^\circ$** | **$-67.1\%$** | **$-52.9\%$** |

---

## 3. Unshifted Model C Parameter Fits

Fitted on 6 complete calibration waveforms per leg (0.5-Hz, 1.5-Hz sinusoids, $\pm 0.10$-rad steps):

| Calf Joint | Natural Freq. $\omega_n$ (rad/s) | Bandwidth $f_n$ (Hz) | Damping Ratio $\zeta$ | Effective Delay $\tau_\text{eff} = \frac{2\zeta}{\omega_n}$ | Shift +1 Sample Fitted $\tau$ |
|:---|:---:|:---:|:---:|:---:|:---:|
| **Front-Left (FL)** | $19.78$ | $3.15\text{ Hz}$ | $0.829$ | $83.8\text{ ms}$ | $38.7\text{ ms}$ |
| **Front-Right (FR)** | $17.35$ | $2.76\text{ Hz}$ | $0.763$ | $87.9\text{ ms}$ | $45.0\text{ ms}$ |
| **Back-Left (BL)** | $21.05$ | $3.35\text{ Hz}$ | $0.895$ | $85.1\text{ ms}$ | $39.6\text{ ms}$ |
| **Back-Right (BR)** | $13.68$ | $2.18\text{ Hz}$ | $0.649$ | $94.9\text{ ms}$ | $58.9\text{ ms}$ |

These are the unshifted Model C fits. They lie within the stated optimization bounds ($\omega_n \in [5, 50]\text{ rad/s}$, $\zeta \in [0.2, 2.5]$).

---

## 4. Delayed Model D Bound Sensitivity

[`scripts/benchmarks/h2_shifted_second_order_stability.py`](../../benchmarks/h2_shifted_second_order_stability.py) refits the one-sample-delayed Model D on the six calibration profiles per calf using SciPy 1.17.0 differential evolution (`best1bin`, `popsize=15`, `maxiter=1000`, `tol=0.01`, mutation range 0.5--1.0, recombination 0.7, Latin-hypercube initialization, polishing enabled). It uses optimizer random seeds `1, 7, 21, 42, 100`, frequency bounds `[5, 50]` and `[5, 100]` rad/s, and damping bounds `[0.2, 2.5]`. Each fit is evaluated on the same five held-out profiles only after optimization; those scores do not select parameters or seeds.

With the 100-rad/s bound, the mean fitted frequencies (mean $\pm$ SD across optimizer initializations) remain near the upper bound for FL ($99.0 \pm 0.9$), FR ($99.1 \pm 0.9$), and BL ($99.6 \pm 0.4$) rad/s. BR remains near $26.8 \pm 0.4$ rad/s. Held-out MAE is stable across optimizer initializations, while FL, FR, and BL frequencies track the search bound. These MAE SDs measure optimizer-initialization variability, not uncertainty across physical robots. The calibration data therefore do not establish finite Model D natural frequencies for those three calves.

The complete per-seed fits and held-out profile scores are in [`h2_shifted_second_order_stability.json`](h2_shifted_second_order_stability.json).

## 5. Hardware Telemetry & Sample Interval Stability

Timing telemetry across all 8,756 hardware execution transitions in `scripts/h1_benchmark/`:
- **Mean Sample Interval**: $\Delta t = 49.99\text{ ms}$
- **Sample Standard Deviation**: $s = 0.79\text{ ms}$
- **99% Empirical Interval**: $[49.49, 50.11]\text{ ms}$
- **Hardware Bus Read Latency**: Average of $20.1\text{ ms}$ per single-servo read transaction (totaling $\sim 241\text{ ms}$ for 12 joints sequentially, justifying software state observers over serial polling).

---

## 6. Artifact Directory Structure

- **Fair Baselines Evaluation JSON**: [`h2_fair_baselines_evaluation_results.json`](h2_fair_baselines_evaluation_results.json)
- **Model D Bound-Sensitivity Fits and Held-Out Scores**: [`h2_shifted_second_order_stability.json`](h2_shifted_second_order_stability.json)
- **Model D Stability Analysis Script**: [`scripts/benchmarks/h2_shifted_second_order_stability.py`](../../benchmarks/h2_shifted_second_order_stability.py)
- **Calibrated Observer Parameters (Frozen)**: [`calibrated_observer_params.json`](calibrated_observer_params.json)
- **Per-Leg Results**:
  * Front-Left: [`per_leg/FL/`](per_leg/FL/)
  * Front-Right: [`per_leg/FR/`](per_leg/FR/)
  * Back-Left: [`per_leg/BL/`](per_leg/BL/)
  * Back-Right: [`per_leg/BR/`](per_leg/BR/)
