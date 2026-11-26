# Hardware Characterization, Observer Calibration & Benchmark Suite

This document consolidates the empirical hardware benchmarks, statistical analyses, and post-audit mitigation experiments supporting the hardware study on actuator lag, four-bar linkage compliance, and software observer calibration on the **Hiwonder ROSpug** quadruped.

> **Companion Evidence & Audit Indices:**
> - Dataset Index & Claim Boundaries: [`DATA/README.md`](../DATA/README.md) & [`DATA/MISSING_DATA.md`](../DATA/MISSING_DATA.md)
> - Experimental Protocol Suite: [`scripts/README.md`](../scripts/README.md)
> - H2 Cross-Validation Report & Reconciliation: [`scripts/results/h2/README.md`](../scripts/results/h2/README.md) & [`observer_reconciliation_summary.json`](../scripts/results/h2/observer_reconciliation_summary.json)

---

## 1. Software Actuator Observer (`O_nom` vs. `O_cal`)

Unlike quadrupeds equipped with 1 kHz CAN/EtherCAT joint encoders, ROSpug drives 12 serial-bus PWM servos over a single half-duplex UART bus. Sequential 12-servo polling in Python takes ~241 ms (~20.1 ms/servo), far exceeding the `50 ms` (`20 Hz`) RL control period. Consequently, both Isaac Lab simulation and `pug_rl_node.py` estimate joint states $\hat{q}[k], \dot{\hat{q}}[k]$ using a **Software Actuator Observer** (`obs[12:36]`).

### A. Historical Nominal Baseline (`nominal_1st_order`, $\tau = 40\text{ ms}$)
```python
alpha = dt / (actuator_tau + dt)
obs_joint_pos = (1.0 - alpha) * obs_joint_pos + alpha * target_cmd
```
Physical telemetry revealed this 40 ms filter underestimates physical phase lag by >2× at 2–3 Hz gait frequencies.

### B. Calibrated 2nd-Order Observer (`calibrated_2nd_order`, Model C) — *Hypothesis H2 Verified*
Across 5-fold cross-validation ([`scripts/benchmarks/h2_calibrate_observer.py`](../scripts/benchmarks/h2_calibrate_observer.py)) and single-pass held-out evaluation ([`scripts/benchmarks/h2_evaluate_held_out.py`](../scripts/benchmarks/h2_evaluate_held_out.py)):

1. **Dominant Factor (50 ms Discrete Shift):** Adding a 1-sample (`50 ms`) discrete shift to the nominal 40 ms filter accounts for **48.1%–61.4%** of baseline MAE reduction across all four calves (post-shift time constants collapse to `38.7 ms` FL, `45.0 ms` FR, `39.6 ms` BL).
2. **2nd-Order Continuous Model & Held-Out Wilcoxon Test ($p = 0.03125$, $n = 5$/calf):**
   $$H(s) = \frac{\omega_n^2}{s^2 + 2\zeta\omega_n s + \omega_n^2}, \qquad \omega_n = 22.492\text{ rad/s},\ \zeta = 0.889$$
   - **Front-Left (FL):** $1.851^\circ \to 0.915^\circ$ MAE (**50.6% reduction**)
   - **Front-Right (FR):** $1.850^\circ \to 0.702^\circ$ MAE (**62.1% reduction**)
   - **Back-Left (BL):** $1.922^\circ \to 0.921^\circ$ MAE (**52.1% reduction**)
   - **Back-Right (BR):** $2.447^\circ \to 1.197^\circ$ MAE (**51.1% reduction**)
3. **BR Actuator Outlier & Parameter-Sharing Cost:** The physical BR calf exhibits slower dynamics ($\tau = 58.9\text{ ms}$ post-shift, $\omega_n = 13.68\text{ rad/s}$). A BR-specific model achieves `0.804°` MAE (`67.1%` vs. nominal), whereas sharing FL-derived parameters yields `1.197°` (`~49%` sharing cost).
4. **Exact Bilinear Discretization ($\Delta t = 50\text{ ms}$, $20\text{ Hz}$):**
   $$y[k] = b_0 u[k] + b_1 u[k-1] + b_2 u[k-2] - a_1 y[k-1] - a_2 y[k-2]$$
   with $b_0 = b_2 = 0.1365233$, $b_1 = 0.2730467$, $a_1 = -0.5905296$, $a_2 = 0.1366229$, and exact unity DC gain $H(1) = 1.000000$.

> Active Stage 1 `pug_rl_hw.launch` defaults to `observer_type:=nominal_1st_order` (matching `arm1_omni_rear_swing_seed_2026`), while `observer_type:=calibrated_2nd_order` activates $O_\text{cal}$. Both modes default `~observer_use_post_clamp = True` via `_pwm_to_ctrl_angles()`.

---

## 2. Step 0: Whole-Body Move-Duration & Timing Sweep (`N = 480` Trials)

Across all **12 servos** ($D \in \{10, 25, 50, 100\}\text{ ms}$, commanded as $\pm 21\text{ PWM} \approx \pm 0.088\text{ rad}$, 5 repeats/direction, dataset in [`data/step0_duration_sweep_all12/`](../data/step0_duration_sweep_all12/README.md)):
$$t_{50\%}(D) = 58.95\,\text{ms} + 0.350 \cdot D \quad (R^2 = 0.454)$$

| Joint Group | $N$ Trials | Base Intercept $t_0$ (ms) | Ramp Slope $\alpha$ | $R^2$ | Mechanical Coupling |
|:---|:---:|:---:|:---:|:---:|:---|
| **Calves** | 160 | **59.10 ms** | **0.343** | 0.417 | Asymmetric 4-bar linkage |
| **Thighs** | 160 | **59.96 ms** | **0.333** | 0.485 | Direct-drive sagittal horn |
| **Hips** | 160 | **57.78 ms** | **0.374** | 0.468 | Direct-drive lateral horn |
| **OVERALL** | **480** | **58.95 ms** | **0.350** | **0.454** | Full 12-DOF system |

- **Timing uniformity & latency:** $t_0$ is uniform within $\pm 1.2\text{ ms}$ across all joint groups; motion onset latency is $t_\text{onset} \approx 39\text{–}47\text{ ms}$; at `20 Hz` ($D=50\text{ ms}$), 90% settling time is $107.47 \pm 16.85\text{ ms}$ (~2 control steps).
- **Modeling boundaries:** $t_0$ conflates software framing, half-duplex UART transmission, and internal servo inertia; `D=10 ms` is rate-saturated against servo max speed (`0.14–0.19 s / 60°`); linear slope $\alpha = 0.350$ (95% bootstrap CI `[0.29, 0.41]`) excludes an ideal ramp (`0.50`).

---

## 3. Multi-Seed Closed-Loop Hardware Locomotion Benchmark (`N = 36` Trials)

Executed across **4 training seeds** ($s \in \{42, 101, 2026, 31415\}$) $\times$ **3 configurations** $\times$ **3 repeats** ($N=12$/arm, 36 `.jsonl` logs in [`data/from_robot_raw/`](../data/from_robot_raw/)) on a 5.0 m rubber runway (`20.0 s` = `400` steps @ `20 Hz`, steady-state window steps `61–400`, commanded $v_x = 0.20\text{ m/s}$, $V_\text{pack} \ge 12.0\text{ V}$).

- **Outcome:** All 36 trials completed with **0 falls / 0 recoveries**.
- **Disclosed Confound (Fixed Block Ordering):** Interleaved blocks always ran in fixed order ($\text{Arm 1} \to \text{Arm 3} \to \text{Arm 4}$), giving Arm 4 slightly lower start voltage (`12.20 -> 12.16 -> 12.12 V`) and cumulative thermal warming.

### Table V — Configuration Summary (Mean $\pm$ SD, $ddof=1$, $N=12$/arm)

| Metric | Arm 1 Baseline | Arm 3 Fixed 50-ms Delay | Arm 4 (50-ms + 2nd-Ord) |
|:---|:---:|:---:|:---:|
| **Training Delay** | $\mathcal{U}[16.5\text{–}40]\,\text{ms}$ | Fixed 50 ms | Fixed 50 ms |
| **Deployed Observer** | 1st-Order Nominal | 1st-Order Nominal | Calibrated 2nd-Order |
| **Steps / Falls** | 400 (20.0 s) / 0 | 400 (20.0 s) / 0 | 400 (20.0 s) / 0 |
| **Start Voltage ($V_\text{pack}$)** | $12.20 \pm 0.13$\,V | $12.16 \pm 0.11$\,V | $12.12 \pm 0.09$\,V |
| **Roll RMS ($^\circ$)** | $2.97 \pm 0.79$ | $2.90 \pm 0.88$ | $3.15 \pm 0.68$ |
| **Peak Roll ($^\circ$)** | $6.11 \pm 1.03$ | $6.02 \pm 1.08$ | $6.42 \pm 0.85$ |
| **Pitch RMS ($^\circ$)** | $2.19 \pm 0.19$ | $2.25 \pm 0.45$ | $2.16 \pm 0.24$ |
| **Pitch Mean ($^\circ$)** | $-0.64 \pm 0.89$ | $-0.16 \pm 1.18$ | $+0.12 \pm 0.86$ |
| **Pitch Fluctuation SD ($^\circ$)** | $1.92 \pm 0.11$ | $1.98 \pm 0.22$ | $2.00 \pm 0.15$ |
| **Yaw Drift Rate ($^\circ$/s)** | $2.07 \pm 1.02$ | $2.18 \pm 0.61$ | $3.05 \pm 0.85$ |
| **Net Heading Drift ($^\circ$)** | $+35.13 \pm 17.40$ | $+37.11 \pm 10.42$ | $+51.77 \pm 14.44$ |
| **Action Rate $\|\Delta a\|$** | $0.685 \pm 0.140$ | $0.689 \pm 0.135$ | $\mathbf{0.487 \pm 0.067}$ |
| **ORT / Total Loop Time** | `0.34 / 6.17 ms` | `0.35 / 6.25 ms` | `0.33 / 6.30 ms` |

### Table VI — Seed-Level Breakdown (Mean $\pm$ SD across $n=3$ repeats, $ddof=1$)

| Arm | Seed | Roll RMS ($^\circ$) | Peak Roll ($^\circ$) | Net Drift ($^\circ$) | Action Rate $\|\Delta a\|$ |
|:---|:---:|:---:|:---:|:---:|:---:|
| **Arm 1** | 42    | $3.18 \pm 0.52$ | $6.62 \pm 0.82$ | $+49.9 \pm 5.6$ | $0.854 \pm 0.044$ |
| **Arm 1** | 101   | $3.41 \pm 0.83$ | $6.55 \pm 1.00$ | $+31.9 \pm 4.3$ | $0.633 \pm 0.036$ |
| **Arm 1** | 2026  | $3.09 \pm 1.10$ | $6.00 \pm 1.45$ | $+10.4 \pm 3.5$ | $0.505 \pm 0.024$ |
| **Arm 1** | 31415 | $2.22 \pm 0.21$ | $5.28 \pm 0.60$ | $+48.3 \pm 9.3$ | $0.747 \pm 0.050$ |
| **Arm 3** | 42    | $3.39 \pm 0.19$ | $6.67 \pm 0.30$ | $+27.2 \pm 3.3$ | $0.591 \pm 0.002$ |
| **Arm 3** | 101   | $2.77 \pm 1.13$ | $5.42 \pm 1.19$ | $+35.4 \pm 8.2$ | $0.656 \pm 0.021$ |
| **Arm 3** | 2026  | $2.53 \pm 1.15$ | $5.78 \pm 1.22$ | $+50.3 \pm 3.0$ | $0.907 \pm 0.037$ |
| **Arm 3** | 31415 | $2.93 \pm 1.01$ | $6.20 \pm 1.43$ | $+35.6 \pm 9.6$ | $0.603 \pm 0.013$ |
| **Arm 4** | 42    | $2.85 \pm 0.49$ | $5.97 \pm 0.70$ | $+39.9 \pm 3.9$ | $0.394 \pm 0.021$ |
| **Arm 4** | 101   | $2.68 \pm 0.13$ | $5.87 \pm 0.21$ | $+69.1 \pm 4.4$ | $0.564 \pm 0.022$ |
| **Arm 4** | 2026  | $3.51 \pm 0.73$ | $6.90 \pm 0.99$ | $+39.5 \pm 9.5$ | $0.479 \pm 0.022$ |
| **Arm 4** | 31415 | $3.57 \pm 0.90$ | $6.93 \pm 0.98$ | $+58.6 \pm 7.9$ | $0.509 \pm 0.027$ |

### Contrasts, ANOVA Reconciliation & Statistical Power
- **Exact ANOVA Reconciliation:** Under $s_{\text{all}}^2 = (\sum_j 2 s_j^2 + \sum_j 3(\bar{x}_j - \bar{x})^2)/11$, Tables V and VI reconcile to `< 10^-15` across every metric (e.g., Arm 1 Drift `17.402058°`, Arm 3 Roll RMS `0.879821°`, Arm 4 Action Rate `0.067432`).
- **Arm 3 vs. Arm 4 (Observer Effect @ 50 ms):** `-29.3%` raw action rate (`0.487 ± 0.071` vs. `0.689 ± 0.148`, paired $p=0.083$, Welch $p=0.064$) with `+39.9%` yaw drift rate (`3.05` vs. `2.18 °/s`, $p=0.222$) and `+8.6%` Roll RMS (`p=0.528`).
- **Arm 1 vs. Arm 3 (Delay Effect @ 1st-ord obs):** Differences lie within cross-seed variance (Roll RMS `2.90` vs. `2.97°`, $p=0.84$).
- **Hierarchical Variance & Sample Size:** Between-seed heading-drift SD exceeds pooled within-seed SD by `1.4×–3.0×` across all arms. At $\alpha=0.05$, 80% power would require ~$N \approx 62$ seeds for a `0.25°` Roll RMS difference and ~$N \approx 15$ seeds for a `15°` heading-drift shift.

---

## 4. Post-Audit Mitigation Suite (Nov 2026)

1. **Clamp-Bottleneck & 2-Link Planar FK Audit ([`audit_paper_telemetry.py`](../scripts/paper/audit_paper_telemetry.py) $\to$ [`paper_telemetry_audit.json`](../scripts/results/paper_telemetry_audit.json)):**
   - Legacy rear calf clamps (`BR [470, 505]`, `BL [495, 530]`) pinned rear calves on **83.6%–85.8%** of active walking steps (front: `56.8%–58.4%`), attenuating Arm 4's `-29.3%` policy action-rate reduction down to **-1.1%** in hardware servo `|ΔPWM|` (`4.939 -> 4.884`).
   - Pre-clamp observer feeding created `3.43°–4.79°` MAE against post-clamp commands and compressed rear 2-link planar FK foot lift from `2.51–2.54 cm` to `1.20–1.30 cm`.
2. **Matched-Voltage `in_air` vs. `on_ground_standing` Characterization ([`matched_voltage_summary.json`](../data/mitigation_suite/matched_voltage_summary.json)):**
   - At matched battery pack voltage (`12.14–12.19 V` unloaded vs. `12.02–12.30 V` standing), Step-0 motion onset $t_\text{first}$ is load-invariant (`45.29` vs. `44.66 ms`, $p=0.892$), whereas 50% rise time $t_{50\%}$ increases by **`+27.65 ms`** (`77.42 -> 105.07 ms`, Welch $p=0.015$) and interleaved 40 Hz periodic lag increases by **`+36.81 ± 21.32 ms`** (`101.75 -> 138.56 ms`; `BR: 108.5 -> 173.0 ms`).
3. **Counterbalanced 8-Trial ABBA Runway Validation ([`runway_abba_summary.json`](../data/mitigation_suite/runway_abba_summary.json)):**
   - Re-evaluated Arm 3 vs. Arm 4 across all 4 seeds (`~observer_use_post_clamp=True`, unclipped rear swing `BR [345, 536]` / `BL [464, 620]`, `trot_duty_factor=0.60`, zeroed yaw trims, matched start voltage $p=0.566$).
   - Rear pinning dropped to `55.96%–56.62%`, rear FK foot excursion recovered to `2.55–2.63 cm`, and observer-vs.-post-clamp MAE dropped to `1.14°–1.24°` (Arm 3) / `2.35°–2.52°` (Arm 4), confirming no statistically significant Arm 3 vs. Arm 4 difference ($p \ge 0.44$ across all metrics).

   | Metric (Steps 61–400, $N=4$ Seeds) | Arm 3 (`nominal_1st_order`) | Arm 4 (`calibrated_2nd_order`) | Δ (%) | Paired $p$ |
   |:---|:---:|:---:|:---:|:---:|
   | **Action Rate $\|\Delta a\|$** | $0.718 \pm 0.129$ | $0.672 \pm 0.132$ | $-6.42\%$ | $0.569$ |
   | **All-12 $\|\Delta\mathrm{PWM}\|$ (PWM/step)** | $5.502 \pm 0.401$ | $5.760 \pm 0.460$ | $+4.70\%$ | $0.442$ |
   | **Roll RMS ($^\circ$)** | $6.888 \pm 0.442$ | $6.845 \pm 0.675$ | $-0.63\%$ | $0.920$ |
   | **Pitch RMS ($^\circ$)** | $12.359 \pm 0.743$ | $12.068 \pm 1.475$ | $-2.35\%$ | $0.772$ |
   | **$\|\text{Net Yaw}\|$ ($^\circ$)** | $16.18 \pm 6.52$ | $26.60 \pm 31.97$ | $+64.4\%$ | $0.617$ |

---

## 5. Planned External Ground-Truth & Output-Link Instrumentation

1. **Direct Output-Link Angles $q(t), \dot{q}(t)$:** `AS5600` (or `AS5048A`) 12-bit contactless magnetic encoders on the four-bar pivots of `FL_calf` (ID 6) and outlier `BR_calf` (ID 9) at `500–1000 Hz` without tapping the half-duplex servo bus.
2. **External Runway Ground Truth:** Overhead tripod `1080p @ 60/120 fps` (`EIS OFF`, PTS timestamps via `ffprobe`) tracking `tag36h11` AprilTags (torso + floor `0 m / 4 m` scale markers) for true $\bar{v}_x$, $y(t)$, and $\psi_{\text{gt}}(t)$.
3. **3-Cycle Four-Bar Backlash Protocol:** Ready in [`scripts/mitigation/run_backlash_3cycle.py`](../scripts/mitigation/run_backlash_3cycle.py) (pending bench clinometer run).

