# Pre-Hardware-Run Checklist — RSS 2027 Phase 3
**Status:** Ready to collect hardware data  
**Priority order is correct. All four items are load-bearing for the paper.**

---

## Honest assessment

### P1 — Step 0 timing validation 🟢 *COMPLETED across ALL 12 servos*

**Result:** Hybrid decomposition: $t_{50\%}(D) = 58.95\,\text{ms} + 0.350 \cdot D$ ($R^2 = 0.454$).
- Pure transport dead time: $t_0 = 58.95$~ms (uniform within $\pm 1.2$~ms across calves $59.10$, thighs $59.08$, hips $58.68$).
- Firmware ramp slope: $\alpha = 0.350$ falls in the hybrid regime ($0.2 \le \alpha < 0.4$).
- Status: Canonical dataset generated in `DATA/05_step0_characterisation/` (480 trials). Section 4.2 in paper updated with empirical model and analysis.

---

### P2 — Observer parameter reconciliation 🟢 *COMPLETED (Option B Evaluated & Validated)*

**Result:** Audited via `scripts/benchmarks/h2_reconcile_observer.py` -> `scripts/results/h2/observer_reconciliation_summary.json`.
- Provenance: Shared parameters ($\omega_n=22.492$~rad/s, $\zeta=0.889$) originate from FL Model C 5-fold cross-validation fit (commit `4026b01`).
- Option B held-out evaluation:
  - FL: $1.851^\circ \to 0.915^\circ$ (50.6% reduction, $p=0.0312$)
  - FR: $1.850^\circ \to 0.702^\circ$ (62.1% reduction, $p=0.0312$)
  - BL: $1.922^\circ \to 0.921^\circ$ (52.1% reduction, $p=0.0312$)
  - BR: $2.447^\circ \to 1.197^\circ$ (51.1% reduction, $p=0.0312$)
- Comparison with Option A: On FL, FR, BL, Option B matches per-calf accuracy within $\pm 0.02^\circ$. Per-calf provides an additional 16% reduction only on the BR outlier.
- Paper updated: Section 4.3 and Table III (Reconciliation Table) integrated. The reproducibility gap is closed without requiring multi-day retraining.

---

### P3 — Forward-velocity ground truth 🟡 *Same session as P4*

Primary outcome (forward-velocity MAE, 15% threshold) has never been measured.
Roll/pitch RMS are exploratory secondary metrics only.

**Minimum viable approach (30 min setup):**
- Place tape marks every 0.5 m along runway
- Film with phone, count crossings × 0.5 m ÷ elapsed_seconds = v_actual
- Report: mean actual velocity vs commanded 0.2 m/s
- Check: is Arm 4 within 15% of command? (0.17–0.23 m/s)

**Better option (1h setup, ArUco):**
- Use `scripts/benchmarks/validate_optical_vs_readback.py` camera setup (already calibrated)
- Mount ArUco marker on robot body, track position frame-by-frame
- Gives ±2% velocity accuracy, also records heading trajectory

---

### P4 — Reproducible trial protocol 🟡 *Enforce for every run from here forward*

**Problems with v154–v156:**
- v156a/b: robot repositioned mid-trial, IMU kept logging → yaw rate contaminated
- Different durations (30.4s vs 39.5/39.9s) → cross-condition comparison invalid
- Only seed s101 → no cross-seed evidence
- Initial heading not controlled or recorded

**Mandatory checklist before each trial:**
```
[ ] Robot at tape mark #0, heading within ±5° of centerline
[ ] Record initial_heading_deg from IMU at t=0
[ ] Fixed duration: 30.0s (600 steps) for ALL conditions — no exceptions
[ ] If robot reaches runway end before 30s → ABORT, reset, re-run
    Do NOT reposition mid-trial. Extend runway if needed.
[ ] Log label: arm_id / seed / trial_number / checkpoint_sha
[ ] Analyze only steps 20–600 (skip landing transient)
```

**Minimum credible evidence table:**

| Arm | Seeds | Runs/seed | Total |
|-----|-------|-----------|-------|
| Arm 1 (baseline) | ≥3 | ≥3 | ≥9 |
| Arm 4 (fully matched) | ≥3 | ≥3 | ≥9 |
| Arm 3 (plant delay only) | ≥2 | ≥2 | ≥4 |

ONNX checkpoints for 4 seeds × 4 arms already exported. You only need the trials.

---

## Recommended session order

```
Day 1 morning  (~2h): Step 0 sweep → analyze → decide on delay model (P1)
Day 1 afternoon (~2h): Observer reconciliation → option A or B → re-eval (P2)
Day 2 full day  (~6h): Hardware trials — fixed 30s, 3 seeds, tape markers (P3+P4)
```

**The paper cannot be submitted until P1 and P3 are done.**
P2 must be resolved before P4 to ensure what is deployed matches what is claimed.

---

## Infrastructure links

| Item | Path |
|------|------|
| Step 0 data collection | `scripts/benchmarks/h1_optical_delay_test.py` |
| Step 0 analysis | `scripts/paper/analyze_step0_duration_sweep.py` |
| Observer re-evaluation | `scripts/benchmarks/h2_evaluate_held_out.py` |
| Per-calf calibrated params | `scripts/results/h2/per_leg/{FL,FR,BL,BR}/calibrated_observer_params.json` |
| Arm 4 ONNX all seeds | `../rospug/logs/rsl_rl/rospug_phase2/arm4_seed*/exported/policy.onnx` |
| Hardware node | `src/pug_bringup/scripts/pug_rl_node.py` |
| Telemetry analyzer | `DATA/analyze_hardware_log_timing.py` |
