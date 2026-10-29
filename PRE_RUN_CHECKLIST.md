# Pre-Hardware-Run Checklist — RSS 2027 Phase 3
**Status:** Ready to collect hardware data  
**Priority order is correct. All four items are load-bearing for the paper.**

---

## Honest assessment

### P1 — Step 0 timing validation 🔴 *Expanded across ALL 12 servos*

Every causal claim rests on the 50 ms offset being a transport delay.
If it is firmware movement-duration ramp (alpha ≥ 0.4 in the regression),
the simulation treatment is wrong and the Arm 4 rationale is invalid.

**Infrastructure ready for ALL 12 SERVOS:**
- `scripts/h1_optical_delay_test.py`   — data collection (supports `--joint ALL`, `CALVES`, `THIGHS`, `HIPS`, or individual joints)
- `scripts/analyze_step0_duration_sweep.py` — analysis + joint-group breakdown + decision tree

**Test conditions:**
```
D ∈ {10, 25, 50, 100} ms movement_duration
Amplitude: fixed ±0.10 rad step (±21 PWM ticks within safe soft clamps)
Servos: ALL 12 servos:
  - Calves (4-bar linkage): FL (ID 6), FR (ID 3), BR (ID 9), BL (ID 12)
  - Thighs (sagittal direct-drive): FL (ID 5), FR (ID 2), BR (ID 8), BL (ID 11)
  - Hips (lateral direct-drive): FL (ID 4), FR (ID 1), BR (ID 7), BL (ID 10)
Timestamp: monotonic on Jetson; high-rate ~500 Hz register readback for 350 ms window
```

**Decision tree:**
- alpha < 0.2  AND  t_transport ≥ 40 ms → pure transport delay → Arm 4 rationale stands
- alpha ≥ 0.4              → firmware ramp → retrain with duration-proportional delay
- 0.2 ≤ alpha < 0.4        → mixed → report honestly, do not claim causal attribution

**Time estimate:** ~2h hardware + 30 min analysis


---

### P2 — Observer parameter reconciliation 🔴 *Do before any new policy deployment*

Paper Table II MAE uses per-calf fits. Deployed observer uses ω_n=22.492, ζ=0.889
(provenance undocumented). BR per-calf fit is ω_n=13.68 — 65% lower than deployed.

**Pick one path and commit:**

**Option A — Per-calf observers (recommended)**
- Update `rospug_env_cfg.py` + `pug_rl_node.py` for 4×2 [wn, zeta] tensor
- Re-run held-out eval with per-calf params → verify MAE in paper matches deployment
- Retrain Arm 4 (~32h, queue ready)

**Option B — Adopt shared model, re-evaluate with it (fastest)**
- Keep 22.492/0.889 shared pair
- Re-run `h2_evaluate_held_out.py` using this pair on all 4 calves
- Update Table II to report shared-model MAE
- Document provenance of 22.492/0.889 via git log

```bash
# Quick check: shared model MAE on BR outlier
python3 scripts/h2_evaluate_held_out.py --leg BR --wn 22.492 --zeta 0.889
```

**Time estimate:** Option A ~2 days  |  Option B ~2 hours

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
- Use `scripts/validate_optical_vs_readback.py` camera setup (already calibrated)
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
| Step 0 data collection | `scripts/h1_optical_delay_test.py` |
| Step 0 analysis | `scripts/analyze_step0_duration_sweep.py` |
| Observer re-evaluation | `scripts/h2_evaluate_held_out.py` |
| Per-calf calibrated params | `scripts/results/h2/per_leg/{FL,FR,BL,BR}/calibrated_observer_params.json` |
| Arm 4 ONNX all seeds | `../rospug/logs/rsl_rl/rospug_phase2/arm4_seed*/exported/policy.onnx` |
| Hardware node | `src/pug_bringup/scripts/pug_rl_node.py` |
| Telemetry analyzer | `DATA/analyze_hardware_log_timing.py` |
