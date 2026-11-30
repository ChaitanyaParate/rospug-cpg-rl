# DATA/05 — Step 0 Actuator Characterisation

> **Hardware:** Hiwonder ROSpug (Jetson Nano + STM32, 12-DOF bus-servo quadruped)  
> **Collected via SSH:** `hiwonder@192.168.149.1` → rsync'd to PC  
> **Collector script:** [`scripts/benchmarks/h1_optical_delay_test.py`](../../scripts/benchmarks/h1_optical_delay_test.py)  
> **Analysis script:** [`scripts/paper/analyze_step0_duration_sweep.py`](../../scripts/paper/analyze_step0_duration_sweep.py)

---

## Directory Structure

```
DATA/05_step0_characterisation/
├── v0_pilot_test/          # 16 files — early dev/sanity checks (not in paper)
│   └── raw/
├── v1_calves_only/         # 160 files — original 4-calf sweep (initial P1 run)
│   └── raw/
└── v2_all12_servos/        # 480 files — canonical P1 dataset (all 12 servos)  ← USE THIS
    ├── raw/                # Flat: all 480 JSONL files
    ├── by_joint_type/
    │   ├── hips/           # 160 files (FL/FR/BL/BR × 4 durations × 2 dirs × 5 reps)
    │   ├── thighs/         # 160 files
    │   └── calves/         # 160 files
    └── by_leg/
        ├── FL/             # 120 files (hip + thigh + calf × 4 durations × 2 dirs × 5 reps)
        ├── FR/             # 120 files
        ├── BL/             # 120 files
        └── BR/             # 120 files
```

**Note:** `by_joint_type/` and `by_leg/` are symlinks into `raw/` — no file duplication.

---

## Datasets

| Version | N Files | Servos Covered | Date | Status |
|---------|---------|---------------|------|--------|
| `v0_pilot_test` | 16 | FL calves (4 durations, 1 rep) | 2026-10-27 | Dev only — exclude from paper |
| `v1_calves_only` | 160 | FL/FR/BL/BR calves (4 durations, 5 reps per dir) | 2026-10-27 | Superseded by v2 |
| **`v2_all12_servos`** | **480** | **All 12 servos** (hips+thighs+calves) | **2026-10-29** | **Canonical — use for paper** |

---

## Key Findings (v2 — 480 Trials)

**Global regression across all 12 servos:**

$$
t_{50\%}(D) = 58.95\,\text{ms} + 0.350 \cdot D \quad (R^2 = 0.454)
$$

| Metric | Value |
|--------|-------|
| Base transport dead time | **58.95 ms** (±1.2 ms across joint groups) |
| Ramp slope α | **0.350** → Branch 3 (Hybrid, 0.2 ≤ α < 0.4) |
| Motion onset | 39–47 ms (≈ 1 control step at 20 Hz) |
| 90% settle (D=50 ms nominal) | **107.47 ms** (≈ 2 control steps) |

Per joint group:

| Group | t₀ (ms) | α | R² |
|-------|---------|---|-----|
| Calves | 59.10 | 0.343 | 0.417 |
| Thighs | 59.96 | 0.333 | 0.485 |
| Hips | 57.78 | 0.374 | 0.468 |

**Conclusion (P1 Decision Tree → Branch 3):** The 50 ms control-step delay is a *hybrid* of ~45–50 ms transport dead time (inherent to the shared half-duplex UART bus) + 0.35×D firmware interpolation ramp. The causal attribution for the Arm 4 rationale is partially supported.

---

## File Naming Convention

```
step0_<LEG>_<JOINT>_d<DURATION>ms_<DIRECTION>_rep<N>.jsonl
      FL|FR|BL|BR
                 hip|thigh|calf
                             010|025|050|100
                                          neg|pos
                                                  01–05
```

Each JSONL contains:
- `_metadata`: joint, servo_id, duration, direction, amplitude, timestamps
- `telemetry`: ~500 Hz servo register poll over 350 ms window

---

## Provenance

```
Robot: hiwonder@192.168.149.1 (Jetson Nano, /dev/rrc UART)
Collection: python3 /home/hiwonder/pug/scripts/h1_optical_delay_test.py --joint ALL
Transfer:   rsync hiwonder@192.168.149.1:/home/hiwonder/pug/data/ data/from_robot_raw/
Organized:  python3 scripts/paper/organize_robot_data.py
```
