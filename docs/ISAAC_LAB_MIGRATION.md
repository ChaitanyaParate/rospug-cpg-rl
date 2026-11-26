# Migration to Isaac Sim / Isaac Lab & Architecture Evolution

> **Decision date:** 29 August 2026 | **Status:** Migration complete  
> The active CPG-RL pipeline runs in **NVIDIA Isaac Lab** (`16-dim` PMTG MLP policy, `60-dim` obs, `20 Hz` control) in the companion training repo [`rospug_isaac_lab`](https://github.com/ChaitanyaParate/rospug_isaac_lab). Legacy MuJoCo/SB3 code remains archived under [`pug_rl/`](../pug_rl/README.md).

---

## Why Isaac Sim over MuJoCo MJX

Before committing to Isaac Sim, **MuJoCo XLA (MJX)** was trialled for GPU parallelization and rejected due to compilation and fidelity trade-offs:

| Issue | MuJoCo MJX | Isaac Sim / Isaac Lab |
|---|---|---|
| **GPU env startup** | 2–40 min XLA JIT compile per session | Seconds — no JIT compilation |
| **Max env count (full fidelity)** | ~64 (OOM with full LiDAR + CPG) | Thousands — linear with VRAM |
| **LiDAR simulation** | Had to be mocked (stripped from XML) | Native RTX ray tracing, full 60-ray config |
| **API stability** | `jax.device_put_replicated` removed in JAX 0.4.30+ | Stable NVIDIA-maintained API |
| **CPG warmup** | Had to be removed from `reset()` to reduce compile time | Runs natively, no modification needed |
| **Physics rate** | Halved to `PHYS_HZ=200` to reduce XLA graph size | Full rate supported natively |
| **Contact model** | MuJoCo soft-constraint (same limitation as CPU MuJoCo) | PhysX 5 SDF solver — sharper contacts |
| **Actuator filter** | Manual `timeconst` approximation | `DCMotorActuator` / `ActuatorNetMLP` first-class config |

---

## Key Drivers for Moving from CPU MuJoCo to Isaac Sim

1. **PhysX 5 Contact Fidelity:** GPU rigid-body dynamics with position-based Signed Distance Field (SDF) contacts reduces foot-skating and soft-constraint bounce artifacts relative to CPU MuJoCo.
2. **Massive Native GPU Vectorization:** Thousands of parallel environments with full sensor suites and no XLA graph unrolling or JIT warmup overhead.
3. **Direct URDF $\to$ USD Pipeline:** Ingests [`isaac_sim_assets/pug.urdf`](../isaac_sim_assets/pug.urdf) directly with persistent USD caching.
4. **Declarative Domain Randomization (`EventManager`):** Native randomization over mass, CoM, ground friction, motor PD gains, and actuator latency.
5. **RTX-Based 2D LiDAR Simulation:** Physically accurate ray tracing matching Oradar MS200 FOV (`[-100°, +100°]`, `3.5 m` Stage 2B training parity) for obstacle avoidance.
6. **Native Actuator Modeling:** Supports `ActuatorNetMLP` trained on real Jetson telemetry alongside configurable 1st-order and calibrated 2nd-order software observers (`~observer_use_post_clamp = True`).

---

## Architecture Delta (Legacy MuJoCo $\to$ Isaac Lab)

| Component | Status |
|---|---|
| **CPG-RL Policy Architecture** | ✅ Unchanged — Coupled Hopf 12-oscillator CPG network |
| **Policy Network** | 🔄 Migrated to feedforward MLP for fast ONNX Runtime inference (`~0.34 ms` on Jetson Nano) |
| **Action Space** | 🔄 Expanded `9D → 16D` PMTG absolute amplitudes (`4×` thigh amp, `4×` signed hip, `4×` calf amp, `4×` thigh offset) |
| **Gait Configuration** | 🔄 Trained on pure **Trot** (`1.25 s` period, duty `0.66` on hardware) to remove walk/trot blend-state instability |
| **Actuator Model** | 🔄 Simulation uses `ActuatorNetMLP` / delay randomization; hardware supports `nominal_1st_order` ($\tau = 40\text{ ms}$) and `calibrated_2nd_order` ($\omega_n = 22.492\text{ rad/s}, \zeta = 0.889$) |
| **Observation Space** | 🔄 Expanded `53D → 60D` (includes `16-dim` previous action buffer and bilateral left-leg sign alignment) |
| **Reward Structure (Oct 2026)** | 🔄 Decoupled forward tracking ($X$) from lateral drift ($Y$), thigh lateral asymmetry penalty ($w=-8.0$), diagonal trot sync ($w=-1.2$), foot clearance ($w=+1.5$), and `pmtg_calf_amp_min = 0.38 rad` |

---

## Key Literature Foundations

| Reference | Contribution Applied Here |
|---|---|
| **Visual CPG-RL** (*Learning Central Pattern Generators for Visually-Guided Legged Locomotion*, `papers/`) | PMTG bounded absolute amplitude formulation (`[0.06, 0.35]` thigh, `[0.38, 0.46/0.75]` calf, `[-0.20, +0.20]` hip, `[0.0, 0.20]` thigh offset), warm-started Hopf CPG, exponential velocity-tracking kernel (`exp(-||err||^2 / 0.15)`), latency sensitivity checks |
| **SYNLOCO / SYNLOCO-VE** (`papers/`) | Hybrid CPG + RL locomotion framework and 3-layer MLP ELU neural velocity estimator (`ve_data_training/` $\to$ `ve_best_scripted.onnx`) |
| **Su et al. (2024)** (*Drones* 8, 323) | Coupled 12-oscillator Hopf quadruped phase network |
| **Sprowitz et al. (2018)** (*Oncilla Robot*, Frontiers) | AA-amp / ASL quadruped turning coordination |
| **Bellegarda & Ijspeert (2022)** (*IEEE RA-L*) | Direct RL modulation of CPG oscillator setpoints |

