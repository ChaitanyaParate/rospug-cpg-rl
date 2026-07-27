# MuJoCo XLA (MJX) Training Guide for ROSpug

This directory contains the JAX-native implementation of the ROSpug RL environment designed for extreme high-throughput training on Kaggle's T4 GPU (15.6 GB VRAM) using **Brax**.

## Quick Start (Kaggle Notebook)

1. **Install Dependencies:**
   ```bash
   pip install --upgrade "jax[cuda12]" flax
   pip install mujoco mujoco-mjx brax
   ```
2. **Run Training:**
   ```bash
   python pug_rl/train_ppo_mjx.py --timesteps 10000000 --n-envs 2048 --batch-size 4096
   ```

## Hardware Validation & MJX Fine-Tuning Guide

MuJoCo XLA (MJX) is a JAX re-implementation of MuJoCo. While it matches CPU MuJoCo very closely, the underlying contact solvers differ. MJX primarily uses the `cg` (Conjugate Gradient) or `newton` solvers, which can sometimes exhibit stiffer or "bouncier" contacts than the `pgs` solver on CPU.

Based on the empirical hardware data in `HW_CHARACTERISATION_README.md`, here is how you should fine-tune the contact parameters if the policy fails to transfer to the physical robot due to contact-dynamic gaps:

### 1. Contact Bounciness (`solref` / `solimp`)
If the physical robot is "squishier" or absorbs shock better than the MJX sim (due to the rubber feet or linkage backlash of 0.00168 rad on the calf), the policy might learn overly cautious stepping.
- **Action:** Open `models/pug_scene.xml`.
- Find the `<geom>` tags for the feet.
- Adjust `solref="timeconst dampratio"`. Increase the `timeconst` slightly (e.g., from `0.02` to `0.04`) to make the ground contact more compliant, matching the physical rubber deformation.

### 2. Solver Iterations (`iterations` / `ls_iterations`)
MJX is configured in `pug_env_mjx.py` to use `mjSOL_CG` with `iterations=50`.
- If the simulation diverges (legs explode) or contacts jitter excessively when transferring the policy back to the CPU renderer, **increase `ls_iterations`** (Line Search Iterations) from `10` to `20`. This costs GPU cycles but improves contact stability.

### 3. Friction and Torque Limits
The hardware stall torque is **2.94 Nm**, but it sags heavily under load (Voltage sag ~167 mV).
- **Action:** The torque penalty (`W_TORQUE` and `W_CALF_TORQUE`) is heavily weighted in `pug_env_mjx.py` to prevent the policy from exploiting superhuman stall torques. If the real robot jitters, increase `W_CALF_TORQUE` to penalize high-frequency servo demands.

### 4. Latency
The `DR_LATENCY_RANGE` is set to **(17, 31) ms**, accurately reflecting the UART bus RTT p5-p95. Since `train_ppo_mjx.py` runs natively on GPU, latency is simulated using a fixed-size ring buffer inside the JAX state `info["latency_buf"]`. No tuning is required here unless the firmware is updated.
