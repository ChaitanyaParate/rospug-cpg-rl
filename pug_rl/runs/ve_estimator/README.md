# SYNLOCO-VE: Neural Velocity Estimator
> **Archived run snapshot:** This page records one historical run or experiment; its settings and interpretation are not current operating instructions. Keep its measurements tied to the named artifacts, and consult the repository README plus the active source/configuration for current behavior.


**Goal:** Train a Multi-Layer Perceptron (MLP) to estimate the trunk linear velocity of the ROSpug from a 50-step history of proprioceptive sensors, replacing the drifting IMU integration in Gazebo/hardware deployments.
**Architecture:** 3-layer MLP (512 → 256 → 128) with ELU activations.
**Dataset:** 500,000 steps collected from the `mixed_phase5_cpg_v2` PPO policy.

## Model Details
- **Input Dimension:** 2,100 (50 steps × 42 proprioceptive features)
  - *Features per step:* Angular velocity (3), Gravity vector (3), Joint positions (12), Joint velocities (12), Command velocity (3), Previous action (9).
- **Output Dimension:** 3 (vx, vy, vz)
- **Parameters:** ~1.24 million (86% in the first linear layer due to the flattened 2,100-dim input).
- **Loss Function:** MSE Loss (Equation 13 in SYNLOCO-VE paper).
- **Optimization:** Adam optimizer, Cosine Annealing LR (`3e-4` → `1e-6`), Batch size 1024.

## Training Results
Training completed over 200 epochs using `train_ve.py`. The model fully converged around epoch 140.

- **Best Validation Loss (MSE):** `0.001048`
- **Mean Absolute Error (MAE) on 10k holdout samples:**
  - `vx`: 0.0129 m/s (1.29 cm/s) ✅
  - `vy`: 0.0117 m/s (1.17 cm/s) ✅
  - `vz`: 0.0119 m/s (1.19 cm/s) ✅

This achieves the sub-5 cm/s accuracy target required for stable deployment on the physical robot.

## Artifacts
- `ve_best.pt`: PyTorch state dictionary checkpoint (for evaluation and further training).
- `ve_best_scripted.pt`: TorchScript exported model (for C++ or ROS Python deployment without full PyTorch graph dependencies).
- `train_log.txt`: Standard output logs from the 200-epoch training run.
