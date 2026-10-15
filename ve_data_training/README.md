# SYNLOCO-VE (Velocity Estimator) Training Pipeline

This directory contains the data collection and training scripts for the SYNLOCO-VE neural velocity estimator, which replaces the need for a hardware motion capture system or unreliable IMU double-integration on the physical robot.

> **Deployment artifact status (2026-10-13):** The deployment working tree currently has deletions for `src/pug_bringup/scripts/exported/ve_best_scripted.onnx` and `.onnx.data` (the files remain in repository history). The ROS node falls back to its IMU-based velocity estimate when the configured ONNX path is missing. Before relying on this pending deletion, confirm the desired artifact is present on the target robot and check its startup log; do not claim ONNX VE was used unless the log confirms it.

## Overview

The velocity estimator is a 3-layer MLP (`512 -> 256 -> 128` with ELU activations) that predicts the robot's base linear velocity (`vx, vy, vz`) directly from a history window of proprioceptive observations (IMU + joint states).

### Pipeline Steps

1. **Data Collection (`collect_ve_data_isaac.py`)**
   - Runs the trained RSL-RL policy in the Isaac Lab simulation.
   - Records the robot's true linear velocity and the corresponding 50-step history of proprioceptive observations.
   - Saves the collected data as large numpy arrays (`X_train.npy` and `Y_train.npy`).

2. **Model Training (`train_ve.py`)**
   - Loads the collected numpy dataset entirely into RAM.
   - Uses a custom fast tensor-slicing data loader to saturate the GPU without Python loop overhead.
   - Trains the MLP using PyTorch with a Cosine Annealing learning rate schedule.
   - Exports the best model to both TorchScript (`.pt`) and ONNX (`.onnx`) formats for hardware deployment.

## Usage

### 1. Collect Data
Run the collection script by pointing it to your latest RSL-RL policy checkpoint:
```bash
python collect_ve_data_isaac.py --checkpoint /path/to/your/policy/model_XXXX.pt
```
*Note: This will generate `X_train.npy` and `Y_train.npy` in the `ve_dataset/` directory.*

### 2. Train the Estimator
Train the MLP on the collected dataset:
```bash
python train_ve.py --data_dir ve_dataset/
```
The script is optimized for massive throughput (Batch Size: 8192, TF32 enabled, in-memory slicing). It should complete 300 epochs in just a few minutes.

### 3. Deploy
The trained model weights are saved in the `runs/ve_estimator/` directory. 
To deploy to the hardware:
1. Take the exported `ve_best_scripted.onnx` file.
2. Copy it to your robot's `pug_bringup/scripts/exported/ve/` directory.

## Performance Notes (Optimizations)

If you modify the training script, be aware of two critical performance bottlenecks that were resolved in the current implementation:

1. **The SSD Disk Bottleneck (`mmap_mode="r"`)**
   - **Problem:** Using `np.load(mmap_mode="r")` maps the dataset to disk instead of RAM. With a batch size of 8,192, PyTorch attempted to read 8,192 tiny slices off the SSD one-by-one per step, pegging the disk at 100% and starving the GPU.
   - **Fix:** The dataset is now loaded entirely into system RAM (`np.load` without `mmap_mode`) and converted to PyTorch Tensors upfront, completely eliminating disk I/O during training.

2. **The Python Dataloader Bottleneck (`torch.utils.data.DataLoader`)**
   - **Problem:** PyTorch's default `DataLoader` uses a Python `for` loop to fetch individual items via `__getitem__`, appends them to a Python list, and calls `torch.stack()` to build the batch. Doing this 8,192 times per step pegged the CPU at 100% while the GPU sat idle (at ~11% utilization).
   - **Fix:** We bypassed `DataLoader` entirely by writing a custom `fast_dataloader` generator. It uses a single native C++ backend tensor slice (`dataset.X[batch_idx]`) to grab the entire 8,192-row batch at once, increasing training speed by orders of magnitude.

## File Structure
- `collect_ve_data_isaac.py`: Simulation rollout script for dataset generation.
- `train_ve.py`: PyTorch training script with optimized dataloading.
- `ve_dataset/`: Default output directory for the `.npy` datasets.
- `runs/ve_estimator/`: Default output directory for trained `.pt` and `.onnx` models.
