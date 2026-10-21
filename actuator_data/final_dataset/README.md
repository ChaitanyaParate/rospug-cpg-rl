# Final Actuator-Net Dataset

> **Archived dataset description:** This documents a collected dataset and an earlier training recipe, not the active Isaac Lab actuator configuration or a validated current model. Verify the dataset files, labels, split, checkpoint, and active `ActuatorNetMLPCfg` before using or citing it. The current training source and saved run configuration are authoritative.

This directory contains the finalized, highly characterized data used to train the `ActuatorNetMLP` (the 3-layer neural network replacing the implicit PD model in Isaac Lab). The network maps a 2D input `[q_err, dq_act]` to a 1D torque demand.

### Contents (Total: 9,042 steps)

**1. Active Suspended Sweeps**
* `actuator_dataset_merged_corrected.json` (7,200 steps)
* Collected using `collect_actuator_data.py --joint`. 
* The robot was suspended in the air. Each of the 12 joints was isolated and excited with a chirp (0.5-4Hz), step, and noise signal while the other 11 were held unpowered.
* Captures pure servo bandwidth, hysteresis, and lag limits independent of ground friction.

**2. Ground Locomotion Logs**
* `trot.jsonl` & `walk.jsonl` -> converted to `trot_dataset.json` (979 steps) and `walk_dataset.json` (863 steps).
* Collected using standard `pug_rl_node.py` running in open-loop `v44_cpg_only` hardware trials on the floor.
* Converted via `collect_actuator_data.py --convert-jsonl`, applying the exact cubic-polynomial linkage inversions for true physical angle readings.
* Captures the critical physics of gravity compensation, mechanical cross-talk through the chassis, and foot-ground friction.

### Training Usage
Point `train_actuator_net.py` at all three of the JSON datasets to train a unified network capable of handling both high-frequency corrective actions and sustained load-bearing locomotion.
