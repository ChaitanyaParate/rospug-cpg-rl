# v44_cpg_only
> **Archived run snapshot:** This page records one historical run or experiment; its settings and interpretation are not current operating instructions. Keep its measurements tied to the named artifacts, and consult the repository README plus the active source/configuration for current behavior.


**Configuration:** `open_loop:=true`, CPG only.

### Logs
* `trot.jsonl` (~1,158 steps, 48s duration)
* `walk.jsonl` (~1,044 steps, 43s duration)

### Key Observations
* **Stable Hardware Telemetry:** These are clean, stable open-loop runs containing both trot and walk gaits using the finalized decoupled stance depth and corrected amplitude scaling.
* **Mechanical Drift:** A leftward drift was observed during both gaits. This is entirely normal for pure open-loop CPG control due to physical hardware asymmetries (e.g., uneven mass distribution, slight linkage tolerance differences, foot friction variation). 
* **Correction via RL:** This left drift will be actively corrected by the RL policy in closed-loop operation. The policy learns to output asymmetric `delta_hip` and `delta_thigh` actions to maintain a straight heading (yaw=0, vy=0) based on IMU velocity feedback.

### Usage
Because these logs contain highly stable physical ground locomotion data, they were copied to the `actuator_data/final_dataset` directory and converted via `collect_actuator_data.py --convert-jsonl` to be used in training the neural `ActuatorNetMLP`.
