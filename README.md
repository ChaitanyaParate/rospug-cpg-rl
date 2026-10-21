# ROSpug hardware deployment

ROS package and hardware-inference code for the Hiwonder ROSpug 12-DOF quadruped. This repository deploys policies trained in the companion Isaac Lab repository at `/home/chaitanya/rospug`.

## Current deployment contract

- Control loop default: 20 Hz.
- Policy interface: 60 actor observations and 16 actions. The exported model must include the matching observation normalizer or be packaged with the exact normalizer state and matching runtime handling.
- Default trot period: 1.00 s, with duty factor 0.60 at `vx=0.20 m/s`; launch/runtime parameters can change these, so record their effective values for every run.
- Hardware command conversion, per-leg cubic calf mapping, PWM safety bounds, IMU conversion, estimator selection, and recovery behavior are defined in `src/pug_bringup/scripts/pug_rl_node.py` and the launch files. Those files—not historical run notes—are authoritative.
- Policy-loop servo readback is configurable and is not automatically equivalent to link-side ground truth. Check the startup log and effective runtime parameters before each trial.

The current code and the checkpoint being evaluated must be verified together. A matching action/observation shape alone does not establish that the checkpoint was trained with the same CPG, reward, actuator model, limits, or normalization. Store the deployment commit, training commit/config/seed, checkpoint and model hashes, launch arguments, estimator model/version, and hardware-run log together.

## Safe workflow

1. Review the active launch file and node parameters; do not rely on numeric PWM limits copied from archived run documentation.
2. Confirm servo IDs, neutral points, direction conventions, mechanical stops, and physical clearance with the robot supported before enabling gait motion.
3. Verify IMU units and roll/pitch directions, the selected velocity-estimator path, model load, observation/action dimensions, and loop timing in startup output.
4. Begin with a restrained command in a clear test area, an accessible stop, and a spotter. Stop if a knee contacts the floor, a servo stalls, the robot tips, or telemetry is implausible.
5. Keep raw logs and do not treat a single run or policy reward as evidence of repeatable hardware performance.

## Repository map

- `src/pug_bringup/scripts/pug_rl_node.py` — hardware policy, CPG, observations, IMU/velocity handling, PWM conversion and safety logic.
- `src/pug_bringup/launch/` — ROS launch defaults and runtime configuration.
- `hardware_run_log/` — dated hardware-run records; each entry is historical and describes only that trial.
- `DATA/` — calibration, experiment, analysis and paper-evidence records. `DATA/MISSING_DATA.md` tracks prospective study gaps, not completed results.
- `actuator_data/`, `ve_data_training/` — actuator/velocity-estimator artifacts and their provenance.
- `pug_rl/` — legacy MuJoCo/Stable-Baselines3 material; not the current Isaac Lab training pipeline.

## Training and research notes

Use `/home/chaitanya/rospug/README.md` for the current training interface. The deployment repository's archived READMEs, run summaries, and copied paper notes may contain obsolete settings or hypotheses; retain them as historical context, not as instructions or current specifications. For current values, inspect the active source and launch configuration.
