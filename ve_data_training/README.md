# Velocity-estimator data and training (archived workflow)

This directory contains legacy data-collection and model-training scripts for the SYNLOCO-VE velocity estimator. The notes below intentionally do not assert which estimator is currently active on the robot: that depends on the node configuration, installed model artifact, launch parameters, and startup log for the specific run.

## Source of truth

- Collection/training/export behavior: inspect `collect_ve_data_isaac.py`, `train_ve.py`, and their `--help` output.
- Runtime estimator selection and fallback: inspect `src/pug_bringup/scripts/pug_rl_node.py` and the selected launch file.
- Actual estimator used in a trial: retain the startup log and per-record estimator-source metadata with the hardware JSONL.

Historical scripts may expect particular checkpoint paths, observation layouts, data files, or dependencies. Confirm those against the current training checkpoint and node before collecting data or exporting a replacement. Do not treat a missing or historical ONNX file as proof of runtime behavior.
