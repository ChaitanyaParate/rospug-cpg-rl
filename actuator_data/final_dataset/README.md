# Final Actuator Dataset

**Source:** `actuator_dataset_merged_corrected_v6.json` (collected 2026-08-14)  
**Status:** ✅ All 12 joints clean — ready for Actuator-Net training

## File

| File | Description |
|---|---|
| `actuator_dataset.json` | Training-ready merged + offset-corrected dataset |

## Dataset Schema

```python
{
  "joints":          List[str],          # 12 joint names in canonical order
  "time":            List[float],        # (7200,) absolute timestamps (s)
  "q_des":           List[List[float]],  # (7200, 12) commanded joint angles (rad)
  "q_act":           List[List[float]],  # (7200, 12) measured joint angles (rad, offset-corrected)
  "dq_act":          List[List[float]],  # (7200, 12) measured joint velocities (rad/s)
  "voltage":         List[float],        # (7200,) bus voltage (mV)
  "neutral_offsets": List[float],        # (12,) physical rest positions subtracted from q_act
}
```

## Stats

| Property | Value |
|---|---|
| Total steps | 7200 (600 per joint × 12 joints) |
| Duration | 240.9 s |
| Effective Hz | 29.9 Hz |
| Dead joints | **0 / 12** |
| Global MAE | **0.1837 rad (10.52°)** |
| NaN / Inf | 0 |
| Voltage min / mean | 10.36 V / 10.76 V |

## Joint Order (canonical)

```
Index:  0        1         2        3        4         5
Joint:  FR_hip   FR_thigh  FR_calf  FL_hip   FL_thigh  FL_calf

Index:  6        7         8        9        10        11
Joint:  BR_hip   BR_thigh  BR_calf  BL_hip   BL_thigh  BL_calf
```

## Neutral Offsets (physical rest positions)

These were subtracted from `q_act` during the merge step. To get absolute joint angles on the hardware, add them back.

> **⚠️ CRITICAL:** Do **NOT** add these to `default_joint_pos` in `rospug_env_cfg.py` (Isaac Lab)! The simulated URDF has perfect geometry where `0.0` is exactly straight. These measured offsets are physical servo horn assembly misalignments unique to the real robot. You must only apply them (subtract them) in `pug_rl_node.py` on the Jetson Nano so the hardware behaves identically to the `0.0`-centered simulation.

| Joint | Offset (rad) | Offset (°) |
|---|---|---|
| FR_hip | -0.4147 | -23.8° |
| FR_thigh | +0.0063 | +0.4° |
| FR_calf | -0.1005 | -5.8° |
| FL_hip | +0.4147 | +23.8° |
| FL_thigh | -0.0063 | -0.4° |
| FL_calf | -0.1047 | -6.0° |
| BR_hip | -0.4231 | -24.2° |
| BR_thigh | +0.0063 | +0.4° |
| BR_calf | +0.1047 | +6.0° |
| BL_hip | +0.4273 | +24.5° |
| BL_thigh | -0.0063 | -0.4° |
| BL_calf | +0.1005 | +5.8° |

## Loading the Dataset

```python
import json
import numpy as np

with open("actuator_dataset.json") as f:
    d = json.load(f)

t       = np.array(d["time"])            # (7200,)
offsets = np.array(d["neutral_offsets"]) # (12,)
q_des   = np.array(d["q_des"]) - offsets # (7200, 12) — MUST subtract offsets to match q_act!
q_act   = np.array(d["q_act"])           # (7200, 12) — already offset-corrected in JSON
dq_act  = np.array(d["dq_act"])          # (7200, 12)

# Actuator-Net input:  [q_des[t], q_act[t], dq_act[t]]  → shape (7200, 36)
# Actuator-Net target: q_act[t+1]                        → shape (7200, 12)

X = np.concatenate([q_des, q_act, dq_act], axis=1)   # (7200, 36)
Y = np.roll(q_act, -1, axis=0)                        # shift by 1 step
X, Y = X[:-1], Y[:-1]                                 # drop last step
```

## Notes

- Both `q_act` and `q_des` (after applying the subtraction above) are **offset-corrected**. Zero means the joint is exactly at its physical stable-stand resting position.
- The dataset is collected sequentially: 600 steps per joint × 12 joints. Only the active joint is excited; the other 11 remain at their rest positions.
- `dq_act` is computed as `(q_act[t] - q_act[t-1]) / dt_actual`. There may be small transient spikes at the boundaries between joint sweeps (every 600 steps).
- Full collection process history: `actuator_data/actuator_data_collection.md`
