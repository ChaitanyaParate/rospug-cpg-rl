# ROSPug Training & Deployment Artifact Contract (RSS 2027)

**Version:** 1.0.0  
**Effective Date:** 2026-10-28  
**Status:** Deployment reference; policy dimensions are checked at startup  

---

## 1. Scope & Objective

This document formalizes the exact numerical, dimensional, and kinematic contract between:
1. **Simulation Training (`rospug` / Isaac Lab / RSL-RL)**
2. **Isaac Lab ONNX export tooling**
3. **Hardware Deployment Node (`pug_bringup/scripts/pug_rl_node.py` on ROS Melodic)**

Any divergence in tensor dimensionality, joint indexing, phase encoding, or observation normalization constitutes a contract violation and must trigger an immediate fail-fast error during node initialization.

---

## 2. Tensor Dimensionality & Data Types

| Artifact | Input Shape | Output Shape | Data Type | ONNX Opset | Files Required |
|:---|:---|:---|:---|:---:|:---|
| **Locomotion Policy (`policy.onnx`)** | `[batch, 60]` | `[batch, 16]` | `float32` | 18 | `policy.onnx` and `policy.onnx.data` when external weights are used; `policy.pt` is a source checkpoint, not required for inference |
| **Velocity Estimator (`ve_best_scripted.onnx`)** | `[batch, 2700]` | `[batch, 3]` | `float32` | 18 | `ve_best_scripted.onnx` |

---

## 3. Observation Vector Layout (`obs` $\in \mathbb{R}^{60}$)

The 60-dimensional observation vector passed to `policy.onnx` is structured into eight distinct segments:

| Index Range | Dimension | Channel Name | Physical Source & Units | Training Representation (`rospug_env.py`) |
|:---|:---:|:---|:---|:---|
| `[0:3]` | 3 | **Velocity Command** | Commanded $(v_x, v_y, \omega_z)$ in body frame (m/s, rad/s) | `self._commands[:, :3]` |
| `[3:6]` | 3 | **Linear Velocity** | Estimated $(v_x, v_y, v_z)$ in body frame (m/s) | Commanded velocity proxy $v_x^\text{cmd}$ (aligned) or learned VE |
| `[6:9]` | 3 | **Angular Velocity** | Gyroscope body rates $(\omega_x, \omega_y, \omega_z)$ (rad/s) | `self._robot.data.root_ang_vel_b` (+ sensor noise) |
| `[9:12]` | 3 | **Projected Gravity** | Body-frame gravity unit vector $(g_x, g_y, g_z)$ | `quat_rotate_inverse(quat, [0, 0, -1])` |
| `[12:24]` | 12 | **Joint Positions** | Joint angles relative to default standing pose (rad) | `(joint_pos - default_joint_pos)` in Isaac Lab leg order |
| `[24:36]` | 12 | **Joint Velocities** | Actuator joint angular velocity (rad/s) | Filtered observer joint velocities |
| `[36:52]` | 16 | **Previous Action** | Policy network action from previous control step | Stored 16-dim action vector from $t-1$ |
| `[52:60]` | 8 | **CPG Phases** | Sin/Cos thigh phase encodings for 4 legs | $[\sin(\theta_i), \cos(\theta_i)]$ for $i \in [0, 1, 2, 3]$ |

### 3.1 Leg and Joint Ordering Convention
Joint vectors (indices `[12:24]` and `[24:36]`) strictly adhere to the Isaac Lab articulated joint order:
The deployment node uses the same type-grouped order for joint observations as `JOINT_IDX`:
1. `LF_hip` (index 0)
2. `LB_hip` (index 1)
3. `RF_hip` (index 2)
4. `RB_hip` (index 3)
5. `LF_thigh` (index 4)
6. `LB_thigh` (index 5)
7. `RF_thigh` (index 6)
8. `RB_thigh` (index 7)
9. `LF_calf` (index 8)
10. `LB_calf` (index 9)
11. `RF_calf` (index 10)
12. `RB_calf` (index 11)

---

## 4. Velocity Estimator (VE) History & Contract

The neural Velocity Estimator reconstructs trunk linear velocity from a rolling window of proprioceptive history:
- **Observation Slice:** Proprioceptive frame `prop_frame` $\in \mathbb{R}^{54}$, corresponding exactly to policy observation slice `obs[6:60]`.
- **History Length:** $T = 50$ consecutive steps at 20 Hz (2.5 seconds total temporal window).
- **Flattened Input:** $[1, 50 \times 54] = [1, 2700]$ `float32`.
- **Network Output:** $[1, 3]$ representing $[v_x, v_y, v_z]$ in m/s.
- **Smoothing:** Evaluated outputs are filtered using an exponential moving average (EMA) with $\alpha = 0.40$:
  $$v_\text{smooth}^{(t)} = \alpha \cdot v_\text{raw}^{(t)} + (1 - \alpha) \cdot v_\text{smooth}^{(t-1)}$$
- **Deployment Control:**
  - `use_learned_ve:=false` (Default): Uses commanded forward velocity proxy ($v_x = v_x^\text{cmd}, v_y = 0, v_z = 0$) matching Isaac Lab training distribution.
  - `use_learned_ve:=true`: Runs neural ONNX inference over the history window.

---

## 5. Action Output & Kinematic Mapping (`action` $\in \mathbb{R}^{16}$)

The policy's 16 outputs are logits in four leg-ordered blocks (`LF, LB, RF, RB`):
- `[0:4]`: thigh amplitude, sigmoid-mapped to `[0.06, 0.35]` rad.
- `[4:8]`: signed hip amplitude, tanh-mapped to `[-0.20, 0.20]` rad.
- `[8:12]`: calf amplitude, sigmoid-mapped to `[0.25, 0.55]` rad for front legs and `[0.25, 0.45]` rad for rear legs.
- `[12:16]`: thigh offset, sigmoid-mapped to `[0, 0.20]` rad.

Deployment applies `tanh` to policy outputs before decoding these blocks, then combines the decoded parameters with CPG phases and calibrated per-servo PWM mappings. See `_decode_pmtg_action()` and `_action_to_pwm()` in `pug_rl_node.py` for the implementation.

---

## 6. Startup Fail-Fast Verification

The hardware deployment node (`pug_rl_node.py`) checks the policy input/output dimensions on initialization:
```python
_obs_dim = self._sess.get_inputs()[0].shape[1]
_act_dim = self._sess.get_outputs()[0].shape[1]
if _obs_dim != POLICY_OBS_DIM or _act_dim != POLICY_ACT_DIM:
    raise ValueError(
        f"[pug_rl] Artifact Contract Violation! Expected ONNX policy shape "
        f"([B, {POLICY_OBS_DIM}] -> [B, {POLICY_ACT_DIM}]), but loaded model has "
        f"input shape {self._sess.get_inputs()[0].shape} and output shape {self._sess.get_outputs()[0].shape}."
    )
```
If an exported policy has mismatched dimensions, initialization raises an error before the control loop can command servos. Other semantic details in this document are not all checked automatically and must remain synchronized with the training/export code.
