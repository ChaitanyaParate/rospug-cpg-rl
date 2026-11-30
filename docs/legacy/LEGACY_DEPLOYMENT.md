# Legacy ROS Deployment (SB3 / MuJoCo)

> **Note**: This documentation is preserved for historical and research purposes. The active architecture uses PMTG absolute amplitude control. See the main README.

<details>
<summary>Legacy Direct Node Invocation</summary>

```bash
# Direct node invocation (old SB3 .zip model, 50 Hz, recurrent LSTM)
cd ~/pug/src/pug_bringup/scripts
~/rl_venv/bin/python pug_rl_node.py \
    _model_path:=best_model.zip \
    _recurrent:=true \
    _ctrl_hz:=50

# Hardware mode (non-recurrent MLP, old style):
~/rl_venv/bin/python pug_rl_node.py _model_path:=best_model.zip _recurrent:=true

# Gazebo simulation mode (old style):
~/rl_venv/bin/python pug_rl_node.py _model_path:=best_model.zip _recurrent:=true _sim:=true
```
</details>

> **Warning:** When starting the RL node on hardware, the robot will attempt to stand and walk immediately. Hold it suspended by the chassis when first testing, and lower it to the ground only after verifying the leg motions look correct.

### Observation Normaliser (`obs_stats.npz`)

The policy was trained with an `EmpiricalNormalization` wrapper that records the running mean and variance of every observation dimension. The hardware node applies the same normalisation at inference time:
```
obs_normalized = clip((obs - mean) / sqrt(var + 1e-8), -10.0, +10.0)
```
The file **must** be placed alongside `policy.onnx` in `src/pug_bringup/scripts/exported/` before each hardware run. Without it, the node will warn and run un-normalised (strongly discouraged — the policy will receive completely OOD inputs and output erratic actions).

**Regenerating after a new training run:**
```bash
# Extract the normaliser from the model checkpoint
source ~/isaacsim-env/bin/activate
python3 << 'EOF'
import torch, numpy as np
CKPT = "/path/to/logs/.../model_XXXX.pt"   # ← update to your checkpoint
OUT  = "src/pug_bringup/scripts/exported/obs_stats.npz"
ckpt = torch.load(CKPT, map_location='cpu', weights_only=False)
actor = ckpt['actor_state_dict']
mean = actor['obs_normalizer._mean'].numpy().astype(np.float32).squeeze()
var  = actor['obs_normalizer._var'].numpy().astype(np.float32).squeeze()
np.savez(OUT, mean=mean, var=var)
print(f"Saved {mean.shape[0]}-dim obs_stats to {OUT}")
EOF
```

> ⚠️ **Zero-variance dims (dims 1 & 2 — `vy` and `yaw_rate`):** These commands were always `0` during training (`DR_STAGE=0`, straight-line only), so their variance is `0.0`. The normaliser produces `(0−0)/√(0+1e-8) = 0.0` — safe when the command is zero. However, **if you ever command non-zero `vy` or `yaw_rate`, those observation dimensions will be heavily out-of-distribution** and the policy may behave erratically. A new training run with mixed heading/lateral commands is needed before non-zero `vy`/`yaw` can be safely used.

---

