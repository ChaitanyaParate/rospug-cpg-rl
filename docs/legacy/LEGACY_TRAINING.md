# Legacy Training & History

> **Note**: This documentation is preserved for historical and research purposes. The active architecture uses Isaac Lab and PMTG. See the main README.

# Legacy Docker-based MuJoCo/SB3 Training

<details>
<summary>▶ Legacy: Docker-based MuJoCo/SB3 training (archived)</summary>

```bash
# Build the training image (first time: ~15 min)
docker compose build rospug_train

# Start an interactive session
docker compose run --rm -w /root/pug_ws rospug_train bash

# Inside the container — headless MuJoCo gait visualiser
python3 src/pug_bringup/scripts/visualize_gaits.py --gait trot
python3 src/pug_bringup/scripts/visualize_gaits.py --gait trot --turn-strategy tank --turn-rate 1.0

# Train MLP from scratch (Stable-Baselines3)
python3 pug_rl/train_ppo.py --run-name my_run --timesteps 1000000

# Resume MLP from checkpoint
python3 pug_rl/train_ppo.py \
    --resume pug_rl/runs/mixed_phase8_gentle_highspeed/best_model \
    --timesteps 1000000 --run-name mixed_phase9 --lr 1e-5

# Train LSTM from scratch (sb3-contrib RecurrentPPO, 3M steps recommended)
python3 pug_rl/train_lstm.py \
    --run-name lstm_phase1_foundation --timesteps 3000000 --lr 2e-4

# Evaluate MLP
python3 pug_rl/eval_policy.py \
    --run pug_rl/runs/mixed_phase8_gentle_highspeed \
    --episodes 3 --vx 0.3 --vy 0.0 --yaw 0.0

# Evaluate LSTM (--recurrent required)
python3 pug_rl/eval_policy.py \
    --run pug_rl/runs/lstm_phase1_foundation \
    --episodes 3 --vx 0.3 --vy 0.0 --yaw 0.0 --recurrent

# TensorBoard
tensorboard --logdir pug_rl/runs --host 0.0.0.0 --port 6006
```

**Command velocity limits** (Phase 8 / LSTM Phase 1 — hardware-capped):

| Parameter | Min | Max | Note |
|---|---|---|---|
| `--vx` (forward) | −0.1 m/s | **+0.40 m/s** | Capped to 5.5 Hz servo bandwidth limit |
| `--vy` (lateral) | −0.1 m/s | +0.1 m/s | |
| `--yaw` (turn rate) | −0.4 rad/s | +0.4 rad/s | |

> `eval_policy.py` uses `--run <run_dir>` and auto-loads `best_model.zip` + `vecnormalize.pkl`. Add `--recurrent` for any LSTM checkpoint.

Available `--gait`: `trot`, `amble`, `walk`, `all` | `--turn-strategy`: `none`, `aa`, `asl`, `tank`
</details>

---

## Training History

### MLP Policy (PPO + MlpPolicy)

| Run | Cumul. Steps | Best Eval Reward | Avg Speed | Key Changes |
|---|---|---|---|---|
| `mixed_phase2_run1` | 1M | ~3,702 | ~0.06 m/s | Baseline mixed-gait blending |
| `mixed_phase2_run1_continued` | 2M | ~3,909 | ~0.08 m/s | Resume, no changes |
| `mixed_phase3_fast` | 3M | ~3,895 | ~0.08 m/s | CMD_VX → (−0.1, +0.6), W_FWD_VEL → 2.5 |
| `mixed_phase4_speed` | 4M | 3,889 ± 321 | ~0.10 m/s | σ=0.08→collapse at 2.15M; reverted to 0.15 |
| `mixed_phase5_cpg` | ~4.5M | — | — | Aborted — `--no-norm` stripped VecNormalize |
| `mixed_phase5_cpg_v2` | 6M | **4,059 ± 95** | **~0.12 m/s** | Trot 2 Hz, correct VecNorm resume, lr=5e-5 |
| `mixed_phase6_hw_sync` | 6.5M | ~2,182 | ~0.22 m/s | DR synced to hw_characterisation.json; latency (17–31 ms) |
| `mixed_phase7_highspeed` | 7M | ~1,800 | ~0.25 m/s | 30% high-speed curriculum — caused collapse at step 450k |
| `mixed_phase8_gentle_highspeed` | 7.5M | ~2,182 | ~0.22 m/s | 15% gentle curriculum; CMD_VX capped at 0.40 m/s |
| `ve_estimator` (SYNLOCO-VE) | — | val_loss=0.001048 | MAE vx=1.3 cm/s | 500k-step dataset, 200-epoch MLP training |

> **MLP best model:** `pug_rl/runs/mixed_phase8_gentle_highspeed/best_model.zip`  
> 100% survival at 0.22 m/s; fails above 0.40 m/s due to hardware actuator bandwidth (not an RL failure).

### LSTM Policy (RecurrentPPO + MlpLstmPolicy)

| Run | Steps | Best Eval Reward | Architecture | Key Changes |
|---|---|---|---|---|
| `lstm_phase1_foundation` | 500k | ~1,080 | LSTM(512)→FC(256)→FC(128) | Fresh training; interrupted, resumed on Kaggle GPU |
| `lstm_phase2` to `5` | +2.5M | — | same | Kaggle T4 GPU resume from phase 1 best_model |
| `lstm_phase6_foundation` | +448k | ~212 | same | Resolving asymmetric limp via penalty fixes; currently in early survival phase (~240 steps eval). |

> **LSTM current best (deployed on hardware):** `pug_rl/runs/lstm_phase1_foundation/best_model.zip`  
> 3 hardware runs completed. Robot walks for ~24–39s. Symmetric leg motion confirmed. IMU orientation feedback being fixed.

---

