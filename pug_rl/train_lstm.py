"""
train_ppo.py — PPO training entry point for ROSpug
===================================================
Trains a PPO policy on PugEnv using Stable-Baselines3.

Usage (inside the rospug_train container):
    cd ~/pug_ws
    python3 pug_rl/train_ppo.py                          # default settings
    python3 pug_rl/train_ppo.py --timesteps 5_000_000   # longer run
    python3 pug_rl/train_ppo.py --gait 1 --run-name trot_phase1
    python3 pug_rl/train_ppo.py --resume pug_rl/runs/trot_phase1/best_model

TensorBoard:
    tensorboard --logdir pug_rl/runs --host 0.0.0.0 --port 6006
"""

import argparse
import os
import sys
import time
from typing import Callable

import numpy as np
from sb3_contrib import RecurrentPPO
from stable_baselines3.common.callbacks import (
    CheckpointCallback,
    EvalCallback,
    CallbackList,
    BaseCallback,
)
from stable_baselines3.common.env_checker import check_env
from stable_baselines3.common.env_util import make_vec_env
from stable_baselines3.common.vec_env import DummyVecEnv, SubprocVecEnv, VecNormalize

sys.path.insert(0, os.path.dirname(__file__))
from pug_env import PugEnv

# ─────────────────────────────────────────────────────────────────────────────
# Defaults (override via CLI)
# ─────────────────────────────────────────────────────────────────────────────
TOTAL_TIMESTEPS = 3_000_000
N_ENVS          = 4          # matches Kaggle's 4 CPU cores for optimal parallelisation
N_STEPS         = 256        # LSTM truncated BPTT sequence length (matches 5.1s wall-clock at 50Hz)
BATCH_SIZE      = 256        # LSTM uses smaller batches
N_EPOCHS        = 4          # LSTM gradient stability
GAMMA           = 0.99
GAE_LAMBDA      = 0.95
CLIP_RANGE      = 0.2
ENT_COEF        = 0.005       # lower entropy
LR              = 2e-4
# GAIT_BETA is no longer needed because PugEnv automatically instantiates both Trot and Walk CPGs
SEED            = 42

def linear_schedule(initial_value: float) -> Callable[[float], float]:
    """
    Linear learning rate schedule.
    :param initial_value: Initial learning rate.
    :return: schedule that computes current learning rate depending on remaining progress
    """
    def func(progress_remaining: float) -> float:
        return progress_remaining * initial_value
    return func

# Hardware reference: pug_rl/HW_CHARACTERISATION_README.md
# Key limits informing these defaults:
#   CTRL_HZ = 100 Hz          — achievable write rate (Test 1 ✓)
#   DR_LATENCY_RANGE = 17–31 ms — empirical RTT p5–p95 (Test 8)
#   Actuator BW = 5.5 Hz      — Bode -3dB, all joints unloaded (Test 6)
#   CPG sinusoids ≤1.5 Hz tracked faithfully on hardware; above this, lag >40°


import subprocess
from stable_baselines3.common.logger import configure

def make_env(seed: int, domain_rand: bool = True, rank: int = 0):
    """
    Factory used by make_vec_env.

    Hardware grounding (hw_characterisation.json):
      - Servo observation rate: 46.9 Hz (RTT-limited, Test 8)
      - Policy runs at 100 Hz in sim — builds latency headroom for hardware deployment
      - DR_LATENCY_RANGE = (17, 31) ms — empirical RTT p5–p95
      - Actuator -3dB bandwidth: 5.5 Hz (Test 6 Bode, all joints unloaded)
      - CPG gait sinusoids ≤1.5 Hz are tracked faithfully on hardware
    """
    def _init():
        env = PugEnv(seed=seed + rank, domain_rand=domain_rand)
        return env
    return _init

class VideoRecorderCallback(BaseCallback):
    """Captures a video of the policy at 50% training progress."""
    def __init__(self, run_dir: str, total_timesteps: int, verbose=0):
        super().__init__(verbose)
        self.run_dir = run_dir
        self.total_timesteps = total_timesteps
        self.halfway_done = False
        self.steps_this_run = 0
        
    def _on_step(self) -> bool:
        self.steps_this_run += self.training_env.num_envs
        if not self.halfway_done and self.steps_this_run >= self.total_timesteps * 0.5:
            self.halfway_done = True
            temp_model = os.path.join(self.run_dir, "halfway_model")
            self.model.save(temp_model)
            if self.verbose:
                print(f"\n  [Video] 50% training reached! Rendering halfway video in background...")
            
            # Save vecnormalize for eval script
            if hasattr(self.training_env, "save"):
                self.training_env.save(os.path.join(self.run_dir, "vecnormalize.pkl"))
            
            # Spawn video renderer in background so training isn't blocked
            subprocess.Popen([
                "python3", "pug_rl/eval_policy.py",
                "--model", temp_model,
                "--vecnorm", os.path.join(self.run_dir, "vecnormalize.pkl"),
                "--episodes", "1",
                "--vx", "0.3",
                "--recurrent",
                "--video"
            ])
        return True


class SaveVecNormalizeCallback(BaseCallback):
    """Saves vecnormalize.pkl alongside best_model.zip when EvalCallback triggers."""
    def __init__(self, save_path: str, verbose=0):
        super().__init__(verbose)
        self.save_path = save_path

    def _on_step(self) -> bool:
        if hasattr(self.training_env, "save"):
            self.training_env.save(os.path.join(self.save_path, "vecnormalize.pkl"))
            # Also save .npz for portable hardware deployment
            np.savez(
                os.path.join(self.save_path, "obs_stats.npz"),
                mean=self.training_env.obs_rms.mean,
                var=self.training_env.obs_rms.var,
                clip_obs=self.training_env.clip_obs,
                epsilon=self.training_env.epsilon
            )
        return True


def main():
    parser = argparse.ArgumentParser(description="ROSpug PPO training")
    parser.add_argument("--timesteps",  type=int,   default=TOTAL_TIMESTEPS,
                        help="Total env timesteps to train for")
    parser.add_argument("--n-envs",     type=int,   default=N_ENVS,
                        help="Number of parallel environments")
    parser.add_argument("--run-name",   type=str,   default=None,
                        help="Run name (default: gait<N>_<timestamp>)")
    parser.add_argument("--resume",     type=str,   default=None,
                        help="Path to a saved model zip to resume training from")
    parser.add_argument("--vecnorm",    type=str,   default=None,
                        help="Explicit path to vecnormalize.pkl to load when resuming "
                             "(default: auto-detected from --resume directory)")
    parser.add_argument("--no-norm",    action="store_true",
                        help="Disable VecNormalize (obs + reward normalisation)")
    parser.add_argument("--eval-envs",  type=int,   default=2,
                        help="Parallel envs for EvalCallback")
    parser.add_argument("--seed",       type=int,   default=SEED)
    parser.add_argument("--lr",         type=float, default=LR,
                        help="Learning rate (e.g. 3e-4 for Phase 1, 1e-4 for Phase 2)")
    args = parser.parse_args()

    # Resolve vecnormalize path: explicit --vecnorm wins, then auto-detect from --resume dir
    def _resolve_vecnorm_path() -> str | None:
        if args.vecnorm:
            return args.vecnorm
        if args.resume:
            candidate = os.path.join(os.path.dirname(args.resume), "vecnormalize.pkl")
            if os.path.exists(candidate):
                return candidate
        return None
    vecnorm_path = _resolve_vecnorm_path()

    run_name   = args.run_name or f"mixed_phase2_{int(time.time())}"
    run_dir    = os.path.join("pug_rl", "runs", run_name)
    os.makedirs(run_dir, exist_ok=True)

    print("=" * 60)
    print(f"  ROSpug PPO Training")
    print(f"  Run:        {run_name}")
    print(f"  Gait:       Mixed (Trot <-> Walk)")
    print(f"  Timesteps:  {args.timesteps:,}")
    print(f"  Envs:       {args.n_envs} training  +  {args.eval_envs} eval")
    print(f"  VecNorm:    {not args.no_norm}")
    print(f"  Output:     {run_dir}/")
    print("=" * 60)

    # ── Quick sanity check on a single env before spawning workers ────────────
    print("\n  [1/4] Env sanity check ...")
    check_env(PugEnv(seed=args.seed, domain_rand=False),
              warn=True)
    print("        PASSED")

    # ── Training envs ─────────────────────────────────────────────────────────
    print("  [2/4] Creating training envs ...")
    train_env = make_vec_env(
        make_env(args.seed, domain_rand=True),
        n_envs=args.n_envs,
        vec_env_cls=SubprocVecEnv,
    )
    if not args.no_norm:
        if vecnorm_path:
            print(f"        Loading VecNormalize stats from {vecnorm_path}")
            train_env = VecNormalize.load(vecnorm_path, train_env)
            train_env.training = True
            train_env.norm_reward = True
        else:
            train_env = VecNormalize(
                train_env,
                norm_obs=True,
                norm_reward=True,
                clip_obs=10.0,
                clip_reward=10.0,
                gamma=GAMMA,
            )

    # ── Eval envs (domain_rand=False for clean evaluation) ────────────────────
    print("  [3/4] Creating eval envs ...")
    eval_env = make_vec_env(
        make_env(args.seed + 1000, domain_rand=False),
        n_envs=args.eval_envs,
        vec_env_cls=DummyVecEnv,
    )
    if not args.no_norm:
        if vecnorm_path:
            eval_env = VecNormalize.load(vecnorm_path, eval_env)
            eval_env.training = False
            eval_env.norm_reward = False
        else:
            eval_env = VecNormalize(
                eval_env,
                norm_obs=True,
                norm_reward=False,    # don't normalise reward in eval
                training=False,
                clip_obs=10.0,
                gamma=GAMMA,
            )

    # ── Callbacks ─────────────────────────────────────────────────────────────
    checkpoint_cb = CheckpointCallback(
        save_freq=max(50_000 // args.n_envs, 1),
        save_path=os.path.join(run_dir, "checkpoints"),
        name_prefix="ppo_pug",
        save_vecnormalize=True,
    )
    eval_cb = EvalCallback(
        eval_env,
        best_model_save_path=run_dir,
        log_path=run_dir,
        eval_freq=max(20_000 // args.n_envs, 1),
        n_eval_episodes=10,
        deterministic=True,
        render=False,
        verbose=1,
        callback_on_new_best=SaveVecNormalizeCallback(save_path=run_dir)
    )
    video_cb = VideoRecorderCallback(
        run_dir=run_dir, 
        total_timesteps=args.timesteps,
        verbose=1
    )
    callbacks = CallbackList([checkpoint_cb, eval_cb, video_cb])

    # ── Model ─────────────────────────────────────────────────────────────────
    print("  [4/4] Building model ...")
    if args.resume:
        print(f"        Resuming from: {args.resume}")
        model = RecurrentPPO.load(
            args.resume,
            env=train_env,
            device="cuda",
            tensorboard_log=os.path.join("pug_rl", "runs"),
            custom_objects={"learning_rate": linear_schedule(args.lr)}
        )
        model.set_env(train_env)
    else:
        model = RecurrentPPO(
            policy="MlpLstmPolicy",
            env=train_env,
            n_steps=N_STEPS,
            batch_size=BATCH_SIZE,
            n_epochs=N_EPOCHS,
            gamma=GAMMA,
            gae_lambda=GAE_LAMBDA,
            clip_range=CLIP_RANGE,
            ent_coef=ENT_COEF,
            learning_rate=linear_schedule(args.lr),
            verbose=1,
            seed=args.seed,
            device="cuda",
            tensorboard_log=os.path.join("pug_rl", "runs"),
            policy_kwargs=dict(
                net_arch=dict(pi=[256, 128], vf=[256, 128]),
                lstm_hidden_size=512,
                n_lstm_layers=1,
                shared_lstm=False,
                enable_critic_lstm=True,
            ),
        )

    # ── Setup Text/CSV Loggers ────────────────────────────────────────────────
    # SB3 uses TensorBoard by default, but we also want a plain text log file
    # 'stdout' removed from formats to prevent Kaggle Notebook from crashing due to excessive log output
    new_logger = configure(run_dir, ["csv", "log", "tensorboard"])
    model.set_logger(new_logger)

    print(f"\n  Policy params : {sum(p.numel() for p in model.policy.parameters()):,}")
    print(f"  Device        : {model.device}")
    print(f"\n  Training for {args.timesteps:,} steps ...\n")

    # ── Train ─────────────────────────────────────────────────────────────────
    model.learn(
        total_timesteps=args.timesteps,
        callback=callbacks,
        tb_log_name=run_name,
        reset_num_timesteps=args.resume is None,
        progress_bar=True,
    )

    # ── Save final model ──────────────────────────────────────────────────────
    final_path = os.path.join(run_dir, "final_model")
    model.save(final_path)
    if not args.no_norm:
        train_env.save(os.path.join(run_dir, "vecnormalize.pkl"))
    print(f"\n  Saved final model → {final_path}.zip")

    train_env.close()
    eval_env.close()
    
    print(f"\n  [Video] 100% training reached! Rendering final video...")
    subprocess.Popen([
        "python3", "pug_rl/eval_policy.py",
        "--model", final_path,
        "--vecnorm", os.path.join(run_dir, "vecnormalize.pkl"),
        "--episodes", "1",
        "--vx", "0.3",
        "--recurrent",
        "--video"
    ]).wait()  # wait for final video to finish before exiting script


if __name__ == "__main__":
    main()
