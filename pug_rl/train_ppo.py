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

import numpy as np
from stable_baselines3 import PPO
from stable_baselines3.common.callbacks import (
    CheckpointCallback,
    EvalCallback,
    CallbackList,
)
from stable_baselines3.common.env_checker import check_env
from stable_baselines3.common.env_util import make_vec_env
from stable_baselines3.common.vec_env import SubprocVecEnv, VecNormalize

sys.path.insert(0, os.path.dirname(__file__))
from pug_env import PugEnv

# ─────────────────────────────────────────────────────────────────────────────
# Defaults (override via CLI)
# ─────────────────────────────────────────────────────────────────────────────
TOTAL_TIMESTEPS = 1_000_000
N_ENVS          = 8          # reduced to prevent system RAM OOM (was 16)
N_STEPS         = 2048       # 8 * 2048 = 16,384 transitions per rollout
BATCH_SIZE      = 4096       # keeping batch size high for GPU
N_EPOCHS        = 10
GAMMA           = 0.99
GAE_LAMBDA      = 0.95
CLIP_RANGE      = 0.2
ENT_COEF        = 0.01       # small entropy bonus to encourage exploration
LR              = 3e-4
GAIT_BETA       = 1          # 1=Trot, 2=Amble, 3=Walk
SEED            = 42


def make_env(gait_beta: int, seed: int, domain_rand: bool = True, rank: int = 0):
    """Factory used by make_vec_env."""
    def _init():
        env = PugEnv(gait_beta=gait_beta, seed=seed + rank, domain_rand=domain_rand)
        return env
    return _init


def main():
    parser = argparse.ArgumentParser(description="ROSpug PPO training")
    parser.add_argument("--timesteps",  type=int,   default=TOTAL_TIMESTEPS,
                        help="Total env timesteps to train for")
    parser.add_argument("--n-envs",     type=int,   default=N_ENVS,
                        help="Number of parallel environments")
    parser.add_argument("--gait",       type=int,   default=GAIT_BETA,
                        choices=[1, 2, 3], help="CPG gait beta (1=Trot)")
    parser.add_argument("--run-name",   type=str,   default=None,
                        help="Run name (default: gait<N>_<timestamp>)")
    parser.add_argument("--resume",     type=str,   default=None,
                        help="Path to a saved model zip to resume training from")
    parser.add_argument("--no-norm",    action="store_true",
                        help="Disable VecNormalize (obs + reward normalisation)")
    parser.add_argument("--eval-envs",  type=int,   default=2,
                        help="Parallel envs for EvalCallback")
    parser.add_argument("--seed",       type=int,   default=SEED)
    parser.add_argument("--lr",         type=float, default=LR,
                        help="Learning rate (e.g. 3e-4 for Phase 1, 1e-4 for Phase 2)")
    args = parser.parse_args()

    gait_names = {1: "trot", 2: "amble", 3: "walk"}
    run_name   = args.run_name or f"{gait_names[args.gait]}_phase1_{int(time.time())}"
    run_dir    = os.path.join("pug_rl", "runs", run_name)
    os.makedirs(run_dir, exist_ok=True)

    print("=" * 60)
    print(f"  ROSpug PPO Training")
    print(f"  Run:        {run_name}")
    print(f"  Gait:       {gait_names[args.gait]} (beta={args.gait})")
    print(f"  Timesteps:  {args.timesteps:,}")
    print(f"  Envs:       {args.n_envs} training  +  {args.eval_envs} eval")
    print(f"  VecNorm:    {not args.no_norm}")
    print(f"  Output:     {run_dir}/")
    print("=" * 60)

    # ── Quick sanity check on a single env before spawning workers ────────────
    print("\n  [1/4] Env sanity check ...")
    check_env(PugEnv(gait_beta=args.gait, seed=args.seed, domain_rand=False),
              warn=True)
    print("        PASSED")

    # ── Training envs ─────────────────────────────────────────────────────────
    print("  [2/4] Creating training envs ...")
    train_env = make_vec_env(
        make_env(args.gait, args.seed, domain_rand=True),
        n_envs=args.n_envs,
        vec_env_cls=SubprocVecEnv,
    )
    if not args.no_norm:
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
        make_env(args.gait, args.seed + 1000, domain_rand=False),
        n_envs=args.eval_envs,
        vec_env_cls=SubprocVecEnv,
    )
    if not args.no_norm:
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
    )
    callbacks = CallbackList([checkpoint_cb, eval_cb])

    # ── Model ─────────────────────────────────────────────────────────────────
    print("  [4/4] Building model ...")
    if args.resume:
        print(f"        Resuming from: {args.resume}")
        model = PPO.load(
            args.resume,
            env=train_env,
            device="cuda",
            tensorboard_log=os.path.join("pug_rl", "runs"),
            custom_objects={"learning_rate": args.lr}
        )
        model.set_env(train_env)
    else:
        model = PPO(
            policy="MlpPolicy",
            env=train_env,
            n_steps=N_STEPS,
            batch_size=BATCH_SIZE,
            n_epochs=N_EPOCHS,
            gamma=GAMMA,
            gae_lambda=GAE_LAMBDA,
            clip_range=CLIP_RANGE,
            ent_coef=ENT_COEF,
            learning_rate=args.lr,
            verbose=1,
            seed=args.seed,
            device="cuda",
            tensorboard_log=os.path.join("pug_rl", "runs"),
            policy_kwargs=dict(
                net_arch=dict(pi=[256, 256], vf=[256, 256]),
                # MLP over flat 64-dim obs:
                #   52-dim proprioception + 12-dim LiDAR (min of 5 sub-rays/sector)
                #   + 8-dim CPG phase. OBS_DIM unchanged; sub-ray pooling is
                #   internal to PugEnv._process_lidar.
            ),
        )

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


if __name__ == "__main__":
    main()
