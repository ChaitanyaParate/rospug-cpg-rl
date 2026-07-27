"""
train_ppo_mjx.py — PPO training entry point for ROSpug (MJX backend)
====================================================================
Trains a PPO policy on PugEnv using Brax and MuJoCo XLA (MJX).
Designed for execution on Kaggle T4 GPUs.
"""

import argparse
import os
import sys
import warnings
import logging
from datetime import datetime
import functools

# Suppress noisy warnings before any other imports
warnings.filterwarnings("ignore")
os.environ["TF_CPP_MIN_LOG_LEVEL"] = "3"
logging.getLogger("jax").setLevel(logging.ERROR)

# Force single-GPU: Brax's _unpmap assumes pmap over exactly 1 device
# (it does squeeze(axis=0), which fails if N_devices > 1 with JAX 0.11+)
os.environ["CUDA_VISIBLE_DEVICES"] = "0"
os.environ["XLA_PYTHON_CLIENT_MEM_FRACTION"] = "0.90"
os.environ["XLA_PYTHON_CLIENT_PREALLOCATE"] = "false"

import jax

# --- MONKEY PATCH JAX FOR BRAX COMPATIBILITY ---
if not hasattr(jax, 'device_put_replicated'):
    import numpy as _np
    def _device_put_replicated(x, devices):
        return jax.tree_util.tree_map(
            lambda arr: jax.device_put(
                _np.stack([_np.asarray(arr)] * len(devices)), devices[0]
            ),
            x
        )
    jax.device_put_replicated = _device_put_replicated
from brax import envs
from brax.training.agents.ppo import train as ppo
from brax.training.agents.ppo import networks as ppo_networks
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

sys.path.insert(0, os.path.dirname(os.path.dirname(__file__)))
from pug_env_mjx import PugEnvMJX

# Brax allows registering custom environments
envs.register_environment('pug_mjx', PugEnvMJX)

def main():
    parser = argparse.ArgumentParser(description="ROSpug PPO training with MJX")
    parser.add_argument("--timesteps", type=int, default=10_000_000, help="Total env timesteps")
    parser.add_argument("--n-envs",    type=int, default=64,          help="Number of parallel environments for MJX")
    parser.add_argument("--run-name",  type=str, default=None)
    parser.add_argument("--seed",      type=int, default=42)
    parser.add_argument("--lr",        type=float, default=3e-4)
    args = parser.parse_args()

    # Snap num_envs to a multiple of device_count so Brax doesn't assert
    device_count = jax.device_count()
    n_envs = (args.n_envs // device_count) * device_count
    n_envs = max(n_envs, device_count)

    run_name = args.run_name or f"mjx_ppo_{datetime.now().strftime('%Y%m%d_%H%M%S')}"
    run_dir = os.path.join("pug_rl", "runs", run_name)
    os.makedirs(run_dir, exist_ok=True)

    print("=" * 60)
    print(f"  ROSpug PPO Training (MJX Backend)")
    print(f"  JAX devices:  {device_count}")
    print(f"  Run:          {run_name}")
    print(f"  Timesteps:    {args.timesteps:,}")
    print(f"  Envs:         {n_envs} (vectorized on GPU)")
    print(f"  Output:       {run_dir}/")
    print("=" * 60)

    # NOTE: Pass the raw env — Brax's ppo.train handles vectorization internally.
    env = envs.create(env_name='pug_mjx', backend='mjx', domain_rand=True)

    # Brax asserts: batch_size * num_minibatches % num_envs == 0
    # So batch_size must equal (num_envs * unroll_length) // num_minibatches
    UNROLL_LENGTH   = 20
    NUM_MINIBATCHES = 8
    batch_size = (n_envs * UNROLL_LENGTH) // NUM_MINIBATCHES
    print(f"  Batch size:   {batch_size} (per minibatch)")

    # Define training function using Brax PPO
    train_fn = functools.partial(
        ppo.train,
        num_timesteps=args.timesteps,
        num_evals=20,
        reward_scaling=1.0,
        episode_length=750,
        normalize_observations=True,
        action_repeat=1,
        num_envs=n_envs,
        num_eval_envs=8,   # Keep eval footprint tiny to save VRAM
        unroll_length=UNROLL_LENGTH,
        num_minibatches=NUM_MINIBATCHES,
        num_updates_per_batch=10,
        discounting=0.99,
        learning_rate=args.lr,
        entropy_cost=0.01,
        batch_size=batch_size,
        network_factory=functools.partial(
            ppo_networks.make_ppo_networks,
            policy_hidden_layer_sizes=(256, 256),
            value_hidden_layer_sizes=(256, 256)
        ),
        seed=args.seed
    )

    times = [datetime.now()]
    xdata, ydata = [], []

    def progress(num_steps, metrics):
        times.append(datetime.now())
        xdata.append(num_steps)
        reward = metrics.get('eval/episode_reward', float('nan'))
        ydata.append(reward)
        elapsed = (times[-1] - times[0]).total_seconds()
        sps = num_steps / max(elapsed, 1)
        print(f"Step: {num_steps:>10,} | Reward: {reward:7.2f} | Speed: {sps:,.0f} steps/s")

    print("Compiling and starting training... (This may take a few minutes for XLA compilation)")
    make_inference_fn, params, metrics = train_fn(environment=env, progress_fn=progress)

    print(f"\nTraining completed in {times[-1] - times[0]}")

    # Save model parameters
    import pickle
    model_path = os.path.join(run_dir, "model_params.pkl")
    with open(model_path, "wb") as f:
        pickle.dump(params, f)
    print(f"Model saved to: {model_path}")

    # Plot reward curve
    if xdata:
        plt.figure()
        plt.plot(xdata, ydata)
        plt.xlabel("Timesteps")
        plt.ylabel("Eval Reward")
        plt.title("MJX PPO Training Curve")
        plt.tight_layout()
        plt.savefig(os.path.join(run_dir, "reward_curve.png"))
        print(f"Reward curve saved to: {run_dir}/reward_curve.png")

if __name__ == "__main__":
    main()
