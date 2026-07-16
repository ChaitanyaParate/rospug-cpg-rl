"""
eval_policy.py — Evaluate a trained ROSpug PPO policy
======================================================
Loads best_model.zip (or any checkpoint) + vecnormalize.pkl and runs
a deterministic rollout inside PugEnv with real-time telemetry.

Usage (inside the rospug_train container):
    cd ~/pug_ws

    # Evaluate the best model from a run
    python3 pug_rl/eval_policy.py --run pug_rl/runs/trot_phase1_1783585022

    # Evaluate a specific checkpoint
    python3 pug_rl/eval_policy.py \\
        --model pug_rl/runs/trot_phase1_1783585022/checkpoints/ppo_pug_900000_steps \\
        --vecnorm pug_rl/runs/trot_phase1_1783585022/checkpoints/ppo_pug_vecnormalize_900000_steps.pkl

    # Fixed command velocity (no random resampling between episodes)
    python3 pug_rl/eval_policy.py --run pug_rl/runs/trot_phase1_1783585022 \\
        --vx 0.3 --vy 0.0 --yaw 0.0 --episodes 5
"""

import argparse
import os
import sys
import math
import time
import imageio

import numpy as np
from stable_baselines3 import PPO
from stable_baselines3.common.vec_env import DummyVecEnv, VecNormalize

sys.path.insert(0, os.path.dirname(__file__))
from pug_env import (
    PugEnv,
    OBS_RPY_START, OBS_ANGVEL_START, OBS_LINVEL_START,
    OBS_JPOS_START, OBS_LIDAR_START, OBS_CPG_START,
    OBS_CMD_START,
    CMD_VX_RANGE, CMD_VY_RANGE, CMD_YAW_RANGE,
    CTRL_HZ, MAX_STEPS,
)

# ─────────────────────────────────────────────────────────────────────────────
# Helpers
# ─────────────────────────────────────────────────────────────────────────────

RESET = "\033[0m"
GREEN = "\033[92m"
YELLOW = "\033[93m"
RED = "\033[91m"
CYAN = "\033[96m"
BOLD = "\033[1m"


def _colour(val: float, lo: float, hi: float) -> str:
    """Colour a float green/yellow/red based on how close it is to hi."""
    frac = (val - lo) / max(hi - lo, 1e-9)
    if frac >= 0.75:
        return GREEN
    elif frac >= 0.40:
        return YELLOW
    return RED


def _bar(val: float, lo: float, hi: float, width: int = 20) -> str:
    """ASCII progress bar."""
    filled = int(round(max(0.0, min(1.0, (val - lo) / max(hi - lo, 1e-9))) * width))
    return "[" + "█" * filled + "░" * (width - filled) + "]"


def print_header(run_name: str, model_path: str, n_episodes: int, cmd_vel):
    print("\n" + "═" * 64)
    print(f"  {BOLD}ROSpug Policy Evaluation{RESET}")
    print(f"  Run    : {run_name}")
    print(f"  Model  : {os.path.basename(model_path)}")
    print(f"  Episodes: {n_episodes}")
    cmd_str = ("random" if cmd_vel is None
               else f"vx={cmd_vel[0]:.2f}  vy={cmd_vel[1]:.2f}  yaw={cmd_vel[2]:.2f}")
    print(f"  Command: {cmd_str}")
    print("═" * 64 + "\n")


def print_step_telemetry(step: int, obs_raw: np.ndarray, action: np.ndarray,
                          reward: float, cum_reward: float, info: dict):
    """Print a compact one-line telemetry row every second (CTRL_HZ steps)."""
    roll  = math.degrees(obs_raw[OBS_RPY_START])
    pitch = math.degrees(obs_raw[OBS_RPY_START + 1])
    vx    = obs_raw[OBS_LINVEL_START]
    vy    = obs_raw[OBS_LINVEL_START + 1]
    cmd   = info.get("cmd_vel", np.zeros(3))
    lidar = obs_raw[OBS_LIDAR_START:OBS_CPG_START]
    z     = info.get("base_z", 0.0)

    # Velocity tracking error
    v_err = abs(cmd[0] - vx)
    v_col = GREEN if v_err < 0.05 else (YELLOW if v_err < 0.15 else RED)

    # Closest obstacle
    front_lidar = np.concatenate([lidar[:4], lidar[9:12]])  # front sectors
    closest = front_lidar.min()
    obs_col = RED if closest < 0.5 else (YELLOW if closest < 1.5 else GREEN)

    print(
        f"  [{CYAN}T={step * 1/CTRL_HZ:5.1f}s{RESET}]  "
        f"z={z:.3f}m  "
        f"roll={roll:+5.1f}°  pitch={pitch:+5.1f}°  "
        f"{v_col}vx={vx:+.2f}(cmd={cmd[0]:+.2f}){RESET}  "
        f"{obs_col}obs={closest:.1f}m{RESET}  "
        f"R={reward:+6.2f}  cumR={cum_reward:7.1f}"
    )


def print_episode_summary(ep: int, ep_steps: int, cum_reward: float,
                           terminated: bool, bx: float, by: float,
                           cmd_vel: np.ndarray, final_vel: np.ndarray):
    status = f"{RED}FELL{RESET}" if terminated else f"{GREEN}TIMEOUT (survived){RESET}"
    dist   = math.sqrt(bx**2 + by**2)
    v_err  = abs(cmd_vel[0] - final_vel[0])

    print("\n  " + "─" * 60)
    print(f"  {BOLD}Episode {ep} summary{RESET}")
    print(f"    Status       : {status}")
    print(f"    Steps        : {ep_steps} / {MAX_STEPS}  ({ep_steps / CTRL_HZ:.1f}s)")
    print(f"    Total reward : {cum_reward:.1f}")
    print(f"    Displacement : ({bx:.3f}, {by:.3f})  |d|={dist:.3f}m")
    print(f"    Cmd velocity : vx={cmd_vel[0]:+.2f}  vy={cmd_vel[1]:+.2f}  yaw={cmd_vel[2]:+.2f}")
    print(f"    Final vx err : {v_err:.3f} m/s  {'✓' if v_err < 0.1 else '✗'}")
    print("  " + "─" * 60 + "\n")


# ─────────────────────────────────────────────────────────────────────────────
# Main
# ─────────────────────────────────────────────────────────────────────────────

def main():
    parser = argparse.ArgumentParser(description="ROSpug policy evaluation")
    parser.add_argument("--run",      type=str, default=None,
                        help="Path to a run directory (loads best_model.zip + vecnormalize.pkl)")
    parser.add_argument("--model",    type=str, default=None,
                        help="Explicit path to a model zip (without .zip)")
    parser.add_argument("--vecnorm",  type=str, default=None,
                        help="Explicit path to vecnormalize.pkl")
    parser.add_argument("--episodes", type=int, default=3,
                        help="Number of evaluation episodes")
    parser.add_argument("--seed",     type=int, default=0)
    parser.add_argument("--vx",       type=float, default=None,
                        help="Fixed forward velocity command (default: random)")
    parser.add_argument("--vy",       type=float, default=None,
                        help="Fixed lateral velocity command")
    parser.add_argument("--yaw",      type=float, default=None,
                        help="Fixed yaw-rate command")
    parser.add_argument("--print-hz", type=int, default=1,
                        help="Telemetry print frequency in Hz (default: 1)")
    parser.add_argument("--video",    action="store_true",
                        help="Save a video of the first episode")
    parser.add_argument("--live",     action="store_true",
                        help="Launch the live 3D MuJoCo viewer")
    parser.add_argument("--recurrent", action="store_true",
                        help="Evaluate a RecurrentPPO (LSTM) model")
    args = parser.parse_args()

    # ── Resolve paths ─────────────────────────────────────────────────────────
    if args.run:
        model_path  = os.path.join(args.run, "best_model")
        vecnorm_path = os.path.join(args.run, "vecnormalize.pkl")
    elif args.model:
        model_path  = args.model
        vecnorm_path = args.vecnorm
    else:
        parser.error("Provide either --run or --model")

    if not os.path.exists(model_path + ".zip"):
        raise FileNotFoundError(f"Model not found: {model_path}.zip")

    use_vecnorm = (vecnorm_path is not None and os.path.exists(vecnorm_path))
    if not use_vecnorm:
        print(f"  [warn] vecnormalize.pkl not found — running without obs normalisation.")

    # Fixed command velocity (if all three specified)
    fixed_cmd = None
    if args.vx is not None and args.vy is not None and args.yaw is not None:
        fixed_cmd = np.array([args.vx, args.vy, args.yaw])

    run_name = os.path.basename(os.path.dirname(model_path)) if args.run else "manual"
    print_header(run_name, model_path, args.episodes, fixed_cmd)

    # ── Build env ─────────────────────────────────────────────────────────────
    def make():
        env = PugEnv(seed=args.seed, domain_rand=False)
        
        # Override the reset method to lock the command velocity
        original_reset = env.reset
        def locked_reset(*args_r, **kwargs_r):
            obs, info = original_reset(*args_r, **kwargs_r)
            if fixed_cmd is not None:
                env._cmd_vel = fixed_cmd.copy()
                # Update observation with the locked command
                obs[OBS_CMD_START:OBS_CMD_START+3] = fixed_cmd
            return obs, info
        
        env.reset = locked_reset
        return env

    vec_env = DummyVecEnv([make])

    if use_vecnorm:
        vec_env = VecNormalize.load(vecnorm_path, vec_env)
        vec_env.training = False      # freeze running stats
        vec_env.norm_reward = False   # raw reward for readability

    # ── Load model ────────────────────────────────────────────────────────────
    if args.recurrent:
        from sb3_contrib import RecurrentPPO
        model = RecurrentPPO.load(model_path, env=vec_env, device="cpu")
    else:
        model = PPO.load(model_path, env=vec_env, device="cpu")
    print(f"  Loaded model: {model_path}.zip")
    print(f"  Policy params: {sum(p.numel() for p in model.policy.parameters()):,}\n")

    # ── Rollout loop ──────────────────────────────────────────────────────────
    print_every = max(1, CTRL_HZ // args.print_hz)

    all_rewards = []
    all_lengths = []
    all_survived = []

    for ep in range(1, args.episodes + 1):
        print(f"  {BOLD}── Episode {ep}/{args.episodes} ──{RESET}")

        obs = vec_env.reset()
        cum_reward = 0.0
        ep_steps   = 0
        terminated_ep = False
        final_info = {}
        final_vel  = np.zeros(3)

        last_bx, last_by = 0.0, 0.0
        
        lstm_states = None
        episode_start = np.array([True])
        
        frames = []
        renderer = None
        viewer = None
        
        if args.video and ep == 1:
            try:
                import mujoco
                # Un-normalise obs for readability (get raw obs from underlying env)
                raw_env = vec_env.envs[0] if hasattr(vec_env, "envs") else vec_env
                renderer = mujoco.Renderer(raw_env._model, height=480, width=640)
            except Exception as e:
                print(f"  [warn] Could not initialize renderer: {e}")
                args.video = False
                
        if args.live:
            try:
                import mujoco.viewer
                raw_env = vec_env.envs[0] if hasattr(vec_env, "envs") else vec_env
                viewer = mujoco.viewer.launch_passive(raw_env._model, raw_env._data)
            except Exception as e:
                print(f"  [warn] Could not launch live viewer: {e}")
                args.live = False

        while True:
            if args.recurrent:
                action, lstm_states = model.predict(obs, state=lstm_states, episode_start=episode_start, deterministic=True)
                episode_start = np.array([False])
            else:
                action, _ = model.predict(obs, deterministic=True)
            obs, rewards, dones, infos = vec_env.step(action)

            # Un-normalise obs for readability (get raw obs from underlying env)
            raw_env = vec_env.envs[0] if hasattr(vec_env, "envs") else vec_env
            try:
                raw_obs = raw_env._get_obs()
            except AttributeError:
                # VecNormalize wraps; access the inner env
                raw_obs = vec_env.get_attr("_get_obs")[0]()

            reward     = float(rewards[0])
            done       = bool(dones[0])
            info       = infos[0]
            ep_steps  += 1
            cum_reward += reward
            final_info = info
            final_vel  = raw_obs[OBS_LINVEL_START:OBS_LINVEL_START + 3]
            
            # Save position before DummyVecEnv auto-resets on the final step
            if not done:
                try:
                    last_bx = float(raw_env._data.qpos[0])
                    last_by = float(raw_env._data.qpos[1])
                except AttributeError:
                    pass

            # Print telemetry at print_hz
            if ep_steps % print_every == 0:
                print_step_telemetry(ep_steps, raw_obs, action[0],
                                     reward, cum_reward, info)

            if renderer is not None:
                # Use the tracking camera defined in the model
                try:
                    renderer.update_scene(raw_env._data, camera="track")
                except ValueError:
                    renderer.update_scene(raw_env._data, camera=-1)
                frames.append(renderer.render())
                
            if viewer is not None:
                viewer.sync()
                # Enforce real-time display
                time.sleep(1.0 / CTRL_HZ)

            if done:
                terminated_ep = info.get("TimeLimit.truncated", False) is False \
                                and (info.get("base_z", 1.0) < 0.0)
                break

        # ── Episode summary ───────────────────────────────────────────────────
        cmd = final_info.get("cmd_vel", fixed_cmd if fixed_cmd is not None else np.zeros(3))
        survived = (ep_steps >= MAX_STEPS)
        print_episode_summary(ep, ep_steps, cum_reward,
                               terminated=not survived,
                               bx=last_bx, by=last_by,
                               cmd_vel=cmd, final_vel=final_vel)

        all_rewards.append(cum_reward)
        all_lengths.append(ep_steps)
        all_survived.append(survived)
        
        if renderer is not None and len(frames) > 0:
            vid_path = f"pug_rl/runs/{args.run.split('/')[-1] if args.run else 'manual'}_ep{ep}.mp4"
            print(f"  Saving video to {vid_path} ...")
            try:
                imageio.mimsave(vid_path, frames, fps=CTRL_HZ)
            except Exception as e:
                print(f"  [warn] Could not save video: {e}")
                
        if viewer is not None:
            viewer.close()

    # ── Aggregate summary ─────────────────────────────────────────────────────
    print("═" * 64)
    print(f"  {BOLD}Aggregate Results ({args.episodes} episodes){RESET}")
    print(f"  Survival rate : {sum(all_survived)}/{args.episodes} "
          f"({100 * sum(all_survived) / args.episodes:.0f}%)")
    print(f"  Mean reward   : {np.mean(all_rewards):.1f}  ±{np.std(all_rewards):.1f}")
    print(f"  Mean ep length: {np.mean(all_lengths):.0f} steps "
          f"({np.mean(all_lengths) / CTRL_HZ:.1f}s)")
    print("═" * 64 + "\n")

    vec_env.close()


if __name__ == "__main__":
    main()
