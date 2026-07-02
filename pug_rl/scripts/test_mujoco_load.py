#!/usr/bin/env python3
"""
test_mujoco_load.py
────────────────────
Loads pug_clean.urdf directly into MuJoCo and prints model info.

Prerequisites:
  /opt/rl_venv/bin/python pug_rl/scripts/fix_urdf_paths.py

Run:
  /opt/rl_venv/bin/python pug_rl/scripts/test_mujoco_load.py
"""

import mujoco
import numpy as np
import os

MODEL_PATH = "/root/pug_ws/pug_rl/models/pug_clean.urdf"


def main():
    if not os.path.exists(MODEL_PATH):
        raise FileNotFoundError(
            f"Clean URDF not found: {MODEL_PATH}\n"
            "Run first:\n"
            "  /opt/rl_venv/bin/python pug_rl/scripts/fix_urdf_paths.py"
        )

    print(f"Loading: {MODEL_PATH}")
    model = mujoco.MjModel.from_xml_path(MODEL_PATH)
    data  = mujoco.MjData(model)

    print("\n── Model Info ──────────────────────────────")
    print(f"  Bodies    : {model.nbody}")
    print(f"  Joints    : {model.njnt}")
    print(f"  DOFs      : {model.nv}")
    print(f"  Actuators : {model.nu}")
    print(f"  Geoms     : {model.ngeom}")

    print("\n── Joint Names ─────────────────────────────")
    for i in range(model.njnt):
        name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, i)
        print(f"  [{i:2d}] {name}")

    print("\n── Running 200 physics steps ───────────────")
    mujoco.mj_resetData(model, data)
    for _ in range(200):
        mujoco.mj_step(model, data)
    print(f"  Base height after 200 steps: {data.qpos[2]:.4f} m")
    print("  (Expected: robot falls to ground with no control)")

    print("\n✅ MuJoCo load successful!")
    print(f"\nThis is the model path to use in pug_env.py:\n  '{MODEL_PATH}'")


if __name__ == "__main__":
    main()
