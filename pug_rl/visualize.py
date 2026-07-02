#!/opt/rl_venv/bin/python
# -*- coding: utf-8 -*-
"""
visualize.py
-------------
Opens the MuJoCo interactive viewer for the ROSpug robot.

Run inside Docker:
  export MUJOCO_GL=osmesa
  /opt/rl_venv/bin/python pug_rl/visualize.py

Controls in viewer:
  Right-click + drag  → rotate camera
  Scroll              → zoom
  Ctrl + right-click  → pan
  Space               → pause / resume
  Backspace           → reset simulation
"""

import os
import sys
import time
import mujoco
import mujoco.viewer

MODEL_PATH = os.path.join(os.path.dirname(__file__), "models", "pug_scene.xml")


def main():
    if not os.path.exists(MODEL_PATH):
        print(f"[ERROR] Model not found: {MODEL_PATH}")
        print("Expected file: pug_rl/models/pug_scene.xml")
        sys.exit(1)

    print(f"Loading model: {MODEL_PATH}")
    model = mujoco.MjModel.from_xml_path(MODEL_PATH)
    data  = mujoco.MjData(model)

    print(f"  Joints    : {model.njnt}")
    print(f"  Actuators : {model.nu}")
    print(f"  DOFs      : {model.nv}")
    print("\nOpening MuJoCo viewer...")
    print("Controls: Space=pause  Backspace=reset  Right-click+drag=rotate")

    with mujoco.viewer.launch_passive(model, data) as v:
        while v.is_running():
            mujoco.mj_step(model, data)
            v.sync()
            time.sleep(model.opt.timestep)   # real-time playback


if __name__ == "__main__":
    main()
