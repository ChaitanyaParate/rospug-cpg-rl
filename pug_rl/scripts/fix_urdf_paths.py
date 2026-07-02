#!/usr/bin/env python3
"""
fix_urdf_paths.py
─────────────────
Converts pug_raw.urdf (straight from xacro) into pug_clean.urdf that MuJoCo
can load directly via mujoco.MjModel.from_xml_path('pug_clean.urdf').

What this script does:
  1. Strips ROS-only elements MuJoCo rejects: <transmission>, <gazebo>, <material>
  2. Symlinks all .STL files from src/pug_description/meshes/ directly into
     pug_rl/models/ (MuJoCo's URDF loader strips all directory paths and looks
     for mesh basenames directly next to the URDF file).

NOTE: MuJoCo's <include> directive only works for MJCF-to-MJCF includes.
      A URDF must be loaded directly with from_xml_path(), not wrapped.

Run inside Docker:
  /opt/rl_venv/bin/python /root/pug_ws/pug_rl/scripts/fix_urdf_paths.py
"""

import re
import os

INPUT_URDF  = "/root/pug_ws/pug_rl/models/pug_raw.urdf"
CLEAN_URDF  = "/root/pug_ws/pug_rl/models/pug_clean.urdf"
MESH_DIR    = "/root/pug_ws/src/pug_description/meshes"        # real location
MODELS_DIR  = "/root/pug_ws/pug_rl/models"                    # where to place symlinks


def strip_ros_elements(content: str) -> str:
    """Remove elements MuJoCo doesn't understand."""

    # <transmission> — ros_control hardware interface (not needed for physics)
    content = re.sub(
        r'<transmission\b[^>]*>.*?</transmission>',
        '', content, flags=re.DOTALL
    )
    # <gazebo> — Gazebo-specific contact/physics params
    content = re.sub(r'<gazebo\b[^>]*/>', '', content)
    content = re.sub(
        r'<gazebo\b[^>]*>.*?</gazebo>',
        '', content, flags=re.DOTALL
    )
    # <material> top-level palette definitions and inline references
    content = re.sub(
        r'<material\b[^>]*>.*?</material>',
        '', content, flags=re.DOTALL
    )
    content = re.sub(r'<material\b[^>]*/>', '', content)

    return content


import glob

def create_mesh_symlinks():
    """Symlink all .STL files from MESH_DIR directly into MODELS_DIR."""
    stl_files = glob.glob(os.path.join(MESH_DIR, "*.STL")) + glob.glob(os.path.join(MESH_DIR, "*.stl"))
    count = 0
    for stl_file in stl_files:
        basename = os.path.basename(stl_file)
        symlink_path = os.path.join(MODELS_DIR, basename)
        if not os.path.exists(symlink_path):
            os.symlink(stl_file, symlink_path)
            count += 1
    print(f"  Created {count} symlinks to STL files in {MODELS_DIR}")


def main():
    if not os.path.exists(INPUT_URDF):
        raise FileNotFoundError(
            f"Raw URDF not found: {INPUT_URDF}\n"
            "Run first:\n"
            "  xacro src/pug_description/urdf/pug.urdf.xacro > pug_rl/models/pug_raw.urdf"
        )

    print(f"Reading: {INPUT_URDF}")
    with open(INPUT_URDF) as f:
        content = f.read()
    original_size = len(content)

    print("Stripping ROS-only elements...")
    n_trans = len(re.findall(r'<transmission\b', content))
    n_gaz   = len(re.findall(r'<gazebo\b', content))
    n_mat   = len(re.findall(r'<material\b', content))
    content = strip_ros_elements(content)
    print(f"  <transmission>: {n_trans}, <gazebo>: {n_gaz}, <material>: {n_mat}")

    print(f"Writing: {CLEAN_URDF}")
    os.makedirs(os.path.dirname(CLEAN_URDF), exist_ok=True)
    with open(CLEAN_URDF, "w") as f:
        f.write(content)
    print(f"  Size: {original_size} → {len(content)} bytes")

    print("Creating mesh symlinks...")
    create_mesh_symlinks()

    print("\n✅ Done. Load in MuJoCo with:")
    print(f"  mujoco.MjModel.from_xml_path('{CLEAN_URDF}')")


if __name__ == "__main__":
    main()
