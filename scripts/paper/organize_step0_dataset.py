#!/usr/bin/env python3
"""
scripts/organize_step0_dataset.py
=================================
Organizes the Step 0 duration sweep dataset collected across all 12 servos into
clean, hierarchical views (by joint type and by leg) and generates a complete
statistical summary table.
"""

import os
import glob
import shutil
import json

BASE_DIR = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "data", "step0_duration_sweep_all12"))
RAW_DIR = os.path.join(BASE_DIR, "raw")

def organize_dataset():
    files = sorted(glob.glob(os.path.join(RAW_DIR, "*.jsonl")))
    if not files:
        # Check if files are directly in BASE_DIR
        files = sorted(glob.glob(os.path.join(BASE_DIR, "*.jsonl")))
        if files:
            os.makedirs(RAW_DIR, exist_ok=True)
            for f in files:
                shutil.move(f, os.path.join(RAW_DIR, os.path.basename(f)))
            files = sorted(glob.glob(os.path.join(RAW_DIR, "*.jsonl")))

    print(f"Found {len(files)} raw JSONL files to organize in {RAW_DIR}")

    # Subdirectories
    by_type = {
        "hip": os.path.join(BASE_DIR, "by_joint_type", "hips"),
        "thigh": os.path.join(BASE_DIR, "by_joint_type", "thighs"),
        "calf": os.path.join(BASE_DIR, "by_joint_type", "calves"),
    }
    by_leg = {
        "FL": os.path.join(BASE_DIR, "by_leg", "FL"),
        "FR": os.path.join(BASE_DIR, "by_leg", "FR"),
        "BL": os.path.join(BASE_DIR, "by_leg", "BL"),
        "BR": os.path.join(BASE_DIR, "by_leg", "BR"),
    }

    for d in list(by_type.values()) + list(by_leg.values()):
        os.makedirs(d, exist_ok=True)
        # Clear existing symlinks
        for item in glob.glob(os.path.join(d, "*.jsonl")):
            if os.path.islink(item) or os.path.isfile(item):
                os.remove(item)

    for fpath in files:
        fname = os.path.basename(fpath)
        # Inspect metadata
        with open(fpath, "r") as f:
            first_line = f.readline()
            meta = json.loads(first_line).get("_metadata", {})
            joint = meta.get("joint", "")
            jtype = meta.get("joint_type", "")

        # Determine leg
        leg = None
        for l in ["FL", "FR", "BL", "BR"]:
            if fname.startswith(f"step0_{l}_") or f"_{l}_" in fname:
                leg = l
                break

        # Determine type
        if not jtype:
            if "hip" in fname.lower(): jtype = "hip"
            elif "thigh" in fname.lower(): jtype = "thigh"
            elif "calf" in fname.lower() or leg: jtype = "calf"

        # Create relative symlinks
        if jtype in by_type:
            target_type_link = os.path.join(by_type[jtype], fname)
            rel_src = os.path.relpath(fpath, by_type[jtype])
            if not os.path.exists(target_type_link):
                os.symlink(rel_src, target_type_link)

        if leg in by_leg:
            target_leg_link = os.path.join(by_leg[leg], fname)
            rel_src = os.path.relpath(fpath, by_leg[leg])
            if not os.path.exists(target_leg_link):
                os.symlink(rel_src, target_leg_link)

    print("Organization complete!")
    for jt, path in by_type.items():
        print(f"  {jt.capitalize()}s: {len(os.listdir(path))} symlinks")
    for lg, path in by_leg.items():
        print(f"  Leg {lg}: {len(os.listdir(path))} symlinks")

if __name__ == "__main__":
    organize_dataset()
