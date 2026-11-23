#!/usr/bin/env python3
"""
scripts/organize_robot_data.py
-------------------------------
Organizes ALL robot-pulled JSONL data from data/from_robot_raw/ into a
canonical DATA/05_step0_characterisation/ structure.

Directory layout after running:
  DATA/05_step0_characterisation/
  ├── v0_pilot_test/           # 16 files — early dev/test runs (not in paper)
  │   └── raw/
  ├── v1_calves_only/          # 160 files — original calf-only sweep
  │   └── raw/
  └── v2_all12_servos/         # 480 files — full 12-servo sweep (canonical P1 dataset)
      ├── raw/
      ├── by_joint_type/  (hips/ thighs/ calves/)
      └── by_leg/         (FL/ FR/ BL/ BR/)
"""

import os, re, glob, shutil

BASE = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
DATA_ROOT = os.path.join(BASE, "data")
RAW_ROOT = os.path.join(DATA_ROOT, "from_robot_raw")
OUT_ROOT = os.path.join(BASE, "DATA", "05_step0_characterisation")

def copy_dir(src, dst):
    if not os.path.isdir(src):
        return 0
    os.makedirs(dst, exist_ok=True)
    count = 0
    for f in sorted(glob.glob(os.path.join(src, "*.jsonl"))):
        shutil.copy2(f, dst)
        count += 1
    return count

def first_existing(*paths):
    for p in paths:
        if os.path.isdir(p):
            return p
    return paths[0]

def symlink_file(src, dst_dir):
    os.makedirs(dst_dir, exist_ok=True)
    lnk = os.path.join(dst_dir, os.path.basename(src))
    if not os.path.exists(lnk):
        os.symlink(src, lnk)

def joint_type(fn):
    bn = os.path.basename(fn).lower()
    if "_hip_" in bn:   return "hips"
    if "_thigh_" in bn: return "thighs"
    if "_calf_" in bn:  return "calves"
    return "unknown"

def leg_label(fn):
    m = re.match(r"step0_(FL|FR|BL|BR)_", os.path.basename(fn))
    return m.group(1) if m else "unknown"

# V0 - pilot tests
v0_dst = os.path.join(OUT_ROOT, "v0_pilot_test", "raw")
n_v0 = 0
for src_name in ["test_step0", "step0_test"]:
    src = first_existing(
        os.path.join(RAW_ROOT, src_name),
        os.path.join(DATA_ROOT, "archive_pilots", src_name),
    )
    n_v0 += copy_dir(src, v0_dst)
print(f"[v0_pilot_test]  {n_v0} files")

# V1 - calves only
v1_raw = os.path.join(OUT_ROOT, "v1_calves_only", "raw")
v1_src = first_existing(
    os.path.join(RAW_ROOT, "step0_duration_sweep"),
    os.path.join(DATA_ROOT, "step0_duration_sweep"),
)
n_v1 = copy_dir(v1_src, v1_raw)
print(f"[v1_calves_only] {n_v1} files")

# V2 - all 12 servos (canonical dataset)
v2_raw = os.path.join(OUT_ROOT, "v2_all12_servos", "raw")
v2_src = first_existing(
    os.path.join(RAW_ROOT, "step0_duration_sweep_all12"),
    os.path.join(DATA_ROOT, "step0_duration_sweep_all12", "raw"),
)
n_v2 = copy_dir(v2_src, v2_raw)
print(f"[v2_all12_servos/raw] {n_v2} files")

jt_cnt = dict(hips=0, thighs=0, calves=0)
lg_cnt = dict(FL=0, FR=0, BL=0, BR=0)
for f in sorted(glob.glob(os.path.join(v2_raw, "*.jsonl"))):
    jt = joint_type(f)
    if jt in jt_cnt:
        symlink_file(f, os.path.join(OUT_ROOT, "v2_all12_servos", "by_joint_type", jt))
        jt_cnt[jt] += 1
    lg = leg_label(f)
    if lg in lg_cnt:
        symlink_file(f, os.path.join(OUT_ROOT, "v2_all12_servos", "by_leg", lg))
        lg_cnt[lg] += 1

print(f"  by_joint_type: hips={jt_cnt['hips']} thighs={jt_cnt['thighs']} calves={jt_cnt['calves']}")
print(f"  by_leg:        FL={lg_cnt['FL']} FR={lg_cnt['FR']} BL={lg_cnt['BL']} BR={lg_cnt['BR']}")
print(f"\nTotal organized: {n_v0 + n_v1 + n_v2} files → {OUT_ROOT}")
