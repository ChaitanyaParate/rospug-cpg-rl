#!/usr/bin/env python3
"""
compute_standing_pose.py
========================
Uses the servo→radian conversion from pug_node.py get_robot_leg_ik_sim()
to compute the actual joint angles the real robot uses at standing (all servos at 500).

From pug_node.py lines 88-105:
  Servo IDs layout:
    [1,  2,  3,  4]  calf   (FR, LF, BR, BL)
    [5,  6,  7,  8]  thigh
    [9, 10, 11, 12]  hip

  Conversion rules:
  - RF calf  (id=3):  angle = (pos - 100 - 500)/1000 * pi
  - LF calf  (id=6):  angle = (pos + 100 - 500)/1000 * pi
  - RB calf  (id=9):  angle = (pos - 100 - 500)/1000 * pi  [id in [3,9]]
  - LB calf  (id=12): angle = (pos + 100 - 500)/1000 * pi  [id in [6,12]]
  - Thigh FR (id=2):  angle = (pos-500)/1000*pi + pi/4
  - Thigh LF (id=5):  angle = (pos-500)/1000*pi - pi/4
  - Thigh BR (id=8):  angle = (pos-500)/1000*pi + pi/4
  - Thigh BL (id=11): angle = (pos-500)/1000*pi - pi/4
  - Hip (ids 1,4,7,10): angle = (pos-500)/1000*pi [id in [1,10] get negated]

  MuJoCo actuator order (from pug_scene.xml):
    lf_joint(0), lf_thigh(1), lf_calf(2),
    lb_joint(3), lb_thigh(4), lb_calf(5),
    rf_joint(6), rf_thigh(7), rf_calf(8),
    rb_joint(9), rb_thigh(10), rb_calf(11)
"""
import math
import numpy as np

PI = math.pi

def servo_to_rad(pos, servo_id):
    """Convert servo position (0-1000, center=500) to radians per pug_node.py."""
    if servo_id in [3, 9]:          # RF calf, RB calf
        angle = (pos - 100 - 500) / 1000.0 * PI
    elif servo_id in [6, 12]:        # LF calf, LB calf
        angle = (pos + 100 - 500) / 1000.0 * PI
    elif servo_id in [2, 8]:         # RF thigh, RB thigh
        angle = (pos - 500) / 1000.0 * PI + PI / 4
    elif servo_id in [5, 11]:        # LF thigh, LB thigh
        angle = (pos - 500) / 1000.0 * PI - PI / 4
    else:                            # hip joints (1,4,7,10)
        angle = (pos - 500) / 1000.0 * PI
        if servo_id in [1, 10]:      # RF hip, LB hip get negated
            angle = -angle
    return angle

# Standing pose: all servos at center (500)
pos = 500

# Servo ID → joint mapping (from pug_node.py comment + id_to_kinematics dict):
# id_to_kinematics = {'1':0, '2':4, '3':8, '4':1, '5':5, '6':9, '7':2, '8':6, '9':10, '10':3, '11':7, '12':11}
# This maps servo_id → MuJoCo ctrl index
id_to_ctrl = {1:0, 2:4, 3:8, 4:1, 5:5, 6:9, 7:2, 8:6, 9:10, 10:3, 11:7, 12:11}

# Joint names for ctrl indices 0-11:
ctrl_names = ['lf_joint','lf_thigh','lf_calf','lb_joint','lb_thigh','lb_calf',
              'rf_joint','rf_thigh','rf_calf','rb_joint','rb_thigh','rb_calf']

standing_ctrl = [0.0] * 12

print("=== Standing pose from servo center (pos=500) ===")
for servo_id in range(1, 13):
    angle = servo_to_rad(pos, servo_id)
    ctrl_idx = id_to_ctrl[servo_id]
    standing_ctrl[ctrl_idx] = angle
    print(f"  Servo {servo_id:>2} -> ctrl[{ctrl_idx}] ({ctrl_names[ctrl_idx]:12s}): {angle:>+.4f} rad ({math.degrees(angle):>+.1f} deg)")

print()
print("=== STAND dict for visualize_gaits.py ===")
# Group by leg: lf(0,1,2), lb(3,4,5), rf(6,7,8), rb(9,10,11)
for leg, (ji,ti,ci) in [('lf',(0,1,2)),('lb',(3,4,5)),('rf',(6,7,8)),('rb',(9,10,11))]:
    j = standing_ctrl[ji]
    t = standing_ctrl[ti]
    c = standing_ctrl[ci]
    print(f"  '{leg}': ({j:>+.4f}, {t:>+.4f}, {c:>+.4f}),  # joint, thigh, calf (rad)")

print()
print("=== Full ctrl array ===")
print(f"  {[round(v,4) for v in standing_ctrl]}")
print()

# Also check what FK gives at all-servo-500 (the comment says [-0.15, -0.15, -0.15, -0.15] at 500,500,500)
print("=== FK result at servo 500,500,500 (from source comments) ===")
print("  Z = -0.15m per leg (from set_leg_fk docstring)")
print("  The robot stands at height=-0.13 -> foot is -0.13m in hip frame")
print("  Difference = 0.02m -> standing pose has slightly bent knees vs default")
