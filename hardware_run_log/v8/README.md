# Hardware Run Log — Version 8 (v8)
> **Archived run snapshot:** This page records one historical run or experiment; its settings and interpretation are not current operating instructions. Keep its measurements tied to the named artifacts, and consult the repository README plus the active source/configuration for current behavior.


## 📌 Summary
- **Log File**: `pug_rl_20230302_210417.jsonl` (537 steps, ~18s)
- **Status**: Tested `HIP_SIGN = {lf:+1, lb:-1, rf:+1, rb:-1}` fix from v7. Robot walks but moves **sideways like a crab** (perpendicular to chassis heading). Recovery gate still firing. Falls from step 17 onwards.

---

## ❌ Root Cause Analysis

### Bug 16 — `_cpg_to_joints` ctrl Array Ordering Mismatch (Crab Walk Root Cause)

**The fundamental bug:** `_cpg_to_joints` in `pug_rl_node.py` wrote the `ctrl` array using `IDX` (leg-ordered indices), but `_action_to_pwm` expected the `ctrl` array in `JOINT_IDX` (type-ordered indices). This caused **garbled cross-leg joint assignments**.

#### The two orderings:

| Index | `IDX` leg-ordered (what HW wrote) | `JOINT_IDX` type-ordered (what `_action_to_pwm` expected) |
|---|---|---|
| `ctrl[0]` | `lf_hip` | `lf_hip` ✓ |
| `ctrl[1]` | `lf_thigh` | `lb_hip` ✗ |
| `ctrl[2]` | `lf_calf` | `rf_hip` ✗ |
| `ctrl[3]` | `lb_hip` | `rb_hip` ✗ |
| `ctrl[4]` | `lb_thigh` | `lf_thigh` ✗ |
| ... | ... | ... |

**Concrete consequence at step 1:**
- `_action_to_pwm` read `ctrl[2]` for `FR_hip` → was getting `lf_calf` value instead of `rf_hip`!
- FR_hip servo was being driven by LF calf commands = pure lateral crab push
- Only `ctrl[0]=lf_hip` was the same in both orderings → FL_hip was the only correctly mapped joint

**Evidence:** Net yaw torque = −1.025 (unchanged from v5/v6/v7), FL/FR hip pushing same direction every step (crab check ✗).

---

## ✅ What Was Correct
- GYRO_CLIP = 5.0 working (zero saturation in first 9 steps)
- `HIP_SIGN = {lf:+1, lb:-1, rf:+1, rb:-1}` logic is correct inside `_cpg_to_joints`.
- Recovery gate held to real falls only (not servo noise)

---

## ❌ Secondary Root Cause (Left Hips Inverted)

Even if the array ordering was correct, the `_action_to_pwm` formulas for the left legs (`FL_hip` and `BL_hip`) were physically inverted!

A rigorous audit script proved:
- **Sim convention**: Positive joint target = ABDUCTION (LF/LB sweep LEFT, RF/RB sweep RIGHT).
- **HW convention**: Front `PWM↑` = LEFT, Back `PWM↑` = RIGHT.

To match sim, when `target` is positive:
- **FL (lf)** must move LEFT → Needs `PWM↑` → Formula must be `+ctrl[0]` (Was `-ctrl[0]`)
- **BL (lb)** must move LEFT → Needs `PWM↓` → Formula must be `-ctrl[1]` (Was `+ctrl[1]`)
- **FR (rf)** must move RIGHT → Needs `PWM↓` → Formula must be `-ctrl[2]` (Correct)
- **BR (rb)** must move RIGHT → Needs `PWM↑` → Formula must be `+ctrl[3]` (Correct)

Because `lf` and `lb` were inverted, they moved RIGHT when commanded LEFT. The policy tried to yaw, but because the left legs were flipped, all 4 legs ended up pushing in the same lateral direction (causing the net yaw torque of −1.025).

---

## 🛠️ Changes Made (Fixes for v9)

1. **Added `JOINT_IDX` to `visualize_gaits.py`**: Mirrors Isaac Lab `cpg.py` JOINT_IDX exactly.

2. **Fixed `_cpg_to_joints` ordering in `pug_rl_node.py`**:
   - Now reads CPG theta using `IDX` (leg-ordered, CPG internal state)
   - Now writes ctrl using `JOINT_IDX` (type-ordered: hips 0-3, thighs 4-7, calves 8-11)
   - Exactly mirrors `rospug_env.py._cpg_to_joints()` which reads from `IDX[leg]` and writes to `dynamic_joint_idx[leg]` (= JOINT_IDX)

3. **Fixed Left Hip PWM Signs in `_action_to_pwm`**:
   - Changed `pwm[9]` (FL_hip) from `-ctrl` to `+ctrl[0]`
   - Changed `pwm[11]` (BL_hip) from `+ctrl` to `-ctrl[1]`
   - (Right hips `pwm[8]` and `pwm[10]` were already mathematically correct).

#### Sign chain for v9 (100% end-to-end verified via audit script):

| Joint | `HIP_SIGN` | `ctrl[j]` = `HS * delta` | `_action_to_pwm` | Stance delta | Net PWM effect |
|-------|-----------|--------------------------|--------------------------|-------------|----------------|
| FL (lf) | +1 | `ctrl[0]=+delta_lf` | `+(ctrl[0])` | lf stance: δ<0 → ctrl<0 | +(neg) → PWM↓ → backward ✓ |
| FR (rf) | +1 | `ctrl[2]=+delta_rf` | `-(ctrl[2])` | rf swing: δ<0 | -(neg) → PWM↑ → forward reposition ✓ |
| BR (rb) | −1 | `ctrl[3]=-delta_rb` | `+(ctrl[3])` | rb stance: δ>0 → ctrl[3]<0 | +(neg) → PWM↓ → backward sweep ✓ |
| BL (lb) | −1 | `ctrl[1]=-delta_lb` | `-(ctrl[1])` | lb swing: δ<0 → ctrl[1]>0 | -(pos) → PWM↓ → forward reposition ✓ |

### The Real Bug (Bug 16 & 17) — `ctrl` Array Ordering + Left Hip Inversion
