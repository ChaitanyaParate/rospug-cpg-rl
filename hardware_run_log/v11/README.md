# ROSPug Run v11 Log - Front Leg Jamming & Double-Dipping Offset
> **Archived run snapshot:** This page records one historical run or experiment; its settings and interpretation are not current operating instructions. Keep its measurements tied to the named artifacts, and consult the repository README plus the active source/configuration for current behavior.


## Symptoms
In Run v11, the robot's front legs were "not able to move" and remained jammed in a forward position. The robot would instantly nose-dive, resting its chest on the floor. The pitch IMU telemetry showed severe negative pitch angles (e.g., `-25.8°` dropping to `-40.3°`), triggering continuous Recovery Gate activations that could never succeed because the front servos were physically stalled.

## Root Cause Analysis

### Bug 1: Double-Dipping `FRONT_THIGH_OFFSET`
The primary cause of the front leg jam was a misinterpretation of how Isaac Lab handles baseline joint offsets.
1. In `_cpg_to_joints()`, we generate the base trajectory using: 
   `ctrl[thigh] = ts * (amp * theta + FRONT_THIGH_OFFSET)`. 
   This applies the `0.15 rad` (8.6°) forward shift correctly.
2. However, in the main run loop, we were adding the URDF default position: 
   `ctrl_policy += np.array(self._default_joint_pos)`.
3. Because the Isaac Lab URDF specifies `lf_thigh = -0.15` and `rf_thigh = 0.15` as the resting pose, we were adding *another* `0.15 rad` of offset.
4. **The Result:** The total commanded offset was `0.30 rad` (17+ degrees). During the forward swing phase, the commanded angle reached over `0.40 rad` (23 degrees). 
5. The physical front servo horns hit the plastic chassis at ~23 degrees and stalled. Because the legs were jammed forward (effectively shortening the height of the front assembly), the robot's nose dove directly into the ground.

### Bug 2: Leg-Ordered Safety Limits on Type-Ordered Array
In `_publish_joints()`, the safety clipping logic (designed to prevent out-of-distribution commands from breaking the robot) was indexed incorrectly.
- The bounds were applied assuming a **Leg-Ordered** array (LF_hip, LF_thigh, LF_calf...).
- However, `ctrl_policy` is a **Type-Ordered** array (Hips 0-3, Thighs 4-7, Calves 8-11).
- **The Result:** The strict Hip limit (±0.6) was being applied to Thighs, and the wider Thigh/Calf limits (±1.5) were being applied to Hips. Fortunately, because the CPG amplitudes were small, this bug didn't severely clip the signal, but it compromised safety.

## Fixes Implemented for v12
1. **Removed Double Offset:** We deleted `ctrl_policy += np.array(self._default_joint_pos)`. The physical leg's neutral PWM position (700) is straight down, and the `FRONT_THIGH_OFFSET` from the CPG alone perfectly matches the simulation's intended 8.6° forward stance.
2. **Corrected Safety Clips:** Rewrote the safety clipping in `_publish_joints()` to loop over the correct type-ordered blocks: Hips 0-3 (±0.6), Thighs 4-7 (±1.2), and Calves 8-11 (±1.5).

With the double-offset removed, the front legs will now swing within the physical clearance of the chassis (averaging ~8 degrees forward instead of ~17 degrees), restoring their ability to move and lifting the robot's nose back to a neutral pitch.
