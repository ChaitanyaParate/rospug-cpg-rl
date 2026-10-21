# v101 Hardware Run Analysis (The Violent Jump)
> **Archived run snapshot:** This page records one historical run or experiment; its settings and interpretation are not current operating instructions. Keep its measurements tied to the named artifacts, and consult the repository README plus the active source/configuration for current behavior.


## 1. What Happened in v101?
The robot executed a violent, uncontrollable jump immediately upon transitioning from the stable A-frame pre-positioning phase into the RL walking phase. 

## 2. Root Cause 1: Unfrozen CPG Accumulator
The root cause was traced to the CPG time accumulator (`self.t`). 
During the 2-second `prepos` phase, the CPG timer was left running in the background. By the time the RL policy took over and engaged the servos, the CPG had already accumulated 2 seconds of phase (equivalent to several full walk cycles). 

**Impact**: When the controller transitioned from `prepos` to `rl`, the phase was at an arbitrary, advanced point (e.g., mid-swing or deep stance). The servos attempted to instantly track this mid-cycle setpoint from a dead stop, causing a violent mechanical kick.

## 3. The Physical Hardware Truth
Servos cannot safely teleport to a mid-cycle position. The CPG must start from `t=0` exactly when the RL policy takes over to ensure a smooth, continuous acceleration from the resting stance.

## 4. The Final Mapping & Fix Applied
The CPG timer must be frozen during any state other than active walking.

**The Fix:**
Added logic to freeze the CPG during the `prepos` phase in `pug_rl_node.py`:
```python
if phase == "prepos": 
    self.t = 0.0
```
This ensures the CPG always starts at a safe, known state (t=0) the moment the RL policy assumes control.
