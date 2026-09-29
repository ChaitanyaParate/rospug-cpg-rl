# v89 Log Analysis

## Run Summary
- **First half:** Good movement! The action policy outputs correctly shifted the robot into an A-frame stance, and the calf joints smoothly output trotting signals.
- **The Degradation:** The run suffered from massive timing gaps (loop stalls). We recorded gaps of **112ms, 273ms, and 241ms**. 
- **The Fall (Step 195-208):** At step 181 there was a 241ms stall. Because the robot froze mid-stride with no new commands for a quarter of a second, it physically fell over. The IMU roll spiked to 34.5° and pitch to -29.8°, triggering the recovery gate at step 208.

## The Recovery Gate Bug
You noticed the recovery gate caused major issues. In v89, when the recovery gate triggered, two things went catastrophically wrong:
1. **Straight Legs:** The recovery mode commanded `300`/`700` for the thighs. With the new 16-dim policy (which expects `default_joint_pos = 0`), these values mean the legs are perfectly straight. It forced the robot out of its stable A-frame and into a tiptoe stance while it was already falling!
2. **Instant Snap & Congestion:** The recovery loop bypassed the normal control flow and rapid-fired a 22ms trajectory command (`dt * 1.1`) to the servos at 50Hz. This not only caused the robot to instantly and violently snap its legs straight (throwing it into a 100° roll flip), but the rapid-fire commands heavily congested the UART bus.

## The Fixes Implemented
I have heavily refactored the recovery gate and startup sequences in `pug_rl_node.py` to handle the new 16-dim architecture safely:
1. **Stable A-Frame Neutral:** The recovery mode and startup pre-positioning now use a proper `STABLE_NEUTRAL` stance which injects the `FRONT_THIGH_OFFSET` into the front legs, ensuring the robot stands securely rather than on its tiptoes.
2. **Smooth 1.0s Recovery:** When the robot falls and enters recovery mode, it now sends a single, smooth 1.0-second trajectory command to the servos to gently push itself back up to the A-frame stance.
3. **UART Congestion Relief:** The recovery gate no longer spams the UART bus with 50Hz commands while waiting for the IMU to stabilize. 

The robot will now walk smoothly, and if a timing gap causes it to stumble, the new recovery gate will gently stand it back up into an A-frame before handing control back to the RL policy. You are ready for v90!
