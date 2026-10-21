# Run v33 (In-Air)
> **Archived run snapshot:** This page records one historical run or experiment; its settings and interpretation are not current operating instructions. Keep its measurements tied to the named artifacts, and consult the repository README plus the active source/configuration for current behavior.


## Observations
- Robot was held in the air to test kinematics.
- Calves successfully extended past PWM 500 (up to 575) during stance phase and folded down to 345 during swing phase.

## Analysis
- The active stance-hold logic is working perfectly.
- Max step-to-step jump on FR_calf was 75 PWM units, with an average of 12.4. Action EMA smoothing (tau=0.6) effectively prevented policy chatter.
- False recovery triggers still occurred in air due to `_encoder_offsets` mismatch when legs dangle freely instead of sagging on the ground.
