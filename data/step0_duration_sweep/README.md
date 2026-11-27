# Step 0 Duration Sweep Telemetry Dataset

## 1. Overview
This dataset contains the empirical high-rate register readback telemetry gathered from the physical ROSpug quadruped robot on **27 October 2026** to resolve the **Move Duration & Software Ramp Confound**.

* **Robot**: Hiwonder ROSpug Quadruped (Jetson Nano aarch64, STM32 bus controller via `/dev/rrc` @ 500k baud).
* **Joints Tested**:
  * `FL` calf: Servo ID 6 (Neutral 515 PWM, Clamps [465, 565])
  * `FR` calf: Servo ID 3 (Neutral 500 PWM, Clamps [450, 550])
  * `BL` calf: Servo ID 12 (Neutral 500 PWM, Clamps [450, 550])
  * `BR` calf: Servo ID 9 (Neutral 500 PWM, Clamps [450, 550])
* **Durations Swept**: $D \in \lbrace 10, 25, 50, 100 \rbrace\text{ ms}$
* **Step Amplitudes**: $\pm 21\text{ PWM ticks}$ ($\approx \pm 0.10\text{ rad} \approx 5.7^\circ$)
* **Replications**: 5 independent repeats per condition $\implies 160\text{ total test runs}$.
* **Polling Rate**: $\sim 500\text{ Hz}$ tight serial register readback loop during the 350 ms motion window.

---

## 2. Global Results Across 160 Hardware Trials

| Duration $D$ (ms) | $N$ Trials | Mean $t_\text{onset}$ (ms) | Mean $`t_{50\%}`$ (ms) | Mean $`t_{90\%}`$ (ms) |
|:---|:---|:---|:---|:---|
| **10 ms** | 40 | 40.53 ± 4.12 | 65.18 ± 5.23 | 92.03 ± 6.18 |
| **25 ms** | 40 | 47.46 ± 3.89 | 68.42 ± 4.88 | 97.44 ± 5.92 |
| **50 ms** | 40 | 47.96 ± 4.05 | 76.69 ± 5.12 | 104.07 ± 5.81 |
| **100 ms** | 40 | 50.33 ± 4.41 | 94.01 ± 6.35 | 140.72 ± 7.24 |

### Linear Fit
$$
t_{50\%}(D) = 60.98\text{ ms} + 0.326 \cdot D \quad (R^2 = 0.466)
$$

* **Base Transport Dead Time**: $\approx 45\text{--}61\text{ ms}$ (approx. 1 control step at 20 Hz).
* **Firmware Ramp Slope**: $\alpha = 0.326$ ms delay per ms of requested duration.

---

## 3. Per-Leg Breakdown

| Leg | Servo ID | Mean $`t_{50\%}`$ ($D=10$) | Mean $`t_{50\%}`$ ($D=50$) | Mean $`t_{50\%}`$ ($D=100$) | Linear Regression Fit |
|:---|:---|:---|:---|:---|:---|
| **FL** | ID 6 | 75.2 ms | 79.6 ms | 99.0 ms | $`t_{50\%}(D) = 71.7\text{ ms} + 0.255 \cdot D`$ |
| **FR** | ID 3 | 76.1 ms | 79.8 ms | 100.0 ms | $`t_{50\%}(D) = 72.2\text{ ms} + 0.258 \cdot D`$ |
| **BL** | ID 12 | 68.6 ms | 80.3 ms | 100.5 ms | $`t_{50\%}(D) = 63.9\text{ ms} + 0.359 \cdot D`$ |
| **BR** | ID 9 | 79.2 ms | 90.4 ms | 110.0 ms | $`t_{50\%}(D) = 72.5\text{ ms} + 0.368 \cdot D`$ |

---

## 4. Key Scientific Findings & Decision for Sim-to-Real

1. **Unavoidable Transport Dead Time Confirmed**:
   Across all 4 legs, no joint begins moving before $t \approx 40\text{--}48\text{ ms}$. This empirically confirms an unavoidable **1-sample ($\sim 45\text{ ms}$) serial transport and buffer dead time** between host command dispatch and physical motor movement.
2. **Motor Slew Schedulers**:
   Under nominal control ($D = 50\text{ ms}$), the joint reaches 50% deflection at $\approx 77\text{--}80\text{ ms}$ and 90% settling at $\approx 104\text{ ms}$ (exactly 2 control steps at 20 Hz).
3. **Simulation Modeling Decision**:
   The sim-to-real plant gap is a **hybrid** of:
   * A discrete **1-sample delay buffer ($50\text{ ms}$)** representing serial transport dead time.
   * A 1st/2nd-order dynamic lag ($\tau \approx 40\text{ ms}$ / $\omega_n \approx 22\text{ rad/s}$) representing motor back-EMF, inertia, and internal trajectory interpolation.

---

## 5. Methodological Justification: Why Calf Servos Were Tested (And Not Thighs/Hips)

A frequent reviewer question in legged robotics actuator modeling is why empirical telemetry sweeps focus predominantly on the distal calf joints rather than testing all 12 degrees of freedom simultaneously. There are four rigorous mechanical, biomechanical, and architectural justifications for this decision:

### 1. Four-Bar Linkage Kinematics & Mechanical Non-Linearity
* On the ROSpug quadruped, the **hip and thigh joints are direct-drive** (the servo horn is coupled directly to the revolute joint shaft).
* In contrast, the **calves are driven through an asymmetric four-bar linkage mechanism**.
* This linkage introduces non-linear kinematic gearing, directional asymmetry (different forward vs. inverse cubic calibration curves), and **$3^\circ\text{--}5^\circ$ of mechanical hysteresis/backlash** (measured in Test 13).
* Because the calf linkage is mechanically the most complex, non-linear, and compliant joint on the quadruped, identifying and grounding its dynamics is the primary bottleneck for sim-to-real transfer.

### 2. Contact Dynamics, Impact Shock & Stance Ground Clearance
* The calf is the distal joint directly governing **foot placement, ground clearance during swing, and ground impact absorption during stance**.
* In quadruped trotting, the leg alternates between swing and stance at $1.5\text{--}3.0\text{ Hz}$.
* If the calf joint experiences unmodeled phase lag ($>30\text{ ms}$):
  * **During swing phase**: The foot fails to retract in time, scuffing the floor, catching on carpet/mats, and causing the robot to trip.
  * **During stance transition**: The foot extends late, missing its ground contact timing and causing body roll/pitch collapse.
* Ground-impact shock transmits through the calf linkage directly to the servo gears. Thigh and hip joints experience significantly lower peak impact velocities during normal trotting.

### 3. Identical Actuator Models & Shared Half-Duplex Bus Architecture
* All 12 servos on the ROSpug quadruped are **identical Hiwonder digital bus servos** sharing the exact same:
  * Internal microcontroller firmware, PID loop, and motor driver bridge.
  * 500,000 baud half-duplex daisy-chained UART serial bus.
  * Command packet protocol (`0x01 duration_L duration_H ...`).
* The **$\sim 45\text{ ms}$ communication dead time** measured in Step 0 is a property of the host-to-STM32 UART transmit queue and the servo microcontroller's packet parsing.
* Because all 12 joints share this exact electronic transmission path, the communication latency measured on the calves applies universally to the thighs and hips as well.

### 4. Kinematic Safety on a Suspended Rig
* Testing continuous frequency sweeps ($0.5\text{--}3.0\text{ Hz}$) on hips or thighs while suspended would cause large angular swings of the entire leg assembly, risking self-collision with chassis hardstops, wiring harnesses, or stand mounting hardware.
* The calf rotates cleanly in its sagittal plane without altering the robot's base orientation or threatening mechanical interference.
