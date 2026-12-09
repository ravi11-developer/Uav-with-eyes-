# Viva Question List: Pushpak Vimaan, Vision-Based Terrain Clearance (EC4.402 Project 3)

**Status:** Phase 1, revision 2 (after your first round of cuts). Waiting for final approval.
**Levels:** Basic = definition or recall · Intermediate = how and why in our system · Advanced = derivation, trade-off or challenge to a design decision.
IDs are the same as in the first draft, so earlier references still work. ★ = brought back because it is in the Important list. NEW = added in this revision.

**Total: 71 questions**

---

## 1. Project Understanding (14)

| ID | Question | Level |
|---|---|---|
| P1 | What is the exact problem statement of Project 3, and which control mode does it require? | Basic |
| P2 | What does "constant terrain-relative clearance, not constant global altitude" mean for our drone? | Basic |
| P3 | What is the sensing constraint in the brief, and how does our design satisfy it? | Basic |
| P4 | Which clearance did we target, and why 15 cm instead of the 10 cm in the report draft? | Basic |
| P5 | In one sentence, how does our drone know its height above the box under it? | Basic |
| P6 | What are the main subsystems (vision, state estimation, trajectory/control, safety), and which device runs each? | Intermediate |
| P7 | Walk through the complete pipeline, from a camera frame to a motor command. | Intermediate |
| P8 | What are our three tests (hover, flat line, terrain line), and why were they done in that order? | Intermediate |
| P9 | What does our terrain course look like (start stand, boxes, heights, ramps, marker layout)? | Basic |
| P10 | What is the "course frame", where is its origin, and which way do its axes point? | Basic |
| P11 | Which program flew the real terrain course, `line_nav.py` or `flight/main.py`, and why that one? | Intermediate |
| P12 | Which brief deliverables did we fully meet, which partly, and which not at all? | Intermediate |
| P13 | What was our best real flight, and what exactly did it demonstrate? | Intermediate |
| P14 | What is the human pilot's role during an autonomous run? | Basic |

## 2. Hardware and Components (2, both ★)

| ID | Question | Level |
|---|---|---|
| H7 ★ | Why is the camera tilted about 42° down, turned to portrait, and looking out of the tail? | Intermediate |
| H14 ★ | Why did we turn off the compass and the barometer as EKF sources? | Intermediate |

## 3. Algorithms and Technical Concepts (17)

| ID | Question | Level |
|---|---|---|
| A1 | What is an ArUco marker, and how is its ID encoded? | Basic |
| A3 | How does OpenCV detect an ArUco marker (thresholding, contours, quad fitting, bit decoding, corner refinement)? | Intermediate |
| A4 | How do we estimate depth with only one camera? | Basic |
| A5 | What is the Perspective-n-Point (PnP) problem, and what does `solvePnP` return? | Intermediate |
| A7 | Why does a flat marker give two pose solutions, and how do we choose the right one? | Advanced |
| A8 | What role does the ArUco marker play in our system (position, height, heading, terrain)? | Basic |
| A9 | How does the system estimate the drone's full 6-DoF pose from one marker? | Intermediate |
| A10 | Why do we take the median of all markers' poses and drop those more than 5 cm from it? | Intermediate |
| A12 ★ | What is camera calibration, which parameters does it estimate, and why use a ChArUco board? | Intermediate |
| A14 | What is an Extended Kalman Filter (EKF), and why does ArduPilot use one? | Basic |
| A15 ★ | What does EKF3 fuse in our setup, and what do the `EK3_SRC1_*` settings mean? | Intermediate |
| A19 | How are position, velocity and acceleration controlled: which controller closes each loop, and where does it run? | Intermediate |
| A20 | Explain ArduCopter's cascade: position P → velocity PID → acceleration → attitude angle P → rate PID → motor mixer. | Intermediate |
| A21 | How does the system keep attitude stable (inner loops, IMU, loop rate, rate gains)? | Intermediate |
| A22 | What is GUIDED mode, and why do we send position + velocity setpoints instead of velocity only? | Intermediate |
| A25 ★ | What is the "cone dilation" in `Terrain.profile()`, and how does it make the drone climb before a step? | Advanced |
| A29 | What does the `HeightFilter` Kalman filter track, and why height rather than clearance? | Intermediate |

## 4. Implementation and Working (7)

| ID | Question | Level |
|---|---|---|
| I2 ★ | What does the pre-flight check verify before arming, and why is each check there? | Intermediate |
| I8 ★ | How does the drone move forward along the line? | Basic |
| I11 ★ | How does the drone detect a box (an obstacle in its path) ahead, and how far ahead can it see one? | Intermediate |
| I15 ★ | Which MAVLink messages go from the Pi to the Pixhawk and back? | Intermediate |
| I18 | How are coordinates converted between the course frame (x forward, y left, z up) and NED? | Intermediate |
| I19 | How is the camera mount (tilt, roll, yaw, portrait, offset) represented in the code? | Intermediate |
| I31 | How is the camera simulated in SITL, and which noise, latency and miss rate are added? | Intermediate |

## 5. Real-World Scenarios (8)

| ID | Question | Level |
|---|---|---|
| R1 | What happens if the camera loses sight of every marker? | Basic |
| R3 ★ | What happens if a marker is misread or gives a wild pose? | Intermediate |
| R5 | What happens if the Pi crashes or its cable to the Pixhawk comes loose mid-flight? | Intermediate |
| R8 | What happens if the drone drifts sideways off the line? | Intermediate |
| R10 | What happens if the EKF position and the marker position disagree? | Intermediate |
| R13 ★ | What caused the runaway climbs at take-off on 5 Dec, and how did vibration corrupt the EKF height? | Advanced |
| R18 | How do we deal with the ±3–4 cm frame-to-frame camera height jitter in prop wash? | Intermediate |
| R24 NEW | How do we handle positional drift, and why does the position not drift while markers are in view? | Intermediate |

## 6. Limitations and Improvements (3, all ★)

| ID | Question | Level |
|---|---|---|
| L1 ★ | What are the main limitations of our current implementation? | Basic |
| L2 ★ | Is terrain estimation in the flown pipeline truly vision-based, when the box heights come from the map file? | Intermediate |
| L3 ★ | Why can't our drone detect an unmarked obstacle in front of it, and how would you add that? | Intermediate |

## 7. Advanced and Cross-Questions (8)

| ID | Question | Level |
|---|---|---|
| X2 ★ | Why feed the vision height into the EKF (`EK3_SRC1_POSZ 6`) instead of using the barometer? | Advanced |
| X4 ★ | Isn't a pre-loaded box-height list just a lookup table? Defend your approach. | Advanced |
| X5 ★ | If ArUco gives an absolute pose every frame, why do we still need an EKF? | Advanced |
| X8 | What is the computational complexity of ArUco detection and pose solving per frame? | Advanced |
| X9 | What is the total latency from capture to motor response, and where does it come from? | Advanced |
| X10 | How does latency limit the maximum speed and the minimum clearance? | Advanced |
| X11 | Why does monocular marker depth error grow with distance, and why do near markers matter most? | Advanced |
| X15 | How would you redesign the system if markers were not allowed? | Advanced |

## 8. Mathematical and Theoretical Questions (4)

| ID | Question | Level |
|---|---|---|
| M2 | How does a known marker size give depth (Z = f·S/s), and what is f in pixels? | Intermediate |
| M3 | Work out how a 1 px corner error turns into depth error at 30 cm with our camera. | Intermediate |
| M7 ★ | Derive the camera position from one marker: p_cam = p_marker + R_cm(−Rᵀt). | Intermediate |
| M24 | How is clearance error computed for evaluation (RMSE, minimum clearance, p99 optimistic error)? | Intermediate |

## 9. Testing, Simulation and Results (8, not changed: you gave no instruction for this section)

| ID | Question | Level |
|---|---|---|
| T1 | How did we test the system before the real flights? | Basic |
| T2 | What were the SITL results for the hover and the 2 m line? | Intermediate |
| T3 | What were the SITL results on the box course (12 flights) and in the stress tests? | Intermediate |
| T4 | What did the real hover and out-and-back flights achieve? | Intermediate |
| T5 | What were the numbers for our best real terrain run (4 Dec, 12:22)? | Intermediate |
| T6 | What does the controller robustness sweep (latency, noise, rate, bias) show? | Intermediate |
| T7 | How do we get ground-truth clearance on the real drone? | Intermediate |
| T8 | What do the unit tests and the closed-loop tests cover? | Intermediate |

---

## Important Questions for Viva

All of these are in the list above.

| # | ID | Question |
|---|---|---|
| 1 | P1 | What is the exact problem statement, and which control mode does it require? |
| 2 | P7 | Walk through the complete pipeline, from a camera frame to a motor command. |
| 3 | A4 | How do we estimate depth with only one camera? |
| 4 | A8 | What role does the ArUco marker play in our system? |
| 5 | A9 | How does the system estimate the drone's full 6-DoF pose from one marker? |
| 6 | A7 | Why does a flat marker give two pose solutions, and how do we choose the right one? |
| 7 | X5 | If ArUco gives an absolute pose every frame, why do we still need an EKF? |
| 8 | A15 | What does EKF3 fuse in our setup, and what do the `EK3_SRC1_*` settings mean? |
| 9 | I8 | How does the drone move forward along the line? |
| 10 | A19 | How are position, velocity and acceleration controlled, and where? |
| 11 | I11 | How does the drone detect a box ahead, and how far ahead can it see one? |
| 12 | A25 | How does the cone dilation make the drone climb before a step? |
| 13 | I15 | Which MAVLink messages go between the Pi and the Pixhawk? |
| 14 | R1 | What happens if the camera loses sight of every marker? |
| 15 | R3 | What happens if a marker is misread or gives a wild pose? |
| 16 | R24 | How do we handle positional drift? |
| 17 | A10 | Why the median of all markers' poses with a 5 cm outlier cut? |
| 18 | L2 | Is terrain estimation in the flown pipeline truly vision-based? |
| 19 | X4 | Isn't a pre-loaded box-height list just a lookup table? Defend your approach. |
| 20 | L3 | Why can't our drone detect an unmarked obstacle in front of it? |
| 21 | H7 | Why tilt the camera ~42°, in portrait, looking out of the tail? |
| 22 | H14 | Why turn off the compass and the barometer as EKF sources? |
| 23 | X2 | Why feed the vision height into the EKF instead of the barometer? |
| 24 | A12 | What is camera calibration, and why use a ChArUco board? |
| 25 | M2 | How does a known marker size give depth (Z = f·S/s)? |
| 26 | M7 | Derive the camera position from one marker. |
| 27 | A20 | Explain ArduCopter's cascaded control structure. |
| 28 | I2 | What does the pre-flight check verify before arming? |
| 29 | R13 | What caused the runaway climbs at take-off on 5 Dec? |
| 30 | T5 | What were the numbers for our best real terrain run? |
| 31 | P12 | Which brief deliverables did we meet, partly meet, and not meet? |
| 32 | L1 | What are the main limitations of our current implementation? |
| 33 | X9 | What is the total latency from capture to motor response? |
