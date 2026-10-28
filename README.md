# UAV with Eyes

EC4.402 Project 3: **Vision-Based Terrain Clearance Control**. A quadcopter flies over a cardboard terrain course (boxes, steps, ramps) and keeps a **constant 10 cm clearance** above whatever surface is under it. It measures that clearance with **stereo vision**.

## Current direction

- **Clearance target:** 10 cm, measured from the bottom of the landing gear. Hard floor of 5 cm (failsafe climb).
- **Main sensor:** Waveshare IMX219-83 stereo camera, mounted high on the frame and tilted 60° down. An IR or dot projector is now allowed, and is an option if plain cardboard lacks texture.
- **Speed:** not a requirement, so the drone flies slowly (0.1–0.2 m/s).
- **Platform:** 450-class quad with a Pixhawk 2.4.8 running **ArduPilot**, plus a Raspberry Pi 5 (or Jetson Nano) for vision.
- **Budget:** ≤ ₹10,000 for the parts we buy, assuming the lab provides the drone and the Pi.

## Pipeline

```
IMX219-83 stereo ──► Pi 5: grayscale + rectify → SGBM disparity → 3D points
                           → level with roll/pitch → RANSAC planes
                           → clearance (highest surface under / just ahead of the drone)
                           ──► MAVLink DISTANCE_SENSOR ──► Pixhawk (ArduPilot surface tracking)
```

For the one-week MVP, ArduPilot's built-in surface tracking holds the height, and the Pi acts as a "vision rangefinder". Full autonomy (optical flow + GUIDED velocity commands) comes after.

## Docs

- [`docs/plan_10cm_clearance.md`](docs/plan_10cm_clearance.md): the full build plan. It covers the 10 cm geometry check, bill of materials with Indian prices, targets, the 5-week timeline, the one-week hardware MVP, risks, and open questions for the lab.

## Layout (planned)

```
docs/        plans and design notes
perception/  stereo calibration, depth, RANSAC, clearance (Pi side)
comms/       MAVLink link to the Pixhawk
tests/       bench-test scripts and logs
```
