# Position methods compared: no mocap (ArUco markers) vs mocap

ArduCopter 4.7.3 SITL, GPS and optical flow off, same 12 flights per method (2 courses x 20/15/10 cm x 2 seeds), same ArUco clearance pipeline (one OV9281, 45 deg portrait, latency 50 ms, 0.3 px noise, 2 % misses). Only the source of the drone's own position differs. Simulated mocap = true pose + 1 mm / 0.2 deg noise, 10 ms, 50 Hz.

| | no mocap (markers) | mocap |
|---|---|---|
| Flights finished + landed | 12/12 | 12/12 |
| Flights below the failsafe floor | 0 | 0 |
| Clearance RMSE vs setpoint, mean | 6.0 cm | 6.0 cm |
| Lowest true clearance (10 cm mode) | 7.1 cm | 7.9 cm |
| Vision clearance error RMS, mean | 33.2 mm | 33.0 mm |
| Vision optimistic error p99, mean | 11.8 mm | 12.9 mm |
| Horizontal position error RMS, mean | 8.4 mm | 5.1 mm |
| Horizontal position error, worst | 20.5 mm | 10.9 mm |
| Cross-track drift, worst | 16.8 mm | 13.3 mm |
| Vision-lost hovers (all flights) | 0 | 0 |
| TF-Luna (logged only) valid / RMS | 95 % / 21 mm | not used (IR confuses mocap) |
| Method-specific code (lines, excl. tests) | 195 | 124 |
| Method-specific SITL parameters | 11 | 14 |

## Per mode

| mode | metric | no mocap (markers) | mocap |
|---|---|---|---|
| 20cm | clearance RMSE | 6.6 cm | 6.6 cm |
| 20cm | lowest true clearance | 15.8 cm | 15.4 cm |
| 20cm | position RMS | 9.9 mm | 5.8 mm |
| 15cm | clearance RMSE | 5.9 cm | 5.9 cm |
| 15cm | lowest true clearance | 12.1 cm | 12.6 cm |
| 15cm | position RMS | 8.2 mm | 4.8 mm |
| 10cm | clearance RMSE | 5.5 cm | 5.5 cm |
| 10cm | lowest true clearance | 7.1 cm | 7.9 cm |
| 10cm | position RMS | 7.0 mm | 4.6 mm |

![comparison](method_comparison.png)

## Stress tests (10 cm mode, full course, 2 seeds each)

| scenario | metric | no mocap (markers) | mocap |
|---|---|---|---|
| Harsh camera: 1 px noise, 20 % missed detections, 100 ms delay | landed + disarmed safely | 2/2 | 2/2 |
|  | lowest true clearance | 6.7 cm | 7.0 cm |
|  | course flown (end at 6.2 m) | 6.20 m | 6.20 m |
|  | position error, worst | 21 mm | 8 mm |
|  | cross-track drift, worst | 25 mm | 13 mm |
|  | vision-lost hovers / landed for it | 0 / 0 | 0 / 0 |
| No readable markers 2.3-2.7 m (floor before the 15 cm box) | landed + disarmed safely | 2/2 | 2/2 |
|  | lowest true clearance | 7.3 cm | 8.0 cm |
|  | course flown (end at 6.2 m) | 6.20 m | 6.19 m |
|  | position error, worst | 13 mm | 9 mm |
|  | cross-track drift, worst | 17 mm | 12 mm |
|  | vision-lost hovers / landed for it | 0 / 0 | 0 / 0 |
| No readable markers 3.7-4.0 m (most of the 20 cm box top) | landed + disarmed safely | 2/2 | 2/2 |
|  | lowest true clearance | 7.1 cm | 7.7 cm |
|  | course flown (end at 6.2 m) | 6.20 m | 6.20 m |
|  | position error, worst | 12 mm | 8 mm |
|  | cross-track drift, worst | 16 mm | 12 mm |
|  | vision-lost hovers / landed for it | 0 / 0 | 0 / 0 |
| No readable markers for 1 m (2.2-3.2 m): longer than the camera sees | landed + disarmed safely | 2/2 | 2/2 |
|  | lowest true clearance | 9.0 cm | 8.8 cm |
|  | course flown (end at 6.2 m) | 2.07 m | 2.07 m |
|  | position error, worst | 44 mm | 8 mm |
|  | cross-track drift, worst | 17 mm | 13 mm |
|  | vision-lost hovers / landed for it | 2 / 2 | 2 / 2 |
|  | drift while hovering + landing blind, worst | 96 mm | 34 mm |
|  | position-estimate error while blind, worst | 324 mm | 7 mm |
