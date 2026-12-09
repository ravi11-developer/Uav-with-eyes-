# ArduCopter SITL: ArUco clearance, horizontal position from **aruco**

12/12 flights finished and landed (DONE); 0 went below the failsafe floor; 0 vision-lost hovers in total.

| course | mode | seed | result | clearance RMSE (cm) | min true clearance (cm) | vision RMS (mm) | optimistic p99 (mm) | position RMS (mm) | position max (mm) | cross-track max (mm) | lost | TF-Luna valid / RMS |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| course | 20cm | 1 | DONE | 7.7 | 18.1 | 42.9 | 11.5 | 10.0 | 17.0 | 15.3 | 0 | 100 % / 21 mm |
| course | 20cm | 2 | DONE | 7.6 | 18.6 | 40.4 | 12.3 | 9.2 | 20.5 | 14.9 | 0 | 100 % / 21 mm |
| course | 15cm | 1 | DONE | 7.2 | 12.6 | 47.3 | 10.6 | 8.4 | 16.1 | 16.1 | 0 | 100 % / 21 mm |
| course | 15cm | 2 | DONE | 7.2 | 12.2 | 48.1 | 12.7 | 8.1 | 15.5 | 15.4 | 0 | 100 % / 21 mm |
| course | 10cm | 1 | DONE | 6.7 | 7.9 | 42.3 | 9.4 | 6.4 | 12.3 | 15.3 | 0 | 84 % / 21 mm |
| course | 10cm | 2 | DONE | 6.7 | 8.3 | 41.7 | 9.1 | 7.4 | 12.9 | 16.2 | 0 | 81 % / 21 mm |
| landscape | 20cm | 1 | DONE | 5.6 | 15.8 | 24.1 | 14.9 | 10.8 | 18.4 | 16.0 | 0 | 100 % / 21 mm |
| landscape | 20cm | 2 | DONE | 5.7 | 15.9 | 24.0 | 13.9 | 9.8 | 17.1 | 16.6 | 0 | 100 % / 21 mm |
| landscape | 15cm | 1 | DONE | 4.6 | 12.1 | 21.9 | 12.8 | 7.7 | 13.6 | 15.7 | 0 | 100 % / 21 mm |
| landscape | 15cm | 2 | DONE | 4.6 | 13.3 | 21.9 | 12.2 | 8.6 | 14.6 | 16.6 | 0 | 100 % / 21 mm |
| landscape | 10cm | 1 | DONE | 4.3 | 7.1 | 22.0 | 11.3 | 7.1 | 14.0 | 16.8 | 0 | 87 % / 21 mm |
| landscape | 10cm | 2 | DONE | 4.4 | 8.3 | 22.0 | 11.2 | 7.1 | 12.3 | 16.4 | 0 | 88 % / 21 mm |

## Per mode (means; min clearance and max errors are the worst flight)

| mode | done | clearance RMSE (cm) | min true clearance (cm) | vision RMS (mm) | optimistic p99 (mm) | position RMS (mm) | position max (mm) | cross-track max (mm) |
|---|---|---|---|---|---|---|---|---|
| 20cm | 4/4 | 6.6 | 15.8 | 32.9 | 13.2 | 9.9 | 20.5 | 16.6 |
| 15cm | 4/4 | 5.9 | 12.1 | 34.8 | 12.1 | 8.2 | 16.1 | 16.6 |
| 10cm | 4/4 | 5.5 | 7.1 | 32.0 | 10.3 | 7.0 | 14.0 | 16.8 |

Simulated TF-Luna (logged only): valid 95 % of FOLLOW samples, error RMS 21 mm against the true clearance under it.
