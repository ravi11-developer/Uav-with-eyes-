# PX4 SITL acceptance (2026-10-31 05:55)

Fresh PX4 v1.14.3 container per flight. min = lowest TRUE clearance in FOLLOW; opt = vision's max optimistic error.

| course | mode | source | result | min | vision max optimistic |
|---|---|---|---|---|---|
| course | 20cm | fake | DONE | 0.183 m | – |
| course | 20cm | vision | DONE | 0.187 m | +0.0005 |
| course | 15cm | fake | DONE | 0.131 m | – |
| course | 15cm | vision | DONE | 0.137 m | +0.0002 |
| course | 10cm | fake | DONE | 0.076 m | – |
| course | 10cm | vision | DONE | 0.074 m | +0.0009 |
| landscape | 20cm | fake | DONE | 0.186 m | – |
| landscape | 20cm | vision | DONE | 0.185 m | +0.0013 |
| landscape | 15cm | fake | DONE | 0.133 m | – |
| landscape | 15cm | vision | DONE | 0.126 m | +0.0011 |
| landscape | 10cm | fake | DONE | 0.074 m | – |
| landscape | 10cm | vision | DONE | 0.072 m | +0.0015 |
