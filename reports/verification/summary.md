# ArduCopter SITL acceptance (2026-11-28 14:31)

> **Stereo method, kept as history (2026-12-01).** The drone now uses one OV9281 + ArUco markers; current results:
> `reports/nomocap/summary.md`, `reports/method_comparison.md`, `reports/technical_report_draft.md` §8.

ArduCopter 4.7.3 SITL (X quad), Pushpak params, reboot before every flight. min = lowest TRUE clearance in FOLLOW; opt = vision's max optimistic error.

| course | mode | source | result | min | vision max optimistic |
|---|---|---|---|---|---|
| course | 20cm | fake | DONE | 0.179 m | – |
| course | 20cm | vision | DONE | 0.178 m | +0.0017 |
| course | 15cm | fake | DONE | 0.132 m | – |
| course | 15cm | vision | DONE | 0.128 m | +0.0027 |
| course | 10cm | fake | DONE | 0.075 m | – |
| course | 10cm | vision | DONE | 0.076 m | +0.0021 |
| landscape | 20cm | fake | DONE | 0.172 m | – |
| landscape | 20cm | vision | DONE | 0.163 m | +0.0024 |
| landscape | 15cm | fake | DONE | 0.125 m | – |
| landscape | 15cm | vision | DONE | 0.131 m | +0.0023 |
| landscape | 10cm | fake | DONE | 0.072 m | – |
| landscape | 10cm | vision | DONE | 0.077 m | +0.0027 |
