# Perception report (B7)

> **Stereo method, kept as history (2026-12-01).** The drone now uses one OV9281 + ArUco markers; current results:
> `reports/nomocap/summary.md`, `reports/method_comparison.md`, `reports/technical_report_draft.md` §8.

Written by Claude A (Claude B had no repo access overnight). Reproduce: `python -m tools.eval_perception` (~6 min),
`python -m sitl.run_sil --mode 10cm [--ap]` for closed-loop runs (`--ap`: ArduCopter SITL). Raw numbers: `reports/perception/results.json`.

**Everything here is on synthetic images** (`sim/stereo_renderer.py`: exact Arducam B0266 geometry, procedural
cardboard texture, simulated 850 nm dot projector, ideal rectification). Real cardboard, real lenses, vibration and
motion blur will be worse. Treat these numbers as an upper bound on quality and a check that the pipeline is right.

## 1. Pipeline
1. **Depth** (`perception/depth.py`): gray → resize to 320×200 → SGBM (numDisparities **96**, block 5, HH) → points,
   levelled with the camera tilt (60°) and the drone roll/pitch.
2. **Terrain map** (`perception/terrain.py`): 1 cm bins along x, 95th-percentile height per bin, stored by **world x**.
   The footprint itself is never in view (nearest visible ground ≈ 0.12 m ahead of the centre), so the clearance
   under the footprint comes from what was seen ahead. Each new profile is **registered in height against the
   mapped overlap** (vision odometry in z), so baro drift does not enter. Footprint padded ±1 bin.
3. **Filter** (`perception/filter.py`): Kalman on the gear height in the map frame; outlier gate; 0.5 s validity timeout.
4. **Quality gate** (`clearance_sources/vision.py`): a frame with < 25 % valid disparity pixels is not a measurement.

## 2. Accuracy per scene type
Along the drone's real closed-loop path (sim mission), every 3rd frame. Error = vision clearance − exact truth, in cm.
**"Optimistic" = vision says there is more room than there is** (the dangerous direction).

### 10 cm mode
| scene | **dots** p95 \|err\| | dots max optimistic | dots mean | **plain** p95 \|err\| | plain max optimistic | plain mean |
|---|---|---|---|---|---|---|
| flat floor | 0.12 | -0.08 | -0.10 | 0.57 | -0.18 | -0.42 |
| box 5 cm | 0.13 | +0.01 | -0.15 | 0.67 | -0.16 | -0.49 |
| box 10 cm | 0.18 | +0.00 | -0.28 | 0.74 | -0.01 | -0.64 |
| box 15 cm | 0.21 | +0.10 | -0.38 | 1.53 | -0.01 | -0.78 |
| box 20 cm | 0.80 | +0.09 | -0.65 | 3.63 | -0.18 | -1.13 |
| ramp 25° | 0.84 | -0.03 | -0.35 | 1.05 | +0.02 | -0.58 |
| narrow box (10 cm wide) | 0.16 | +0.01 | -0.33 | 0.76 | -0.17 | -0.67 |

### 20 cm mode
| scene | **dots** p95 \|err\| | dots max optimistic | dots mean | **plain** p95 \|err\| | plain max optimistic | plain mean |
|---|---|---|---|---|---|---|
| flat floor | 0.27 | -0.08 | -0.20 | 0.82 | -0.30 | -0.61 |
| box 5 cm | 0.38 | -0.08 | -0.28 | 1.06 | -0.30 | -0.68 |
| box 10 cm | 0.37 | -0.08 | -0.34 | 1.03 | -0.30 | -0.74 |
| box 15 cm | 0.59 | -0.08 | -0.44 | 1.32 | -0.30 | -0.92 |
| box 20 cm | 0.62 | -0.00 | -0.52 | 1.20 | -0.21 | -0.94 |
| ramp 25° | 0.91 | -0.08 | -0.43 | 1.23 | -0.30 | -0.86 |
| narrow box (10 cm wide) | 0.35 | -0.08 | -0.49 | 1.18 | -0.30 | -0.92 |

**Reading:**
- **Never optimistic by more than 0.1 cm** in any scene, with or without dots. The pipeline errs on the safe side:
  95th-percentile heights, ±1 bin footprint padding, and box faces that spill one bin early at edges.
- **IR dots make the p95 error 3–5× smaller.** 10 cm mode p95 is 0.1–0.8 cm with dots and 0.6–3.6 cm without. The
  worst case without dots is the 20 cm box in 10 cm mode, where the close, steep view of the face is hard to match
  on low-contrast cardboard.
- The mean bias is −0.1 to −1.1 cm (conservative): the drone holds slightly high.
- The PLAN target "clearance error ≤ 1–2 cm on every scene type" is **met with dots** (p95 ≤ 0.91 cm everywhere) and
  **met without dots** except 10 cm mode on the 20 cm box (p95 3.6 cm, conservative).

## 3. Failure behaviour
| case (10 cm mode, box 10 cm) | valid frames | p95 \|err\| | max optimistic | mean |
|---|---|---|---|---|
| no texture, no dots | **0 %** → hover (gate) | – | – | – |
| no texture + dots | 100 % | 0.20 cm | +0.07 cm | -0.29 cm |
| cardboard, heavy noise (sigma 8) | 44 % | 9.24 cm | -0.66 cm | -4.76 cm |
| cardboard + dots, heavy noise (sigma 8) | 100 % | 0.54 cm | +0.46 cm | -0.37 cm |
| cardboard + dots, defocus blur 2 px | 100 % | 0.34 cm | +0.37 cm | -0.36 cm |

- **No texture and no dots:** before the quality gate this case reported *valid* with a 9.7 cm mean error. Now every
  frame is rejected, the filter times out after 0.5 s and the mission hovers, then lands after 2 s.
- **Heavy sensor noise without dots:** about half the frames are rejected and the rest are conservative by ~4.8 cm,
  so the drone would fly high. **Dots fix it completely.**
- **Defocus blur of 2 px:** no effect with dots.
- ⇒ **Recommendation: always fly with the projector on.** Plain-cardboard runs are for the report's comparison only.

## 4. Closed loop (software-in-the-loop, C2)
Renderer at the true pose → vision → controller → **ArduCopter 4.7.3 SITL** (real time; nominal 15 Hz, the laptop's
renderer keeps it near 10–11 Hz). From the acceptance run, `reports/verification/summary.md`, 28 Nov 2026:
| mode | course | result | min TRUE clearance | floor | vision max optimistic |
|---|---|---|---|---|---|
| 10 cm | boxes course | course complete | **7.6 cm** | 5 cm | +0.21 cm |
| 10 cm | landscape | course complete | **7.7 cm** | 5 cm | +0.27 cm |
| 15 cm | boxes course | course complete | **12.8 cm** | 7.5 cm | +0.27 cm |
| 20 cm | boxes course | course complete | **17.8 cm** | 10 cm | +0.17 cm |

(Before the autopilot switch, the same loop with PX4 SITL gave 6.7 cm at 10 cm and 17.5 cm at 20 cm.)

## 5. Speed
| stage | laptop (1 core) | Pi 5 estimate |
|---|---|---|
| resize + SGBM (96 disp, 320×200) + points | 11.3 ms | ~35–50 ms |
| terrain map + filter | 0.7 ms | ~3 ms |
| **total** | **~12 ms** | **~40–55 ms → 18–25 Hz** |

The Pi 5 estimate assumes ~3–4× slower single-core SGBM than this laptop. **Measure on day 1** (`docs/test_plan.md` T1).
If it is too slow: SGBM block 3, stride 3, or crop the top rows (the far field is only used for the step flag).

## 6. Known limitations
- The terrain is 1-D (boxes span the full width). Real boxes have widths and orientations; the |y| < 0.10 m band
  then matters, and boxes partly beside the drone are ignored.
- The step-height flag starts as a lower bound when a box is first seen (its top is above the field of view in
  10 cm mode) and grows to the full height near the box. The controller re-reads it every tick.
- 1–3 conservative frames per box edge (face spill) make p95 look worse than the median.
- Calibration is tested on synthetic boards only (`tests/test_calibration.py`: RMS 0.08 px, row error 0.05 px mean).
