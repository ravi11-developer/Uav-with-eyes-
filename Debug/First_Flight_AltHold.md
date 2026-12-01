# First flight in AltHold: exact steps (FS-i6X, Mode 2)

## Your controls (checked on the board 2026-11-30)
| Control | Position | Effect |
|---|---|---|
| **SwA** (kill switch, ch5) | **back** (away from you) | **RUN**: motors allowed |
| | **front** (toward you) | **STOP**: motors off at once; arming refused |
| **SwC** (mode, ch6) | back | Stabilize (don't use for now) |
| | **middle** | **AltHold**: use this |
| | front | AltHold |
| **Left stick** up/down | throttle | In AltHold: **centre = hold height**, above centre = climb (max 0.5 m/s), below centre = descend (max 0.3 m/s) |
| **Left stick** left/right | yaw | Turns the nose. **Don't use in the air** for the first flights (only for arming/disarming). |
| **Right stick** forward/back | pitch | Forward = drone tilts nose down and **moves away from you**; back = moves toward you |
| **Right stick** left/right | roll | Right = drone **moves to your right**; left = moves to your left |

These directions are true when you stand **behind** the drone with its **nose pointing away from you**.
The nose is the side the Pixhawk arrow points to (between motor 1 front-right and motor 3 front-left).

## A. Setup (before the battery)
1. **Area:** at least 3 m clear around, nobody near. Level, **non-slip** floor (rubber mat or carpet). Safety glasses.
2. **Tether:** a line ≤ 1.5 m tied to the **frame centre** (not an arm), the other end to something heavy. It must stop the drone before it reaches anything.
3. **Battery:** fully charged (3S: about 12.6 V on a multimeter).
4. **Transmitter ON first.** Set: **SwA = front (STOP)**, **SwC = middle (AltHold)**, **left stick fully down**, right stick centred, all trims centred.
5. **Check SwA once (QGC on USB, battery unplugged):** Vehicle Setup → Radio. Channel 5 must read **high (~2000) with SwA front** and **low (~1000) with SwA back**. If it's the other way round, swap "front" and "back" for SwA everywhere in this sheet.
6. Put the drone on the floor, **nose pointing away from you**. Stand **behind** it, 2–3 m back.

## B. Power up and arm
1. Plug in the flight battery. **Don't touch or move the drone for 10 seconds** (gyro calibration). The ESCs beep.
2. Pixhawk LED: **flashing yellow** = a pre-arm check failed → don't fly. Connect QGC by USB and read the message
   (for "Battery 1 low voltage" with a full battery, calibrate the voltage: Vehicle Setup → Power).
   **Unplug the USB cable before flying.**
3. Flip **SwA back (RUN)**.
4. **Arm:** left stick **fully down and fully RIGHT** (bottom-right corner). Hold until the motors start spinning slowly (a few seconds), then let the stick come back to the centre horizontally. **Throttle stays fully down.**
   - If it doesn't arm: the LED flashes yellow, or the board needs the stick held longer. Never arm with the drone in your hand.
   - It disarms by itself if you leave it on the ground for 10 s without taking off. Just arm again.

## C. Take-off (AltHold)
1. Move the **left stick up to the centre** (half way, stick vertical). The drone **stays on the ground**. In AltHold, at or below centre it won't lift, and it doesn't build up the tilt correction.
2. Push the **left stick up to about 3/4** (clearly above centre). The drone **lifts straight off** and climbs slowly (max 0.5 m/s).
   - Don't creep. Once you're past the centre, ArduCopter does the take-off by itself.
3. At about **0.5 m** (knee height), bring the **left stick back to the centre**. It now **holds that height by itself**. Leave the left stick at the centre.

## D. Hovering: using the right stick
AltHold holds **height only, not position**. The drone will drift slowly, and **you** stop it with the right stick.
1. **Watch the drone, not the transmitter.**
2. If it drifts, **nudge the right stick the opposite way**, then let it spring back to the centre:
   - drifting **to the left** → small nudge **right**
   - drifting **to the right** → small nudge **left**
   - drifting **away from you** → small nudge **back** (toward you)
   - drifting **toward you** → small nudge **forward**
3. **Tiny movements:** about **1 cm of stick travel**, for less than a second. Full stick = 30° tilt, which is far too much near the floor.
4. Correct early, while the drift is still slow. Expect a few small corrections every second at first; that's normal.
5. Height going up or down slowly: tiny left-stick moves around the centre.
6. First flight: **20–30 seconds of hover**, then land.

## E. Landing
1. Right stick centred. Move the **left stick to about 1/4** (below centre). The drone **descends slowly** (max 0.3 m/s).
2. When it touches down, push the **left stick fully down** and keep it there. The motors drop to idle within about a second.
3. **Disarm:** left stick **fully down and fully LEFT** (bottom-left corner) until the motors stop.
4. Flip **SwA front (STOP)**. **Unplug the battery.** Then turn off the transmitter.

## F. Emergency
- **Anything wrong** (tips, hits something, tether tight, goes toward a person): **flip SwA front (STOP)**. The motors stop at once and the drone drops. From 0.5 m that's fine.
- **Drifting away and you can't stop it:** left stick fully down (descend), or SwA STOP.
- **Slides on the floor during take-off instead of lifting:** left stick fully down, disarm, and send me the log.

## G. After the flight
Close QGC, connect USB and tell me. I'll download the log and check: throttle output during the climb (should go above 0.35),
no motor stuck at 1180, small roll/pitch imbalance, and the learned hover throttle (`MOT_THST_HOVER`).
