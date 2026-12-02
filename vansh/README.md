# Mocap test: rigid body position relative to your own 0,0,0, in cm, on the Raspberry Pi

```
Motive PC (Motive Tracker 2.3)  --NatNet over Wi-Fi "Random"-->  Raspberry Pi: vansh/mocap_relative.py
   4 cameras see the markers           position + rotation, ~100 Hz          prints x, y, z (cm) and yaw, pitch, roll
```

Files:
- `mocap_relative.py`: the receiver (runs on the Pi).
- `test_mocap_relative.py`: checks of the axis maths (`python3 -m pytest vansh -q`).
- `natnet/`: put OptiTrack's NatNet Python client here (step B1).
- `photos/`: screenshots of the lab's Motive.

## The three sets of axes

| Axes | Where 0,0,0 is | Directions | Units |
|---|---|---|---|
| **Motive world** | Grid centre (set by the lab's calibration) | **Y up**, X and Z flat on the floor | metres |
| **Rigid body** (your object) | Centre of its markers | At creation: same as Motive's (red X, green Y, blue Z) | |
| **Global** (what the script prints) | **The spot you choose** | **x forward, y left, z up** | **cm, degrees** |

The script makes the global axes from one of these (`--origin`):
- `start` (default): **the object itself**. When the script starts, or when you press **Enter**, the object's
  position becomes 0,0,0 and the direction its front points becomes +x.
- `ref`: a **second marker set lying still on the floor** (for example the lab's calibration square, made into a
  second rigid body) marks 0,0,0 and +x. Use this when you want the same 0,0,0 every day.
- `motive`: Motive's own grid centre and axes, only converted to cm and z-up.

"Up" is always taken from Motive's floor calibration. If the object is slightly tilted when you zero, the global
axes are not tilted.

Motive's own origin is not changed. Re-doing the **Ground Plane** calibration would move the origin for everyone
who uses the system. Don't press anything in the **Camera Calibration** panel.

## A. On the Motive PC

1. **Put the object at your 0,0,0 spot.** Stick tape on the floor inside the tracking area, near the grid centre.
   Put the object on it with its **front pointing along Motive's red X arrow** (shown in the bottom-left of the 3D
   view). Draw around it so you can put it back in the same place.
2. **Make it a rigid body.** Click the **arrow** (select) tool, drag a box around its markers (the bottom-right
   corner of the 3D view shows "4 Selected"), then **right-click → Rigid Body → Create From Selected Markers**
   (**Ctrl+T**). Because the object was lined up with red X, the rigid body's own +X is the object's front.
3. **Note its Streaming ID.** Click the rigid body, then look in the **Properties** pane (Streaming ID / User
   Data, usually `1`). You can also rename it, for example `test_object`.
4. *(Only for `--origin ref`)* Put a second marker set flat on the floor at the origin, its front along the
   direction you want as +x, and make it a rigid body too. Note its Streaming ID (e.g. `2`). Don't move it again.
5. **Turn on streaming.** Go to **View → Data Streaming**:
   - Broadcast Frame Data: **on**
   - Local Interface: the PC's **IP address on the "Random" network** (not loopback / 127.0.0.1)
   - Rigid Bodies: **on**
   - Up Axis: **Y Up**
   - Transmission Type: **Unicast** (multicast rarely passes through a phone hotspot)
6. **Find the PC's IP address.** Open Windows **Command Prompt** and run `ipconfig`. Use the IPv4 address of the
   adapter that is on the hotspot. It should start with `10.247.81.` like the Pi (`10.247.81.19`). Test with
   `ping 10.247.81.19`. If the PC is on USB tethering and gets a different-looking address, the Pi probably can't
   reach it. Join the PC to "Random" over Wi-Fi instead.

## B. On the Raspberry Pi (`ssh <pi-user>@raspberrypi.local`; the password is kept off GitHub, ask the team)

1. **NatNet client: already installed.** `vansh/natnet/` on the laptop and the Pi holds `NatNetClient.py`,
   `DataDescriptions.py`, `MoCapData.py` and `PythonSample.py` from OptiTrack's **NatNet SDK 4.1**
   (`Samples/PythonClient/`, downloaded from
   `https://s3.amazonaws.com/naturalpoint/software/NatNetSDK/NatNet_SDK_4.1.zip`). They are git-ignored, so copy
   them again on a new machine. The 4.1 client reads Motive 2.3's NatNet 3.x stream. If **unicast** connects but
   no data arrives, switch Motive to **Multicast** and add `--multicast` (older Motive versions send unicast data
   to a different port than this client listens on).
2. **Can the Pi reach the Motive PC?** `ping <Motive-PC-IP>`. If this fails while the PC can ping the Pi, allow
   Motive through the Windows Firewall (UDP ports 1510 and 1511).
3. **Try the script without Motive** (a fake object driving a circle):
   ```
   cd ~/pushpak-vimaan-terrain-clearance
   python3 vansh/mocap_relative.py --demo
   ```
   Press **Enter** to re-zero, then **q** and **Enter** to quit.
4. **Run it for real.** Keep the object still on the tape for the first second while it zeroes:
   ```
   python3 vansh/mocap_relative.py --server <Motive-PC-IP> --id 1
   ```
   Output (5 lines per second):
   ```
   x    10.02  y    -0.11  z     0.04 cm | yaw     0.3  pitch    0.1  roll   -0.2 deg |  120 Hz
   ```
   - **Enter**: the object's current position becomes the new 0,0,0
   - `--origin ref --ref-id 2`: 0,0,0 from the origin marker set instead
   - `--origin motive`: Motive's grid centre
   - `--csv run1.csv`: also save every sample (about 100 per second) to a file

## B'. Lab setup used: Motive PC → LAN cable → laptop → Wi-Fi → Pi

The Motive PC has no Wi-Fi. Over USB tethering the phone puts it on its own network (10.147.25.x), and the phone
doesn't pass traffic between that and the hotspot side (10.247.81.x) where the Pi is. So the laptop, which is on
both networks, passes the data along:

```
Motive PC 10.42.0.81 ──LAN cable── laptop 10.42.0.1 / 10.247.81.253 ──Wi-Fi "Random"── Pi 10.247.81.19
 Motive streams (multicast, 120 Hz)   vansh/mocap_relay.py  ──UDP 5005──>  vansh/mocap_relative.py --listen
```

Working setup (2026-12-02, tested end to end):

1. **Cable.** Plug an ordinary LAN cable into the Motive PC's Ethernet port and the laptop's Ethernet port.
2. **Laptop:** the wired profile **"Profile 2"** (NetworkManager, IPv4 method *shared*) gives the laptop
   `10.42.0.1` and hands the Motive PC an address by DHCP (it got `10.42.0.81`). The Motive PC's Ethernet stays
   on automatic (DHCP). If the cable profile isn't active: `nmcli connection up "Profile 2"`. Check:
   `ping 10.42.0.81`.
3. **Motive → Streaming pane:** Broadcast Frame Data **On**, Local Interface **10.42.0.81** (restart Motive if
   it isn't in the list: Motive reads the network adapters only at start-up), Rigid Bodies **On**, Up Axis
   **Y Up**, Transmission Type **Multicast**.
4. **Only one rigid body per object.** Several rigid bodies made from the same markers take turns owning them,
   and each one is "not tracked" in the other frames. Delete the extras.
5. **Laptop** (repo folder):
   ```
   python3 vansh/mocap_relay.py --server 10.42.0.81 --multicast
   ```
   It prints `forwarding 120 packets/s | rigid body IDs [16] | not tracked 0` (120 per rigid body).
6. **Pi** (`ssh <pi-user>@raspberrypi.local`):
   ```
   cd ~/pushpak-vimaan-terrain-clearance
   python3 vansh/mocap_relative.py --listen --id 16
   ```
   Same output and Enter-to-zero as in B4.

Notes on the OptiTrack client (handled in `mocap_relative.py`): on Linux its multicast data socket must be bound
to all addresses, not the client IP. It prints a line for every frame. Its first frame comes before Motive's
version is known and is misread. Rigid bodies without "tracking valid" are dropped.

## C. Accuracy test (ruler)

Zero the object on the tape, then move it **10 cm** each time and put it back on the tape in between:

| Move | Expected |
|---|---|
| 10 cm forward (the way its front points) | x ≈ +10, y ≈ 0, z ≈ 0 |
| 10 cm to its left | y ≈ +10 |
| 10 cm up (onto a 10 cm box) | z ≈ +10 |
| Turn it 90° to the left | yaw ≈ +90 |
| Back on the tape | all ≈ 0 |

Good: within **0.1–0.3 cm** of the ruler, and the other axes stay within a few mm. If a direction comes out with
the wrong sign or on the wrong axis, note which one and the numbers.
