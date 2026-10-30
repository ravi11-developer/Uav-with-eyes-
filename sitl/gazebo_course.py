"""Put the fake-terrain course into the running Gazebo world (visual + collision boxes), so the 3D
view (gzclient) shows what the vision pipeline is looking at. Boxes are laid along the iris'
current heading starting at its current position (= the course origin at arming).

    python -m sitl.gazebo_course            # container 'pushpak-px4' must be running
"""
from __future__ import annotations

import math
import subprocess

from clearance_sources.fake_terrain import COURSES

NAME = "pushpak-px4"
WIDTH = 0.6                      # box width across the course (m)


def sh(cmd: str) -> str:
    return subprocess.run(["docker", "exec", NAME, "bash", "-c", cmd], capture_output=True, text=True, timeout=30).stdout


def sdf(name, size, rgb, pitch=0.0):
    sx, sy, sz = size
    return f"""<?xml version='1.0'?><sdf version='1.6'><model name='{name}'><static>true</static>
<link name='l'><pose>0 0 0 0 {pitch} 0</pose>
<collision name='c'><geometry><box><size>{sx} {sy} {sz}</size></box></geometry></collision>
<visual name='v'><geometry><box><size>{sx} {sy} {sz}</size></box></geometry>
<material><ambient>{rgb} 1</ambient><diffuse>{rgb} 1</diffuse></material></visual></link></model></sdf>"""


def main():
    pose = sh("gz model -m iris -p").split()
    x0, y0, yaw = float(pose[0]), float(pose[1]), float(pose[5])
    cx, cy = math.cos(yaw), math.sin(yaw)
    cardboard = "0.72 0.55 0.36"
    for i, f in enumerate(COURSES["course"]):
        L = f.x1 - f.x0
        if f.h0 == f.h1:                                   # box
            size, z, pitch, mid = (L, WIDTH, f.h0), f.h0 / 2, 0.0, (f.x0 + f.x1) / 2
        else:                                              # ramp: a tilted plank along the slope
            slope = math.atan2(f.h1 - f.h0, L)
            size, z, pitch, mid = (math.hypot(L, f.h1 - f.h0), WIDTH, 0.01), (f.h0 + f.h1) / 2, -slope, (f.x0 + f.x1) / 2
        name = f"course_{i}"
        sh(f"cat > /tmp/{name}.sdf <<'XML'\n{sdf(name, size, cardboard, pitch)}\nXML")
        sh(f"gz model -m {name} -d >/dev/null 2>&1; gz model --spawn-file=/tmp/{name}.sdf --model-name={name} "
           f"-x {x0 + cx * mid:.4f} -y {y0 + cy * mid:.4f} -z {z:.4f} -Y {yaw:.4f}")
        print(f"{name}: {f.name:18s} x {f.x0:.2f}-{f.x1:.2f} m, h {max(f.h0, f.h1) * 100:.0f} cm")


if __name__ == "__main__":
    main()
