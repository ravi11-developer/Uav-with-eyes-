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


def sh(cmd: str, tries: int = 4) -> str:
    """docker exec with retries: right after start-up (gzclient connecting) `gz` can stall."""
    for k in range(tries):
        try:
            return subprocess.run(["docker", "exec", NAME, "bash", "-c", cmd], capture_output=True, text=True,
                                  timeout=30).stdout
        except subprocess.TimeoutExpired:
            subprocess.run(["docker", "exec", NAME, "pkill", "-f", "^gz model"], capture_output=True)
            if k == tries - 1:
                raise
    return ""


def sdf(name, size, rgb, pitch=0.0):
    sx, sy, sz = size
    return f"""<?xml version='1.0'?><sdf version='1.6'><model name='{name}'><static>true</static>
<link name='l'><pose>0 0 0 0 {pitch} 0</pose>
<collision name='c'><geometry><box><size>{sx} {sy} {sz}</size></box></geometry></collision>
<visual name='v'><geometry><box><size>{sx} {sy} {sz}</size></box></geometry>
<material><ambient>{rgb} 1</ambient><diffuse>{rgb} 1</diffuse></material></visual></link></model></sdf>"""


def main(argv=None):
    import argparse
    ap = argparse.ArgumentParser()
    ap.add_argument("--course", default="course", choices=sorted(COURSES))
    a = ap.parse_args(argv)
    pose = []
    for _ in range(20):                                    # wait until Gazebo answers
        pose = sh("timeout 10 gz model -m iris -p").split()
        if len(pose) >= 6:
            break
    if len(pose) < 6:
        raise SystemExit("Gazebo did not report the iris pose")
    x0, y0, yaw = float(pose[0]), float(pose[1]), float(pose[5])
    cx, cy = math.cos(yaw), math.sin(yaw)
    colours = ["0.72 0.55 0.36", "0.64 0.48 0.30"]           # two cardboard tones, alternating
    n = 0
    for i, f in enumerate(COURSES[a.course]):
        L = f.x1 - f.x0
        # Boxes are one block; ramps are solid 1 cm slices (no floating planks).
        pieces = [(f.x0, f.x1, f.h0)] if f.h0 == f.h1 else [
            (f.x0 + k * L / max(1, round(L / 0.01)), f.x0 + (k + 1) * L / max(1, round(L / 0.01)),
             f.height(f.x0 + (k + 0.5) * L / max(1, round(L / 0.01))))
            for k in range(max(1, round(L / 0.01)))]
        for xa, xb, h in pieces:
            if h <= 0.001:
                continue
            name = f"course_{n}"
            n += 1
            mid = (xa + xb) / 2
            sh(f"cat > /tmp/{name}.sdf <<'XML'\n{sdf(name, (xb - xa + 0.0005, WIDTH, h), colours[i % 2])}\nXML")
            sh(f"timeout 20 gz model --spawn-file=/tmp/{name}.sdf --model-name={name} "
               f"-x {x0 + cx * mid:.4f} -y {y0 + cy * mid:.4f} -z {h / 2:.4f} -Y {yaw:.4f}")
        print(f"{f.name:18s} x {f.x0:.2f}-{f.x1:.2f} m, h {f.h0 * 100:.0f}->{f.h1 * 100:.0f} cm")
    print(f"{n} pieces spawned")


if __name__ == "__main__":
    main()
