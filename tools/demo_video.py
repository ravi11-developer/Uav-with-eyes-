"""Demo recording: PX4 SITL (or the Python model) flown by the vision pipeline, rendered to an MP4.

    sitl/fresh_px4.sh && python -m tools.demo_video --px4 --mode 10cm --out reports/demo/demo_10cm.mp4
    python -m tools.demo_video --mode 20cm --terrain box10          # no PX4, Python vehicle model

Every control tick: the vehicle's TRUE pose -> renderer (what the Arducam pair sees) -> VisionSource
(SGBM -> terrain map -> Kalman) -> controller -> vehicle. Nothing is pre-recorded or trained.
Each video frame shows: left camera image (+ IR dots), SGBM disparity, a side view (true terrain,
drone body, camera view cone, the 3D points the stereo saw this tick, estimated vs true clearance),
and a status bar.
"""
from __future__ import annotations

import argparse
import math
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import cv2
import numpy as np

from clearance_sources import load_config
from clearance_sources.fake_terrain import COURSE_END_X, FakeTerrainSource
from clearance_sources.vision import VisionSource
from flight.mission import Mission

W, H = 1280, 720
BG = (36, 30, 24)
INK = (235, 232, 226)
DIM = (150, 140, 128)
ORANGE = (40, 110, 240)
GREEN = (110, 200, 120)
BLUE = (230, 160, 60)


class Recorder:
    """Wraps the vision source to keep this tick's images, disparity and points for drawing."""

    def __init__(self, vision: VisionSource):
        self.v = vision
        self.left = self.disp = self.pts = None
        frames, depth = vision.frames, vision.depth
        read, compute = frames.read, depth.compute

        def read_hook(*a):
            out = read(*a)
            self.left = out[0]
            return out

        def compute_hook(*a, **k):
            res = compute(*a, **k)
            self.disp, self.pts = res.disparity, res.points_level
            return res
        frames.read = read_hook
        depth.compute = compute_hook


def side_view(img, x0, y0, w, h, terrain, half, x_drone, gear_h, pts, est_c, true_c, cfg):
    """Side view, 1 px = 2 mm, window follows the drone."""
    cv2.rectangle(img, (x0, y0), (x0 + w, y0 + h), (52, 44, 36), -1)
    s = 500.0                                   # px per metre
    xmin = x_drone - 0.45
    ground_y = y0 + h - 40

    def P(x, z):
        return int(x0 + (x - xmin) * s), int(ground_y - z * s)
    xs = np.linspace(xmin, xmin + w / s, 400)
    poly = [P(x, terrain.height(x)) for x in xs] + [P(xs[-1], -0.1), P(xs[0], -0.1)]
    cv2.fillPoly(img, [np.array(poly, np.int32)], (70, 95, 125))          # cardboard
    for i in range(len(xs) - 1):
        cv2.line(img, P(xs[i], terrain.height(xs[i])), P(xs[i + 1], terrain.height(xs[i + 1])), (120, 160, 200), 2)
    # stereo points seen this tick (level frame -> world)
    if pts is not None and len(pts):
        sel = pts[np.abs(pts[:, 1]) < 0.10][::3]
        for px, _, pz in sel:
            cv2.circle(img, P(x_drone + px, gear_h + pz), 1, GREEN, -1)
    # drone: gear, body, props, camera + view cone
    cv2.line(img, P(x_drone - half, gear_h), P(x_drone + half, gear_h), INK, 3)                 # skids / footprint
    for dx in (-0.06, 0.06):
        cv2.line(img, P(x_drone + dx, gear_h), P(x_drone + dx, gear_h + 0.12), INK, 2)
    cv2.rectangle(img, P(x_drone - 0.09, gear_h + 0.15), P(x_drone + 0.09, gear_h + 0.12), INK, -1)
    for dx in (-0.16, 0.16):
        cv2.line(img, P(x_drone + dx - 0.12, gear_h + 0.17), P(x_drone + dx + 0.12, gear_h + 0.17), DIM, 2)
    cam = (x_drone + 0.10, gear_h + 0.12)
    for ang in (60 - 25.6, 60 + 25.6):
        a = math.radians(ang)
        cv2.line(img, P(*cam), P(cam[0] + 0.6 * math.cos(a), cam[1] - 0.6 * math.sin(a)), (90, 90, 160), 1)
    cv2.circle(img, P(*cam), 5, ORANGE, -1)
    # clearance arrows: estimated (orange) vs true (blue)
    if est_c is not None and math.isfinite(est_c):
        cv2.arrowedLine(img, P(x_drone - 0.03, gear_h), P(x_drone - 0.03, gear_h - est_c), ORANGE, 2, tipLength=.15)
    cv2.arrowedLine(img, P(x_drone + 0.03, gear_h), P(x_drone + 0.03, gear_h - true_c), BLUE, 2, tipLength=.15)
    # scale bar 10 cm
    cv2.line(img, (x0 + 20, y0 + h - 15), (x0 + 20 + int(0.1 * s), y0 + h - 15), INK, 2)
    cv2.putText(img, "10 cm", (x0 + 30 + int(0.1 * s), y0 + h - 10), cv2.FONT_HERSHEY_SIMPLEX, .45, INK, 1, cv2.LINE_AA)
    cv2.putText(img, "side view: green = 3D points the stereo saw this tick", (x0 + 12, y0 + 22),
                cv2.FONT_HERSHEY_SIMPLEX, .5, DIM, 1, cv2.LINE_AA)


class LiveStream:
    """Serves the newest frame as MJPEG on http://127.0.0.1:<port>/ (open it in Chrome: a live window)."""

    def __init__(self, port: int = 8765):
        self.jpg = None
        self.cond = threading.Condition()
        live = self

        class H(BaseHTTPRequestHandler):
            def log_message(self, *a):
                pass

            def do_GET(self):
                if self.path != "/stream":
                    page = (b"<html><head><title>Pushpak live</title></head><body style='margin:0;background:#181e24'>"
                            b"<img src='/stream' style='width:100%;height:auto;display:block'></body></html>")
                    self.send_response(200)
                    self.send_header("Content-Type", "text/html")
                    self.end_headers()
                    self.wfile.write(page)
                    return
                self.send_response(200)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                self.end_headers()
                try:
                    while True:
                        with live.cond:
                            live.cond.wait(timeout=2)
                            jpg = live.jpg
                        if jpg is None:
                            continue
                        self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + jpg + b"\r\n")
                except (BrokenPipeError, ConnectionResetError):
                    pass
        self.server = ThreadingHTTPServer(("127.0.0.1", port), H)
        threading.Thread(target=self.server.serve_forever, daemon=True).start()

    def push(self, img):
        ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 80])
        if ok:
            with self.cond:
                self.jpg = buf.tobytes()
                self.cond.notify_all()


def text(img, s, org, scale=.6, color=INK, thick=1):
    cv2.putText(img, s, org, cv2.FONT_HERSHEY_SIMPLEX, scale, color, thick, cv2.LINE_AA)


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--mode", default="10cm")
    ap.add_argument("--terrain", default="course")
    ap.add_argument("--px4", action="store_true")
    ap.add_argument("--url", default="udpin:0.0.0.0:14540")
    ap.add_argument("--rate", type=float, default=15)
    ap.add_argument("--out", default="reports/demo/demo.mp4")
    ap.add_argument("--live", action="store_true", help="also stream live to http://127.0.0.1:8765/")
    ap.add_argument("--wait-s", type=float, default=0.0, help="pause before take-off (time to open the viewers)")
    a = ap.parse_args(argv)
    live = LiveStream() if a.live else None
    if live:
        print("live view: http://127.0.0.1:8765/", flush=True)

    cfg = load_config(a.mode)
    cfg["rate_hz"] = a.rate
    if a.px4:
        from flight.bridge import MavlinkBridge
        veh = MavlinkBridge(a.url, rate_hz=cfg["rate_hz"], ground_truth=True)
    else:
        from sitl.sim_vehicle import SimVehicle
        veh = SimVehicle(dt=1 / cfg["rate_hz"])
    vision = VisionSource(cfg, terrain=a.terrain, clock=veh.time)
    rec = Recorder(vision)
    truth = FakeTerrainSource(cfg, terrain=a.terrain, clock=veh.time)
    m = Mission(cfg, veh, vision, course_end_x=COURSE_END_X.get(a.terrain, 2.5))

    out = Path(a.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    vw = cv2.VideoWriter(str(out), cv2.VideoWriter_fourcc(*"mp4v"), a.rate, (W, H))
    orig_tick = m.tick
    t_start = [None]
    trace = []

    def tick():
        orig_tick()
        r = m.log[-1]
        if t_start[0] is None:
            t_start[0] = r.t
        x, gear_h = r.x, -r.z
        true_c = truth.truth((x, 0, r.z))
        est_c = r.clearance_m
        trace.append((r.t - t_start[0], est_c, true_c, r.target_m))
        img = np.full((H, W, 3), BG, np.uint8)
        # camera image + disparity
        if rec.left is not None:
            cam = cv2.resize(rec.left, (560, 350), interpolation=cv2.INTER_NEAREST)
            img[50:400, 20:580] = cv2.cvtColor(cam, cv2.COLOR_GRAY2BGR)
        if rec.disp is not None:
            d = np.nan_to_num(rec.disp, nan=0)
            dc = cv2.applyColorMap(np.clip(d / 96 * 255, 0, 255).astype(np.uint8), cv2.COLORMAP_TURBO)
            dc[rec.disp != rec.disp] = (40, 40, 40)
            img[50:400, 600:1160] = cv2.resize(dc, (560, 350), interpolation=cv2.INTER_NEAREST)
        text(img, "left camera (OV9281, 850 nm dots)", (20, 38), .55, DIM)
        text(img, "SGBM disparity (near = red)", (600, 38), .55, DIM)
        side_view(img, 20, 420, 760, 280, truth.terrain, truth.half, x, gear_h, rec.pts, est_c, true_c, cfg)
        # numbers + clearance trace
        x1 = 800
        text(img, f"{'PX4 SITL' if a.px4 else 'Python vehicle'}  |  {cfg['mode']} mode", (x1, 445), .65)
        text(img, f"state  {r.state} / {r.phase}", (x1, 480), .6, DIM)
        text(img, f"x along course   {x:5.2f} m   ({truth.terrain.label(x)})", (x1, 510), .55)
        text(img, f"vision clearance {est_c * 100 if math.isfinite(est_c) else float('nan'):5.1f} cm", (x1, 545), .65, ORANGE, 2)
        text(img, f"true clearance   {true_c * 100:5.1f} cm", (x1, 575), .65, BLUE, 2)
        text(img, f"target {r.target_m * 100:4.1f} cm   floor {cfg['failsafe_floor_m'] * 100:.1f} cm", (x1, 605), .55, DIM)
        # trace of the last 20 s
        tr = np.array(trace[-int(20 * a.rate):])
        gx0, gy0, gw, gh = x1, 620, 450, 80
        cv2.rectangle(img, (gx0, gy0), (gx0 + gw, gy0 + gh), (52, 44, 36), -1)
        if len(tr) > 1:
            tt = (tr[:, 0] - tr[-1, 0] + 20) / 20 * gw

            def yy(v):
                return gy0 + gh - np.clip(np.nan_to_num(v, nan=0) / 0.4 * gh, 0, gh)
            for col, idx in ((BLUE, 2), (ORANGE, 1), (DIM, 3)):
                p = np.column_stack([gx0 + tt, yy(tr[:, idx])]).astype(np.int32)
                cv2.polylines(img, [p], False, col, 1, cv2.LINE_AA)
        text(img, "clearance, last 20 s (0-40 cm)", (gx0 + 4, gy0 + 14), .42, DIM)
        vw.write(img)
        if live:
            live.push(img)
    m.tick = tick
    if a.wait_s > 0:
        import time
        print(f"taking off in {a.wait_s:.0f} s", flush=True)
        time.sleep(a.wait_s)
    result = m.run()
    vw.release()
    if a.px4:
        veh.close()
    f = [r for r in m.log if r.state == "FOLLOW"]
    tr = [truth.truth((r.x, 0, r.z)) for r in f]
    print(f"result={result}  frames={len(m.log)}  min true clearance {min(tr) * 100:.1f} cm  -> {out}")
    return 0 if result == "DONE" else 1


if __name__ == "__main__":
    raise SystemExit(main())
