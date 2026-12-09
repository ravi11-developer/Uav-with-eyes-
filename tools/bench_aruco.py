"""Bench check of the ArUco clearance pipeline on the Pi with the real OV9281 (docs/test_plan.md T1/T2).

Twice a second it prints, for the markers the camera sees (nearest four):
  dist   straight line from the lens to the marker centre
  plane  perpendicular distance from the lens to the marker's plane. With a marker flat on a table this is the
         lens height above the table at ANY camera angle: the tape-measure check without the drone.
  gear   height of the landing-gear bottom above that marker, using the mount in config/drone.yaml
         (tilt, portrait, height above the gear). Only right with the camera mounted on the drone.
and the pipeline's filtered clearance (clearance_sources.aruco.ArucoSource, drone assumed level and still).

Live picture with the markers and numbers: open http://<pi address>:8000/ in the laptop's browser.

  .venv/bin/python -m tools.bench_aruco              # uses config/mono_calib.yaml (calibrate first)
  .venv/bin/python -m tools.bench_aruco --no-calib   # nominal lens: first look only, distances can be far off
  .venv/bin/python -m tools.bench_aruco --no-calib --exposure-us 20000   # brighter picture for focusing indoors

Focusing the M12 lens: hold a marker (or any printed text) ~30 cm away and turn the lens slowly; the "focus" number
(sharpness of the image centre) peaks when the focus is right. Turn past the peak and back, then lock the lens.
"""
from __future__ import annotations

import argparse
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np

from clearance_sources.aruco import ArucoSource
from clearance_sources.base import load_config
from perception.geometry import mono_K

PAGE = (b"<html><head><title>Pushpak bench</title></head><body style='margin:0;background:#111'>"
        b"<img src='/stream' style='width:100%;height:auto;display:block'></body></html>")


class Stream:
    """Newest frame as MJPEG on http://0.0.0.0:<port>/ (reachable from the laptop)."""

    def __init__(self, port: int):
        self.jpg = None
        self.cond = threading.Condition()
        live = self

        class H(BaseHTTPRequestHandler):
            def log_message(self, *a):
                pass

            def do_GET(self):
                self.send_response(200)
                if self.path != "/stream":
                    self.send_header("Content-Type", "text/html")
                    self.end_headers()
                    self.wfile.write(PAGE)
                    return
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                self.end_headers()
                try:
                    while True:
                        with live.cond:
                            live.cond.wait(timeout=2)
                            jpg = live.jpg
                        if jpg is not None:
                            self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + jpg + b"\r\n")
                except (BrokenPipeError, ConnectionResetError):
                    pass

        self.server = ThreadingHTTPServer(("0.0.0.0", port), H)
        threading.Thread(target=self.server.serve_forever, daemon=True).start()

    def push(self, img):
        ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 75])
        if ok:
            with self.cond:
                self.jpg = buf.tobytes()
                self.cond.notify_all()


class KeepFrame:
    """Wraps the camera so the script can draw on the image ArucoSource just processed."""

    def __init__(self, cam):
        self.cam = cam
        self.img = None

    def read(self, *_):
        self.img, t = self.cam.read()
        return self.img, t

    def close(self):
        self.cam.close()


def marker_rows(frame) -> list[tuple]:
    """(id, dist, plane, gear, corners) per marker, nearest first. Metres."""
    rows = []
    for p in frame.poses:
        gear = -float((frame.R_level_cam @ p.t + frame.cam_offset)[2])
        rows.append((p.id, float(np.linalg.norm(p.t)), p.plane_distance(), gear, p.corners))
    return sorted(rows, key=lambda r: r[1])


def focus_score(img) -> float:
    """Sharpness of the centre half of the image (variance of the Laplacian): higher = sharper."""
    h, w = img.shape[:2]
    return float(cv2.Laplacian(img[h // 4:3 * h // 4, w // 4:3 * w // 4], cv2.CV_64F).var())


def draw(img, rows, est, fps, focus):
    out = cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
    h, w = img.shape[:2]
    cv2.rectangle(out, (w // 4, h // 4), (3 * w // 4, 3 * h // 4), (90, 90, 90), 1)
    for mid, dist, plane, gear, c in rows:
        cv2.polylines(out, [c.astype(np.int32)], True, (0, 255, 0), 2)
        x, y = c.min(axis=0).astype(int)
        cv2.putText(out, f"id{mid} plane {plane * 100:.1f} gear {gear * 100:.1f}", (x, max(y - 6, 12)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 255), 1, cv2.LINE_AA)
    clr = f"{est.clearance_m * 100:.1f} cm" if est.valid else "--"
    cv2.putText(out, f"clearance {clr}   markers {len(rows)}   {fps:.0f} fps", (8, 22),
                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 200, 255), 2, cv2.LINE_AA)
    cv2.putText(out, f"focus {focus:.0f}  (turn the lens until this peaks)", (8, 48),
                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2, cv2.LINE_AA)
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--no-calib", action="store_true", help="nominal lens model instead of config/mono_calib.yaml")
    ap.add_argument("--port", type=int, default=8000, help="live picture port (0: off)")
    ap.add_argument("--mode", default=None, help="config/modes.yaml mode (default: the one set there)")
    ap.add_argument("--frames", type=int, default=0, help="stop after this many frames (0: run until Ctrl+C)")
    ap.add_argument("--exposure-us", type=int, default=None,
                    help="exposure time (default: config/drone.yaml, 3000 us for flight); larger = brighter")
    a = ap.parse_args(argv)

    cfg = load_config(a.mode)
    if a.exposure_us:
        cfg["drone"]["mono_camera"]["exposure_us"] = a.exposure_us
    if a.no_calib:
        K, D = mono_K(cfg["drone"]["mono_camera"]), None
        print("[bench] --no-calib: nominal pinhole model; the wide-angle B0224 lens distorts, distances can be "
              "off by 10-30 % (calibrate: python -m perception.calibration mono-capture / mono-calibrate)")
    else:
        from perception.calibration import load_mono_calib
        K, D = load_mono_calib(cfg)
    from camera.mono import MonoCamera
    cam = KeepFrame(MonoCamera(cfg))
    src = ArucoSource(cfg, camera=cam, K=K, dist=D)
    stream = Stream(a.port) if a.port else None
    print(f"[bench] marker size {cfg['drone']['aruco']['marker_size_m'] * 100:.1f} cm "
          f"({cfg['drone']['aruco']['dictionary']})" + (f", live picture on port {a.port}" if stream else ""))
    print("[bench] cm: dist = lens to marker, plane = lens height above the marker's surface, "
          "gear = gear-bottom height (camera mounted)")

    n, fps, t_win, t_print, total = 0, 0.0, time.monotonic(), 0.0, 0
    try:
        while not a.frames or total < a.frames:
            est = src.update((0.0, 0.0, 0.0), (0.0, 0.0, 0.0))
            rows = marker_rows(src.last_frame)
            focus = focus_score(cam.img)
            n += 1
            total += 1
            now = time.monotonic()
            if now - t_win >= 1.0:
                fps, n, t_win = n / (now - t_win), 0, now
            if now - t_print >= 0.5:
                t_print = now
                clr = f"{est.clearance_m * 100:5.1f}" if est.valid else "   --"
                marks = "  ".join(f"[id{m} dist {d * 100:.1f} plane {p * 100:.1f} gear {g * 100:.1f}]"
                                  for m, d, p, g, _ in rows[:4])
                print(f"{fps:4.1f} fps  focus {focus:6.0f}  clearance {clr} cm  {len(rows)} markers  "
                      f"{marks or 'no marker seen'}",
                      flush=True)
            if stream:
                stream.push(draw(cam.img, rows, est, fps, focus))
    except KeyboardInterrupt:
        pass
    finally:
        cam.close()


if __name__ == "__main__":
    main()
