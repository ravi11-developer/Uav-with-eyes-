import time

from pymavlink import mavutil

from flight.mtf01 import Mtf01Forwarder


def test_forwards_flow_only_and_logs_tof(tmp_path):
    ap = mavutil.mavlink_connection("udpin:127.0.0.1:15601")                     # stands in for ArduPilot
    out = mavutil.mavlink_connection("udpout:127.0.0.1:15601", source_system=245)
    fwd = Mtf01Forwarder("udpin:127.0.0.1:15602", out, log_path=str(tmp_path / "tof.csv")).start()
    mtf = mavutil.mavlink_connection("udpout:127.0.0.1:15602", source_system=200)  # stands in for the MTF-01
    try:
        for i in range(10):
            mtf.mav.optical_flow_rad_send(i * 20000, 0, 20000, 0.01, -0.02, 0, 0, 0, 2500, 200, 0, 0.18)
            mtf.mav.distance_sensor_send(i * 20, 2, 800, 18, 0, 0, 25, 0)
            time.sleep(0.02)
        got = []
        t_end = time.time() + 2
        while time.time() < t_end and len(got) < 10:
            m = ap.recv_match(blocking=True, timeout=0.2)
            if m is not None and m.get_type() in ("OPTICAL_FLOW", "OPTICAL_FLOW_RAD", "DISTANCE_SENSOR"):
                got.append(m)
        time.sleep(0.2)
    finally:
        fwd.stop()
    assert len(got) == 10
    assert all(m.get_type() == "OPTICAL_FLOW" for m in got)              # ToF never reaches ArduPilot
    assert all(m.ground_distance < 0 for m in got)                      # range field blanked
    # integrated angle / integration time -> rate (rad/s), what ArduPilot's MAVLink flow driver reads
    assert abs(got[0].flow_rate_x - 0.5) < 1e-5 and abs(got[0].flow_rate_y + 1.0) < 1e-5
    assert fwd.tof_count == 10 and abs(fwd.latest_tof()[1] - 0.18) < 1e-9
    assert len((tmp_path / "tof.csv").read_text().splitlines()) == 10
