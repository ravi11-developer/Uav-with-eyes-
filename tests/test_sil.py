"""C2: software-in-the-loop with the Python vehicle model (sim time). The renderer shows what the
cameras would see at the true pose; the vision pipeline's estimate closes the loop."""
import numpy as np

from sitl import run_sil


def test_vision_closes_the_loop_over_a_box(tmp_path, monkeypatch):
    monkeypatch.setattr(run_sil, "LOG_DIR", tmp_path)
    assert run_sil.main(["--mode", "20cm", "--terrain", "box10"]) == 0
    (log,) = tmp_path.glob("*.csv")
    import csv
    rows = [r for r in csv.DictReader(open(log)) if r["state"] == "FOLLOW"]
    truth = np.array([float(r["truth_m"]) for r in rows])
    est = np.array([float(r["clearance_m"]) for r in rows])
    assert truth.min() > 0.10                                   # 20 cm mode floor
    assert (est - truth).max() < 0.01                           # vision never optimistic by > 1 cm
    on_box = [t for r, t in zip(rows, truth) if r["terrain"] == "box 10 cm"]
    assert abs(np.median(on_box) - 0.20) < 0.02                 # holds 20 cm on top of the box
