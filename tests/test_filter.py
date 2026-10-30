import numpy as np
import pytest

from perception.filter import HeightFilter


def run(zs, dt=0.05, **kw):
    f = HeightFilter(**kw)
    return [f.update(i * dt, z) for i, z in enumerate(zs)], f


def test_smooths_noise_and_tracks_rate():
    rng = np.random.default_rng(0)
    t = np.arange(200) * 0.05
    truth = 0.2 + 0.05 * t                                  # climbing 5 cm/s
    out, _ = run(truth + rng.normal(0, 0.003, len(t)))
    h = np.array([o[0] for o in out])
    rate = np.array([o[1] for o in out])
    assert np.std(h[50:] - truth[50:]) < 0.0025              # less noisy than the 3 mm input
    assert np.mean(rate[50:]) == pytest.approx(0.05, abs=0.005)


def test_rejects_outlier():
    zs = [0.2] * 40
    zs[20] = 0.35
    out, f = run(zs)
    assert abs(out[20][0] - 0.2) < 0.002 and f.rejected_total == 1


def test_reinitialises_after_persistent_jump():
    out, f = run([0.2] * 20 + [0.3] * 20)
    assert out[-1][0] == pytest.approx(0.3, abs=0.002)


def test_valid_flag_timeout():
    out, _ = run([0.2] * 10 + [None] * 15)
    assert out[9][2] and out[15][2]                            # 0.3 s without data: still valid
    assert not out[-1][2]                                      # 0.75 s: vision lost
    assert np.isfinite(out[-1][0])                             # prediction continues
