from flight.tune_step import main


def test_step_response_in_sim():
    res = main(["--sim", "--mode", "20cm"])
    assert res is not None and "suggest" in res
    for k in ("up", "down"):
        assert 0 < res[k]["rise_s"] < 3
        assert abs(res[k]["steady_err_cm"]) < 1.0
