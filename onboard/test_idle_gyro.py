"""Synthetic stops, movement and missing-data checks for daily logs."""

from idle_gyro import estimate


def drive():
    t = [i / 100 for i in range(800)]
    return {
        "time": t,
        "q:left": [min(max(s - 3, 0), 2) for s in t],
        "q:right": [0.0] * len(t),
        "u:left": [float(3 <= s <= 5) for s in t],
        "gz": [0.25 if 3 <= s <= 5 else 0.009 + (-1) ** i * 0.002 for i, s in enumerate(t)],
    }


def check():
    log = drive()
    bias = estimate(log)
    assert len(bias["gz"]) == 2 and all(abs(x - 0.009) < 0.0001 for x in bias["gz"])
    del log["q:right"]
    assert not estimate(log)
    log = drive()
    # One long pause interrupted only by missing data, gyro motion and one encoder spike.
    log["q:left"] = [0.0] * 800
    log["q:left"][155:157] = ["?", 0.7]
    assert not estimate(log)
    log = drive()
    log.update(gx=[0.003] * 800, gy=[0.0] * 800, ax=[0.0] * 800, ay=[0.0] * 800, az=[9.81] * 800)
    assert set(estimate(log)) == {"gx", "gy", "gz"}
    for field, value in (("az", 1.0), ("gx", 0.3), ("u:left", 0.01), ("v:right", 0.1), ("gz", "?")):
        assert not estimate({**log, field: [value] * 800}), field
    for field, value in (("gz", 0.01), ("ax", 0.5)):
        assert not estimate({**log, field: [value, -value] * 400})
    log["gx"][500:] = [0.018] * 300
    assert set(estimate(log)) == {"gy", "gz"}
    log["time"] = [s + i // 50 for i, s in enumerate(log["time"])]
    assert not estimate(log)


if __name__ == "__main__":
    check()
