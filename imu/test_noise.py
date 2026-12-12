"""Compare C++ Allan deviation to literal window means and known white noise."""

import csv
from io import StringIO
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory

import numpy as np

HEADER = "time,ax,ay,az,gx,gy,gz"
AXES = HEADER.split(",")[1:]


def check(exe, root):
    src, stats = root / "imu.csv", root / "stats.csv"

    def run(rows, header=HEADER, fail=False):
        np.savetxt(src, rows, delimiter=",", comments="", header=header)
        result = subprocess.run([exe, src, "--stats", stats], text=True, capture_output=True)
        if fail:
            if result.returncode == 0 or result.stdout:
                raise AssertionError("invalid recording accepted")
            return
        if result.returncode:
            raise RuntimeError(result.stderr)
        curve = np.loadtxt(StringIO(result.stdout), delimiter=",", skiprows=1)
        with stats.open() as f:
            summary = list(csv.DictReader(f))
        if [entry["axis"] for entry in summary] != AXES:
            raise AssertionError("incorrect summary order")
        return curve, summary

    # For independent white samples with standard deviation s, ADEV(m)=s/sqrt(m).
    n, dt = 32768, 0.005
    sd = np.array([0.012, 0.016, 0.009, 0.001, 0.002, 0.0015])
    offset = [0.12, -0.06, 9.78, 0.001, 0.0011, -0.002]
    rows = np.column_stack((np.arange(n)*dt, np.random.default_rng(2026).normal(offset, sd, (n, 6))))
    curve, stats_rows = run(rows)
    np.testing.assert_allclose(curve[:4, 2:], sd / np.sqrt(2.0**np.arange(4)[:, None]), rtol=0.05)
    walk = np.array([float(row["white_walk"]) for row in stats_rows])
    expected = sd * np.sqrt(dt)
    np.testing.assert_allclose(walk, expected, rtol=0.03)
    print("max white coefficient relative error", np.max(np.abs(walk / expected - 1)))
    for i, row in enumerate(stats_rows):
        np.testing.assert_allclose(float(row["mean"]), rows[:, i+1].mean())
        np.testing.assert_allclose(float(row["stddev"]), rows[:, i+1].std(ddof=1))
        np.testing.assert_allclose(float(row["short_slope"]), -0.5, atol=0.04)
        np.testing.assert_allclose(float(row["min_adev"]), np.min(curve[:, i+2]))
        np.testing.assert_allclose(float(row["tau_at_min_s"]), curve[np.argmin(curve[:, i+2]), 0])

    # Non-power-of-two sample count, temperature channel and all valid window pairs.
    short = rows[:137]
    values = short[:, 1:]
    curve, _ = run(np.column_stack((short, 20 + short[:, 0])), HEADER + ",temperature")
    np.testing.assert_equal(len(curve), 5)
    for i, entry in enumerate(curve):
        m = 2**i
        means = np.array([values[k:k+m].mean(axis=0) for k in range(len(short)-m+1)])
        deviations = np.sqrt(0.5*np.mean((means[m:] - means[:-m])**2, axis=0))
        np.testing.assert_allclose(entry, [dt*m, len(short)-2*m+1, *deviations], rtol=1e-10)

    # Constant and drifting channels have no defensible short-scale white fit.
    drift = short.copy()
    drift[:, 1:] = offset
    drift[:, 4] += 0.001 * drift[:, 0]
    curve, summary = run(drift)
    np.testing.assert_allclose(curve[:, 5], 0.001*curve[:, 0]/np.sqrt(2))
    np.testing.assert_allclose(float(summary[3]["short_slope"]), 1.0)
    if any(row["white_walk"] for row in summary):
        raise AssertionError("spurious white-noise coefficient")

    for column, value in [(0, 0.0), (0, 1.4*dt), (1, 3.0), (4, 0.3), (5, np.nan)]:
        invalid = short.copy()
        invalid[1, column] = value
        run(invalid, fail=True)
    run(short[:63], fail=True)
    run(short[:, :-1], fail=True)
    run(short, "time,ax,ay,az,gx,gz,gy", fail=True)
    invalid = short.copy()
    invalid[:, 3] -= 9.8
    run(invalid, fail=True)
    print("six-axis overlap, drift, static checks and malformed inputs passed")


if __name__ == "__main__":
    with TemporaryDirectory() as tmp:
        check(Path(sys.argv[1]).resolve(), Path(tmp))
