"""Compare fixed-rate ONNX shadow outputs with independent C++ rollout."""

import csv
import io
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np
import onnxruntime as ort

from response import make_response


def check(exe, root, kind, delay):
    row = dict(
        joint="axis", target=kind, input="command", delay_s=delay, tau_s=0.086, deadzone=0.08, gain=-3.1
    )
    dt = 0.01
    profile, controls = root / "profile.csv", root / "command.csv"
    with profile.open("w", newline="") as output:
        writer = csv.DictWriter(output, row)
        writer.writeheader()
        writer.writerow(row)
    commands = np.random.default_rng(100).uniform(-1.0, 1.0, 257).astype(np.float32)
    commands[0:6] = [1.0, 0.0, -0.2, -0.08, 0.08, 0.04]
    with controls.open("w", newline="") as output:
        writer = csv.writer(output)
        writer.writerow(["time", "command"])
        writer.writerows((k * dt, float(u)) for k, u in enumerate(commands))
    result = subprocess.check_output([exe, "--predict", profile, controls], text=True)
    rows = list(csv.DictReader(io.StringIO(result)))[1:]  # predicted at t + dt
    seed = 0.75
    if kind == "speed":
        reference = [[float(r["speed_rad_s"]), float(r["relative_q_rad"])] for r in rows]
    else:
        # --predict starts at zero. Add just the homogeneous initial response.
        reference = [
            [float(r["current_A"]) + seed * np.exp(-float(r["time"]) / row["tau_s"])] for r in rows
        ]
    model = make_response(row, dt)
    session = ort.InferenceSession(model.SerializeToString(), providers=["CPUExecutionProvider"])
    memory = np.ones(session.get_inputs()[-1].shape, np.float32)  # step 0 must discard this
    actual = []
    for k, u in enumerate(commands[:-1]):
        feeds = {
            "command": np.array([[u]], np.float32),
            "ctx.step_count": np.array(k, dtype=np.int32),
            "memory.response.in": memory,
        }
        if kind == "current":
            feeds["measured_current"] = np.array([[seed if k == 0 else 100.0]], np.float32)
        *values, memory = session.run(None, feeds)
        actual.append([v.item() for v in values])
    np.testing.assert_allclose(actual, reference, rtol=1e-5, atol=2e-6)
    print(kind, delay, "max_abs_error", np.abs(np.array(actual) - reference).max())


if __name__ == "__main__":
    with tempfile.TemporaryDirectory() as tmp:
        for mode in ("speed", "current"):
            for lag in (0.0, 0.004, 0.02, 0.024):
                check(sys.argv[1], Path(tmp), mode, lag)
    valid = dict(target="speed", input="command", delay_s=0.03, tau_s=0.1, deadzone=0.1, gain=1.0)
    for change in (
        {"delay_s": 42},
        {"tau_s": 0},
        {"deadzone": -1},
        {"gain": np.nan},
        {"input": "duty_V"},
    ):
        try:
            make_response({**valid, **change}, 0.01)
        except ValueError:
            continue
        raise AssertionError(change)
