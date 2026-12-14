"""Exercise daily pack-power export against native fit and blind replay."""

import csv
import io
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np
import onnx
import onnxruntime as ort
from energy import make_energy

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "onboard"))
from daily_models import samples


def recording(mode, seed):
    # Both propulsion and regeneration, with sparse net energy at 1 Hz.
    rng = np.random.default_rng(seed)
    n, dt = 1201, 0.1
    log = {"time": (np.arange(n) * dt).tolist()}
    power = np.full(n, 10.0)
    for side in ("right", "left"):
        v = rng.uniform(-8, 8, n)
        s = rng.uniform(-4, 4, n)
        log["q:" + side] = np.cumsum(v * dt).tolist()
        log["v:" + side] = v.tolist()
        log[("u:" if mode == "command" else "iq:") + side] = s.tolist()
        power += 0.23 * s**2 + 0.45 * s * v - 0.17 * np.minimum(s * v, 0)
        if mode == "command":
            power += 0.05 * np.abs(v)
        if mode == "thermal":
            temp = rng.uniform(15, 55, n)
            log["temp:" + side] = temp.tolist()
            power += 0.002 * s**2 * (temp - 25)
    wh = np.cumsum(np.r_[0.0, power[:-1]]) * dt / 3600.0
    log["wh"] = [val if i % 10 == 0 else "?" for i, val in enumerate(wh.tolist())]
    payload, info = next((p, m) for key, p, m in samples(log) if key == "energy:pack")
    return payload, info["fields"], log


def check(exe, root, mode):
    train, fields, _ = recording(mode, 19)
    test, other, log = recording(mode, 23)
    assert fields == other and fields[0] == ["left", "right"]
    a, b, c, d = [root / name for name in ("train.csv", "test.csv", "profile.csv", "replay.csv")]
    a.write_text(train)
    b.write_text(test)
    subprocess.run([exe, "fit", a, b, c], check=True, capture_output=True)
    payload = c.read_text()
    assert payload.splitlines()[0] == "onboard_energy_v1," + ("15" if mode == "iq" else "31")
    d.write_text("".join(line.rsplit(",", 1)[0] + "\n" for line in test.splitlines()))
    ref = subprocess.check_output([exe, "predict", c, d], text=True)
    expected = np.array([float(row["model_W"]) for row in csv.DictReader(io.StringIO(ref))])

    graph = make_energy(payload, fields)
    onnx.checker.check_model(graph, full_check=True)
    session = ort.InferenceSession(graph.SerializeToString(), providers=["CPUExecutionProvider"])
    ports = {p.name for p in session.get_inputs()}
    assert ports == {name for name in log if name.startswith(("v:", "iq:", "u:", "temp:"))}
    outputs = []
    for i in range(len(log["time"])):
        feeds = {k: np.array([[log[k][i]]], dtype=np.float32) for k in ports}
        outputs.append(session.run(["model_W"], feeds)[0].item())
    np.testing.assert_allclose(outputs, expected, rtol=2e-6, atol=4e-6)
    print(mode, "max_abs_error_W", np.max(np.abs(expected - outputs)))
    axes, cols, measured = fields
    for invalid in (
        (axes[:1], cols, measured),
        (["L", "L"], cols, measured),
        (axes, cols[::-1], measured),
    ):
        try:
            make_energy(payload, invalid)
        except ValueError:
            continue
        raise AssertionError(invalid)


if __name__ == "__main__":
    with tempfile.TemporaryDirectory() as tmp:
        for kind in ("thermal", "iq", "command"):
            check(sys.argv[1], Path(tmp), kind)
