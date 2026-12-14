"""Validate load diagnostics against independently fitted and replayed current_id CSVs."""

import csv
import subprocess
import sys
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
import onnxruntime as ort
from load import make_load

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "onboard"))
from run import hold_temperature, read, write
from test_suite import synth


def check(exe, root):
    train, test = root / "train.csv", root / "test.csv"
    synth(root, "train", 90, 0.5)
    synth(root, "test", 60, 1.3)
    logs = [read(path) for path in (train, test)]
    for log in logs:
        hold_temperature(log, 1.0)
    for signal, n, thermal in [("iq", 20, True), ("motor_A", 19, False), ("tau_est", 21, True)]:
        keys = ["time", "q:left", "iq:left"] + (["temp:left"] if thermal else [])
        for log, path in zip(logs, (train, test)):
            write(path, [k.replace("iq:", signal + ":") for k in keys], zip(*(log[k] for k in keys)))
        options = ["--signal", signal, "--window", str(n)]
        fitted = subprocess.check_output([exe, train, test, *options], text=True)
        row = next(csv.DictReader(fitted.splitlines()))
        assert (row["selection"] == "thermal") == thermal
        target = root / "model.csv"
        target.write_text(fitted)
        replay = subprocess.check_output([exe, "--evaluate", target, test, *options], text=True)
        expected = next(csv.DictReader(replay.splitlines()))
        model = make_load(row, 0.01)
        session = ort.InferenceSession(model.SerializeToString(), providers=["CPUExecutionProvider"])

        def evaluate(session=session, **inputs):
            prediction, measured, valid = session.run(None, inputs)
            values = (prediction, measured, valid)
            assert all(a.shape == (1, 1) and np.isfinite(a).all() for a in values)
            return tuple(a.item() for a in values)

        errors = []
        for i in range(0, len(logs[1]["time"]) - n, n):
            data = {
                name: np.asarray([logs[1][k][i : i + n + 1]], dtype=np.float32)
                for name, k in zip(("q", "feedback", "temp"), keys[1:])
            }
            prediction, measured, valid = evaluate(**data)
            if valid:
                errors.append(prediction - measured)
            else:
                assert prediction == measured == 0
        assert len(errors) == int(expected["test_windows"])
        unit = "Nm" if signal == "tau_est" else "A"
        rmse = np.sqrt(np.mean(np.square(errors)))
        np.testing.assert_allclose(rmse, float(expected["test_rmse_" + unit]), atol=2e-5)
        print(signal, len(errors), "windows", "onnx", rmse, "cpp", expected["test_rmse_" + unit])
        ramp = np.arange(n + 1, dtype=np.float32)[None, :] * 0.01
        data.update(q=ramp, feedback=np.full_like(ramp, -2.5))
        if thermal:
            data["temp"].fill(float(row["ref_C"]))
        # At the reference temperature, a +/-1 rad/s ramp excludes inertia.
        b, fc, bias = (
            ("b_proxy", "Fc_proxy", "bias_Nm")
            if signal == "tau_est"
            else ("b_over_K", "Fc_over_K", "bias_A")
        )
        for sign in (1, -1):
            target = sign * (float(row[b]) + float(row[fc])) + float(row[bias])
            np.testing.assert_allclose(
                evaluate(**dict(data, q=sign * ramp)), (target, -2.5, 1), atol=2e-5
            )
        for q in (ramp * 0, ramp * 0.02, abs(ramp - ramp[0, n // 2])):
            assert evaluate(**dict(data, q=q)) == (0, 0, 0)
        for key in list(data):
            broken = data[key].copy()
            broken[0, 0] = np.nan
            assert evaluate(**dict(data, **{key: broken})) == (0, 0, 0)
        if thermal:
            data["temp"][0, -1] = float(row["max_temp_C"]) + 1
            assert evaluate(**data) == (0, 0, 0)
        else:
            assert [x.name for x in session.get_inputs()] == ["q", "feedback"]
        for overrides, period in [
            ({"window": "999999"}, 0.01),
            ({"min_speed": "nan"}, 0.01),
            ({"physical": "0"}, 0.01),
            ({"signal": "bus_A"}, 0.01),
            ({"max_temp_C": "nan"}, 0.01),
            ({"dbias_dT": "inf"}, 0.01),
            ({"dJ_dT" if signal == "tau_est" else "dJ_over_K_dT": "50"}, 0.01),
            ({"selection": "unknown"}, 0.01),
            ({}, 0),
            ({}, np.inf),
            ({"J_proxy" if signal == "tau_est" else "J_over_K": "-1"}, 0.01),
        ]:
            try:
                make_load(row | overrides, period)
            except ValueError:
                pass
            else:
                raise AssertionError(overrides)


if __name__ == "__main__":
    with TemporaryDirectory() as d:
        check(Path(sys.argv[1]).resolve(), Path(d))
