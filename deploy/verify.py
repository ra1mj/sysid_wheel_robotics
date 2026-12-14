"""Compare a packaged policy against the original on named NPZ inputs and injected bias."""

import argparse
import csv
import hashlib
import io
import json
import subprocess
from pathlib import Path

import numpy as np
import onnxruntime as ort


def fingerprint(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def header(names, frame):
    return [f"{name}[{i}]" for name in names for i in range(frame[name].size)]


def flat(names, frame):
    return [float(x) for name in names for x in frame[name].ravel()]


def replay_cpp(exe, model, bundle, dt, episodes, output, folder):
    result = []
    for j, frames in enumerate(episodes):
        first = frames[0]
        sensor = [k for k in first if k != "ctx.step_count" and not k.startswith("memory.")]
        memory = [k for k in first if k.startswith("memory.")]
        path = folder / f"episode-{j}.csv"
        command = [exe, model, bundle["robot"], str(bundle["version"]), path]
        with path.open("w", newline="") as out:
            w = csv.writer(out)
            w.writerow(["time", *header(sensor, first)])
            for i, frame in enumerate(frames):
                w.writerow([i * dt, *flat(sensor, frame)])
        if memory:
            seed = folder / f"initial-{j}.csv"
            with seed.open("w", newline="") as out:
                w = csv.writer(out)
                w.writerow(header(memory, first))
                w.writerow(flat(memory, first))
            command.append(seed)
        csv_data = subprocess.check_output(command, text=True)
        reader = csv.reader(io.StringIO(csv_data))
        if next(reader) != ["time", *header(output, output)]:
            raise ValueError("C++ output order changed")
        result.extend([list(map(float, row[1:])) for row in reader])
    return np.asarray(result)


def verify(original, folder, recording, offset, replay, out):
    bundle = json.loads((folder / "deployment.json").read_text())
    model = folder / "policy.onnx"
    detail = bundle["artifacts"][model.name]
    if fingerprint(original) != detail["policy_sha256"] or fingerprint(model) != detail["sha256"]:
        raise ValueError("model digest mismatch")
    clean = ort.InferenceSession(str(original), providers=["CPUExecutionProvider"])
    patched = ort.InferenceSession(str(model), providers=["CPUExecutionProvider"])
    data = dict(np.load(recording, allow_pickle=False))
    starts = data["episode_start"]
    if not len(starts) or not starts[0] or starts.ndim != 1 or starts.dtype != np.bool_:
        raise ValueError("provide episode_start boolean for each frame, including the first")
    if not np.isfinite(offset).all():
        raise ValueError("nonfinite injected bias")
    inputs = [p.name for p in clean.get_inputs()]
    outputs = [p.name for p in clean.get_outputs()]
    if any(len(data[name]) != len(starts) or not np.isfinite(data[name]).all() for name in inputs):
        raise ValueError("incomplete or nonfinite trace")
    gyro, xyz = detail["gyro_input"], detail["xyz"]
    bias = np.array([detail["bias_rad_s"].get(k, 0.0) for k in ("gx", "gy", "gz")], np.float32)
    episodes = []
    state = [{} for _ in range(4)]
    values = []
    for k, start in enumerate(starts):
        if start:
            episodes.append([])
            state = [{} for _ in range(4)]
        base = {name: np.asarray(data[name][k]).copy() for name in inputs}
        if "ctx.step_count" in base and base["ctx.step_count"].item() != len(episodes[-1]):
            raise ValueError("episode needs a contiguous zero-based step counter")
        disturbed = {**base, gyro: base[gyro].copy()}
        disturbed[gyro][0, xyz] += np.asarray(offset, dtype=np.float32)
        episodes[-1].append(disturbed)
        corrected = {**disturbed, gyro: disturbed[gyro].copy()}
        corrected[gyro][0, xyz] -= bias
        group = []
        for i, (session, feed) in enumerate(
            [(clean, base), (clean, disturbed), (clean, corrected), (patched, disturbed)]
        ):
            result = dict(zip(outputs, session.run(outputs, {**feed, **state[i]})))
            for name, y in result.items():
                if not np.isfinite(y).all():
                    raise ValueError("nonfinite output: " + name)
                if name.startswith("memory.") and name.endswith(".out"):
                    state[i][name[:-3] + "in"] = y
                if i == 0 and name in data:
                    np.testing.assert_allclose(y, data[name][k], atol=2e-6, rtol=1e-5)
            group.append(result)
        values.append(group)
    out.mkdir(parents=True, exist_ok=False)
    metrics = {}
    for name in outputs:
        truth, noisy, reference, actual = np.asarray(
            [[r[name] for r in group] for group in values], dtype=float
        ).swapaxes(0, 1)
        np.testing.assert_allclose(reference, actual, atol=2e-6, rtol=1e-5)
        metrics[name] = {
            "raw_rmse": float(np.sqrt(np.mean((noisy - truth) ** 2))),
            "corrected_rmse": float(np.sqrt(np.mean((actual - truth) ** 2))),
            "max_vs_external_sub": float(np.max(abs(reference - actual))),
        }
    report = dict(
        frames=len(starts),
        episodes=len(episodes),
        injected_rad_s=offset,
        deducted_rad_s=bias.tolist(),
        outputs=metrics,
    )
    if replay:
        predicted = replay_cpp(replay, model, bundle, detail["dt"], episodes, values[0][-1], out)
        expected = np.asarray([flat(outputs, g[-1]) for g in values])
        np.testing.assert_allclose(predicted, expected, atol=2e-6, rtol=1e-5)
        report["cpp_max_abs"] = float(np.max(abs(predicted - expected)))
    text = json.dumps(report, indent=2, allow_nan=False)
    (out / "metrics.json").write_text(text + "\n")
    print(text)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("original", type=Path)
    p.add_argument("bundle", type=Path)
    p.add_argument("recording", type=Path)
    p.add_argument("out", type=Path)
    p.add_argument("--inject", nargs=3, type=float, required=True)
    p.add_argument("--replay", type=Path)
    args = p.parse_args()
    verify(args.original, args.bundle, args.recording, args.inject, args.replay, args.out)
