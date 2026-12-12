"""Generate independent training and evaluation logs for the C++ IMU pipeline."""
import argparse
import csv
from pathlib import Path
import subprocess
import tempfile

import numpy as np

parser = argparse.ArgumentParser()
parser.add_argument("exe", type=Path)
parser.add_argument("--save", type=Path)
args = parser.parse_args()
exe = args.exe.resolve()
scratch = tempfile.TemporaryDirectory()
root = args.save or Path(scratch.name)
root.mkdir(exist_ok=True, parents=True)
rng = np.random.default_rng(20261212)
raw_header = "time,ax,ay,az,gx,gy,gz,temperature"
g = 9.80665
Sa = np.array([[1.025, -.013, .007], [.006, .976, -.008], [-.015, .012, 1.018]])
Sw = np.array([[1.009, .014, -.005], [.004, .978, -.01], [.012, .004, 1.021]])
G = np.array([[2, 1, -2], [1, 3, 0], [0, -2, 3]]) * .0001
ba, bw = np.array([.16, -.12, .23]), np.array([.017, -.009, .012])
ta, tw = np.array([.005, -.003, .004]), np.array([.00025, -.0003, .0004])
axes = np.vstack([np.eye(3), -np.eye(3)])


def invoke(*cmd, reject=False):
    proc = subprocess.run([exe, *cmd], cwd=root, capture_output=True, text=True)
    if reject != (proc.returncode != 0) or proc.returncode < 0:
        raise RuntimeError(f"{cmd}: {proc.stderr}")
    return proc


def save(name, raw, labels):
    np.savetxt(root / (name + ".csv"), raw, delimiter=",", header=raw_header, comments="")
    with (root / (name + "_segments.csv")).open("w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow("kind first end x y z".split())
        writer.writerows(labels)


def generate(name, temps, directions, n=256, noise=True):
    inputs, truth, labels = [], [], []
    for temp in temps:
        for kind in ("pose", "rate", "turn"):
            for j, direction in enumerate(directions):
                a = g * direction
                if kind == "pose":
                    w = np.zeros((n, 3))
                    reference = direction
                elif kind == "rate":
                    reference = (1.2 + j * .05) * direction
                    w = np.tile(reference, (n, 1))
                else:
                    # Fixed body axis, varying speed with zero-speed endpoints.
                    reference = direction * (np.pi + .1 * j)
                    shape = np.sin(np.linspace(0, np.pi, n)) ** 2
                    w = np.outer(shape / shape.sum() * 100, reference)
                first = n * len(inputs)
                labels.append([kind, first, first + n, *reference])
                raw_a = np.tile(Sa @ a + ba + ta * (temp - 25), (n, 1))
                raw_w = w @ Sw.T + bw + tw * (temp - 25) + G @ a
                if noise:
                    raw_a += rng.normal(0, .012, raw_a.shape)
                    raw_w += rng.normal(0, .0006, raw_w.shape)
                inputs.append(np.column_stack([(first + np.arange(n)) / 100, raw_a, raw_w, np.full(n, temp)]))
                truth.append(np.column_stack([np.tile(a, (n, 1)), w]))
    save(name, np.vstack(inputs), labels)
    return np.vstack(inputs), np.vstack(truth), labels


raw, _, refs = generate("train", [10, 25, 40], axes)
novel = np.array([[1, 1, 1], [-1, 1, 0], [2, 0, -1], [1, -3, 2]], dtype=float)
novel /= np.linalg.norm(novel, axis=1, keepdims=True)
test, truth, _ = generate("test", [16, 32], novel, n=173)
options = ["--temperature", "--g-sensitivity"]
invoke("fit", "train.csv", "train_segments.csv", "profile.csv", *options)
profile = np.loadtxt(root / "profile.csv", skiprows=3, delimiter=",", usecols=range(1, 9))
for block, bias, slope, scale in [(profile[:3], ba, ta, Sa), (profile[3:], bw, tw, Sw)]:
    np.testing.assert_allclose(block[:, 0], bias, atol=.0006)
    np.testing.assert_allclose(block[:, 1], slope, atol=.00005)
    np.testing.assert_allclose(block[:, 2:5], scale, atol=.0002)
np.testing.assert_allclose(profile[3:, 5:], G, atol=.00001)
report = invoke("evaluate", "profile.csv", "test.csv", "test_segments.csv").stdout
print(report)
metrics = list(csv.DictReader(report.splitlines()))
assert len(metrics) == 4
for row, limit in zip(metrics, (.004, .0003, .0005, .0003)):
    assert float(row["corrected_vector_rmse"]) < limit < float(row["raw_vector_rmse"])
invoke("apply", "profile.csv", "test.csv", "corrected.csv")
corrected = np.loadtxt(root / "corrected.csv", delimiter=",", skiprows=1)
np.testing.assert_array_equal(corrected[:, [0, -1]], test[:, [0, -1]])
sample_rmse = np.sqrt(((corrected[:, 1:7] - truth)**2).mean(axis=0))
assert max(sample_rmse[:3]) < .013 and max(sample_rmse[3:]) < .0007

# A temperature span of exactly three degrees is accepted even after averaging.
generate("edge", [20, 23], axes, noise=False)
edge = invoke("fit", "edge.csv", "edge_segments.csv", "edge_profile.csv", *options)
assert "extrapolating" not in edge.stderr
assert "extrapolating" in invoke("apply", "edge_profile.csv", "test.csv", "extra.csv").stderr

# Bias-only mode must leave the accelerometer intact. Propagate gravity
# through a +90 degree body X rotation, then a +90 degree Z rotation.
time = np.arange(500) / 100
w = np.tile(bw, (500, 1))
w[100:200, 0] += np.pi / 2
w[300:400, 2] += np.pi / 2
a = np.repeat(np.eye(3)[[2, 1, 0]], [200, 200, 100], axis=0) * g
turns = np.column_stack([time, a, w, np.full(500, 25)])
save("motion", turns, [["pose", i, i + 100, *(a[i] / g)] for i in [0, 200, 400]])
save("still", raw[:256], [])
invoke("bias", "still.csv", "bias.csv")
invoke("apply", "bias.csv", "still.csv", "unbiased.csv")
out = np.loadtxt(root / "unbiased.csv", delimiter=",", skiprows=1)
np.testing.assert_array_equal(out[:, 1:4], raw[:256, 1:4])
np.testing.assert_allclose(out[:, 4:7].mean(axis=0), 0, atol=1e-12)
# One extra static sample makes a full second at 100 Hz.
stationary = turns[:101].copy()
stationary[-1, 4:7] = bw
save("static", stationary, [])
invoke("bias", "static.csv", "bias.csv")
report = invoke("transitions", "bias.csv", "motion.csv", "motion_segments.csv").stdout
for row in csv.DictReader(report.splitlines()):
    assert float(row["corrected_deg"]) < 1e-9 < float(row["raw_deg"])

# Negative controls: no rotation, no temperature excitation, degenerate
# pose set, repeated timestamps, moving data passed as static, unit mismatch.
for name, labels in [("no_turn", refs[:6]), ("no_temp", refs[:18]),
                     ("rank", [[r[0], r[1], r[2], 1, 0, 0] for r in refs[:6]])]:
    save(name, raw, labels)
    invoke("fit", name+".csv", name+"_segments.csv", "bad.csv",
           *(options if name == "no_temp" else []), reject=True)
bad = raw.copy()
bad[1, 0] = bad[0, 0]
save("bad", bad, refs)
invoke("fit", "bad.csv", "bad_segments.csv", "bad_profile.csv", reject=True)
bad = raw.copy()
bad[:, 4:7] *= 180/np.pi
save("units", bad, refs)
invoke("fit", "units.csv", "units_segments.csv", "bad.csv", reject=True)
invoke("bias", "motion.csv", "bad.csv", reject=True)
invoke("apply", "profile.csv", "test.csv", "test.csv", reject=True)
print("IMU calibration, temperature, coupling, signed rotations, tilt and negative controls passed")

# Independent six-face blocks at three temperatures. Exclude rotating periods.
detected = invoke("detect", "train.csv", "means.csv").stdout
labels = list(csv.DictReader(detected.splitlines()))
means = np.loadtxt(root / "means.csv", delimiter=",", skiprows=1)
assert len(labels) == len(means) == 18
for i, row in enumerate(labels):
    first, end = int(row["first"]), int(row["end"])
    np.testing.assert_array_equal([float(row[k]) for k in "xyz"], axes[i % 6])
    np.testing.assert_allclose(means[i, 1:7], raw[first:end, 1:7].mean(axis=0))
    assert np.max(np.linalg.norm(raw[first:end, 4:7], axis=1)) < .05
print("18 automatically detected stationary intervals verified")

save("poses", raw, [r for r in refs if r[0] == "pose"])
invoke("fit", "poses.csv", "poses_segments.csv", "six.csv", "--static-only", *options)
six = np.loadtxt(root / "six.csv", skiprows=3, delimiter=",", usecols=range(1, 9))
np.testing.assert_array_equal(six[:3], profile[:3])
np.testing.assert_array_equal(six[3:, 2:5], np.eye(3))
np.testing.assert_allclose(six[3:, 0], bw, atol=.0001)
np.testing.assert_allclose(six[3:, 5:], G, atol=.00001)
invoke("fit", "train.csv", "train_segments.csv", "bad.csv", "--static-only", reject=True)
print("Static-only mode preserves gyro gains")
