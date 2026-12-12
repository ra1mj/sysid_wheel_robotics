"""Run a pinned Pegasus benchmark. Use only the known tensor layout, no pickle execution."""
import argparse
import base64
import csv
import hashlib
import http.client
import io
import json
from pathlib import Path
import pickletools
import subprocess
import urllib.request
import xml.etree.ElementTree as ET
import zipfile

import numpy as np


REPO = "iit-DLSLab/sim2real-robot-identification"
REV = "253bf7ca53ca3519c20b58c27a8676a014441448"
MODEL = "7a9f707e96a6e2b05c7a75fe7dc757458a7ec120"
RECORDINGS = [
    "5c27319ab26527c9acf13f3a9b19bd8db1aba544",
    "a50ec59c3bf931ce59fa3a5ebe732726312e9ac9",
    "e77e839007cd2d84a4fa19b954d14b4f44255833",
    "3d4b23ab2822244b02011b4bfd7cc35a44e39976",
    "e7d1f03813289c155f4e52128c2d53c7483cdbb7",
    "4b45b88549bf08b4d5259d85b20c8745296d73c1",
]
DATA = Path("data/pegasus")


def fetch(remote, sha):
    def valid(raw):
        return hashlib.sha1(b"blob %d\0" % len(raw) + raw).hexdigest() == sha

    local = DATA / Path(remote).name
    if local.exists() and valid(local.read_bytes()):
        return local
    urls = [f"https://raw.githubusercontent.com/{REPO}/{REV}/{remote}",
            f"https://api.github.com/repos/{REPO}/git/blobs/{sha}"]
    for i, url in enumerate(urls):
        try:
            with urllib.request.urlopen(url, timeout=90) as response:
                raw = response.read()
            if i:
                raw = base64.b64decode(json.loads(raw)["content"])
            if valid(raw):
                local.write_bytes(raw)
                return local
        except (OSError, ValueError, http.client.HTTPException) as exc:
            print(exc)
    raise RuntimeError(f"Could not retrieve verified {remote}")


def convert(path):
    name = path.stem
    with zipfile.ZipFile(path) as z:
        # Read the two known NumPy array payloads without evaluating pickle.
        tokens = [v for op, v, _ in pickletools.genops(z.read(name + "/data.pkl"))
                  if op.name == "BINUNICODE"]
        bounds = [tokens.index(key) for key in ("kp", "kd", "excitation_seed")]
        for a, b, expected in zip(bounds, bounds[1:], (120., 6.)):
            blob, = [s for s in tokens[a:b] if len(s) == 96]
            np.testing.assert_array_equal(np.frombuffer(blob.encode("latin1"), "<f8"), expected)
        t, q, dq, command, velocity = [
            np.frombuffer(z.read(f"{name}/data/{j}"), "<f4").reshape(4800, width)
            for j, width in enumerate([1, 12, 12, 12, 12])]
    np.testing.assert_allclose(t[:, 0], np.arange(4800) * .005, atol=3e-6)
    np.testing.assert_array_equal(velocity, 0.)
    out = path.with_suffix(".csv")
    np.savetxt(out, np.hstack([t, q, dq, command]), delimiter=",", fmt="%.9g")
    return out


def fixed_base(xml):
    # Match upstream's fixed-base general actuator mode for this exact model.
    tree = ET.parse(xml)
    root = tree.getroot()
    for parent in root.iter():
        for element in list(parent):
            if element.tag in {"freejoint", "keyframe", "accelerometer", "gyro",
                               "framepos", "framequat"}:
                parent.remove(element)
    ET.SubElement(root, "option", timestep="0.005")
    for geom in root.iter("geom"):
        geom.attrib.update(contype="0", conaffinity="0")

    joints = {j.get("name"): j for j in root.findall(".//worldbody//joint")}
    motors = root.findall("actuator/motor")
    if len(joints) != 12 or list(joints) != [m.get("joint") for m in motors]:
        raise RuntimeError("Unexpected joint or actuator ordering")
    for m in motors:
        m.tag = "general"
        m.attrib.update(forcerange=m.get("ctrlrange"),
                        ctrlrange=joints[m.get("joint")].get("range"),
                        biastype="affine", gainprm="120", biasprm="0 -120 -6")
    tree.write(DATA / "upstream.xml")
    for joint in joints.values():
        joint.attrib.update(damping="0.2", armature="0.5", frictionloss="3")
    tree.write(DATA / "uniform.xml")

    # Hold the search space fixed regardless of which XML supplies the start.
    (DATA / "bounds.txt").write_text("".join(
        f"damping {name} 0 7\narmature {name} 0 2.5\nfrictionloss {name} 0 14\n"
        for name in joints))


def check_export(binary, holdout):
    # Check the C++ export and sample alignment via the Python simulator API.
    import mujoco as mj
    model = mj.MjModel.from_binary_path(str(binary))
    for report in holdout:
        rows = np.loadtxt(report["trace"], delimiter=",")
        d = mj.MjData(model)
        d.qpos[:] = rows[0, 1:13]
        d.qvel[:] = rows[0, 13:25]
        errors = np.empty((len(rows), 24))
        for k, sample in enumerate(rows):
            errors[k, :12] = d.qpos - sample[1:13]
            errors[k, 12:] = d.qvel - sample[13:25]
            d.ctrl[:] = sample[25:]
            mj.mj_step(model, d)
        scores = np.sqrt(np.mean(errors.reshape(-1, 2, 12)**2, axis=(0, 2)))
        expected = [float(report["fitted_rad"]), float(report["after_rad_s"])]
        np.testing.assert_allclose(scores, expected, rtol=1e-7)


def evaluate(exe, traces, start, loss):
    output = DATA / f"{start}_{loss}"
    print("Fitting", start, loss, flush=True)
    args = [exe, "--out", output, "--params", DATA / "bounds.txt",
            "--train", traces[1], "--train", traces[2]]
    if loss == "huber":
        args.extend(["--huber", "0.02"])
    args.extend([DATA / (start + ".xml"), traces[0], *traces[3:]])
    rows = list(csv.DictReader(io.StringIO(subprocess.check_output(args, text=True))))
    if ([Path(r["trace"]) for r in rows] != traces or
            [r["split"] for r in rows] != ["train"] * 3 + ["test"] * 3):
        raise RuntimeError("Unexpected record split")
    check_export(output / "fitted.mjb", rows[3:])
    with (output / "fit.csv").open() as report:
        params = list(csv.DictReader(report))
    if len(params) != 36:
        raise RuntimeError("Expected 36 fitted parameters")
    print("At bounds", sum(int(p["at_bound"]) for p in params))
    for row in rows:
        row["trace"] = Path(row["trace"]).stem
    for split in ("train", "test"):
        metrics = np.array([[float(r[key]) for key in ("initial_rad", "fitted_rad",
                            "before_rad_s", "after_rad_s")] for r in rows if r["split"] == split])
        if not np.isfinite(metrics).all():
            raise RuntimeError("Non-finite trajectory score")
        pooled = np.sqrt(np.mean(metrics ** 2, axis=0))
        print(split, "q, dq (before/after)", pooled, "q gain %", 100 * (1 - pooled[1]/pooled[0]))
        if start == "uniform" and not pooled[1] < pooled[0]:
            raise RuntimeError("No improvement over the uniform baseline")
    return [dict(start=start, loss=loss, **row) for row in rows]


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("executable", type=Path, nargs="?", default=Path("build/sysid"))
    parser.add_argument("--prepare-only", action="store_true")
    args = parser.parse_args()
    DATA.mkdir(exist_ok=True, parents=True)
    traces = [convert(fetch(f"datasets/pegasus/excitation_{i}.pt", sha))
              for i, sha in enumerate(RECORDINGS, 1)]
    fixed_base(fetch("robot_model/pegasus/pegasus.xml", MODEL))
    if not args.prepare_only:
        rows = []
        for start in ("uniform", "upstream"):
            for loss in ("l2", "huber"):
                rows.extend(evaluate(args.executable.resolve(), traces, start, loss))
        with (DATA / "results.csv").open("w", newline="") as out:
            writer = csv.DictWriter(out, fieldnames=rows[0], lineterminator="\n")
            writer.writeheader()
            writer.writerows(rows)
