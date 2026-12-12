"""Run a known-parameter test and four single-recording fits."""
import csv
import io
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory

import mujoco as mj
import numpy as np

exe = Path("build/sysid").resolve()
files = sorted(Path("data").resolve().glob("excitation_[1-4].csv"))
uniform = Path("data/uniform.xml").resolve()
if len(files) != 4:
    raise RuntimeError("Run prepare.py first")


def run(directory, model, train, tests):
    output = subprocess.check_output([exe, model, train, *tests], cwd=directory, text=True)
    return list(csv.DictReader(io.StringIO(output)))


def params(m):
    return np.column_stack([m.dof_damping, m.dof_armature, m.dof_frictionloss])


with TemporaryDirectory() as tmp:
    # Generate synthetic observations independently via MuJoCo Python bindings.
    model = mj.MjModel.from_xml_path("go2.xml")
    synthetic = []
    for file in files[:2]:
        rows = np.loadtxt(file, delimiter=",")
        d = mj.MjData(model)
        d.qpos[:] = rows[0, 1:13]
        d.qvel[:] = rows[0, 13:25]
        for row in rows:
            row[1:13], row[13:25] = d.qpos, d.qvel
            d.ctrl[:] = row[25:]
            mj.mj_step(model, d)
        synthetic.append(Path(tmp) / file.name)
        np.savetxt(synthetic[-1], rows, delimiter=",")
    result = run(tmp, uniform, synthetic[0], synthetic[1:])
    fitted = mj.MjModel.from_binary_path(str(Path(tmp) / "fitted.mjb"))
    print("max relative parameter error", abs(params(fitted)/params(model)-1).max())
    print("synthetic test RMSE", result[1]["fitted_rad"])
    np.testing.assert_allclose(params(fitted), params(model), rtol=.01)
    if float(result[1]["fitted_rad"]) >= 1e-5:
        raise RuntimeError("Synthetic replay failed")

    with open("cross_validation.csv", "w", newline="") as out:
        writer = csv.writer(out, lineterminator="\n")
        writer.writerow(["train_to_test", "uniform_rad", "upstream_rad", "fitted_rad"])
        for source in files:
            # Preserve the initial-state reset at each file boundary by fitting
            # one recording at a time and evaluating each remaining recording.
            others = [p for p in files if p != source]
            cold = run(tmp, uniform, source, others)
            warm = run(tmp, Path("go2.xml").resolve(), source, others)
            for c, w in zip(cold[1:], warm[1:]):
                writer.writerow([source.stem + "->" + Path(c["trace"]).stem,
                                 c["initial_rad"], w["initial_rad"], c["fitted_rad"]])
                if float(c["fitted_rad"]) >= float(c["initial_rad"]):
                    raise RuntimeError("No improvement over uniform parameters")
