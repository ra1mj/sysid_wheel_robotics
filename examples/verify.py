"""Generate contact-free MuJoCo records and test C++ identification end to end."""

import argparse
import csv
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory

import mujoco as mj
import numpy as np

HERE = Path(__file__).resolve().parent
# Hidden values used to create measurements, never passed to the optimizer.
# Each row is (damping, armature, frictionloss), in SI units.
TRUTH = {
    "arm": {
        "carriage": (1.68, 0.088, 0.21),
        "shoulder": (0.13, 0.036, 0.17),
        "passive_wrist": (0.083, 0.0042, 0.021),
    },
    "wheels": {
        "left": (0.043, 0.011, 0.12),
        "right": (0.069, 0.018, 0.068),
    },
    "freeflyer": {"yaw": (0.15, 0.034, 0.10), "elbow": (0.17, 0.012, 0.045)},
}
# Amplitudes in actuator order. The two records differ in both phase and frequency.
AMPLITUDE = {"arm": [0.64, 0.16], "wheels": [14.0, 11.0], "freeflyer": [0.98, 0.68]}


def parameters(model):
    return np.column_stack((model.dof_damping, model.dof_armature, model.dof_frictionloss))


def ground_truth(xml):
    model = mj.MjModel.from_xml_path(str(xml))
    for name, values in TRUTH[xml.stem].items():
        k = model.joint(name).dofadr[0]
        model.dof_damping[k], model.dof_armature[k], model.dof_frictionloss[k] = values
    mj.mj_setConst(model, mj.MjData(model))
    return model


def rollout(model, q0, v0, act0, commands, substeps):
    d = mj.MjData(model)
    d.qpos[:] = q0
    d.qvel[:] = v0
    d.act[:] = act0
    q = np.empty((len(commands), model.nq))
    v = np.empty((len(commands), model.nv))
    act = np.empty((len(commands), model.na))
    for i, control in enumerate(commands):
        q[i], v[i], act[i] = d.qpos, d.qvel, d.act
        d.ctrl[:] = control
        mj.mj_step(model, d, nstep=substeps)
    if d.warning.number.any() or not (np.isfinite(q).all() and np.isfinite(v).all()):
        raise RuntimeError("unstable replay")
    return q, v, act


def generate(name, model, test):
    substeps = 3 if name == "wheels" else 1
    t = np.arange(0, 1800 if test else 2400, substeps) * model.opt.timestep
    x = 2 * np.pi * t * (1.27 if test else 1.0)
    phase = 1.8 if test else 0.3
    commands = np.column_stack((
        np.sin(0.53*x + phase) + 0.37*np.sin(2.43*x),
        np.sin(0.86*x - phase) + 0.29*np.sin(3.17*x),
    )) * AMPLITUDE[name]
    q0 = model.qpos0.copy()
    v0 = np.linspace(-0.22, 0.13, model.nv) * (-1 if test else 1)
    if name == "freeflyer":
        q0[:3] = [0.2, -0.3, 0.15]
        q0[3:7] = [np.cos(phase), 0, np.sin(phase), 0]
    act0 = np.linspace(-2, 3, model.na) * (-1 if test else 1)
    q, v, act = rollout(model, q0, v0, act0, commands, substeps)
    return np.column_stack((t, q, v, commands, act))


def replay_error(name, model, record, metrics, phase):
    # Compare in tangent space so quaternion sign and the nq/nv offset are harmless.
    q = record[:, 1:1+model.nq]
    v = record[:, 1+model.nq:1+model.nq+model.nv]
    control_start = 1 + model.nq + model.nv
    commands = record[:, control_start:control_start + model.nu]
    act0 = record[0, control_start + model.nu:]
    substeps = round((record[1, 0] - record[0, 0]) / model.opt.timestep)
    prediction, velocity, _ = rollout(model, q[0], v[0], act0, commands, substeps)
    diff = np.empty_like(v)
    for k in range(len(q)):
        mj.mj_differentiatePos(model, diff[k], 1.0, q[k], prediction[k])
    # Reference the known coordinate layout of each fixture independently.
    n_linear = {"arm": 1, "wheels": 0, "freeflyer": 3}[name]
    for data, label in ((diff[:, n_linear:], "angle_rad"),
                        ((velocity-v)[:, n_linear:], "rad_s"),
                        (diff[:, :n_linear], "m"),
                        ((velocity-v)[:, :n_linear], "m_s")):
        if data.size:
            np.testing.assert_allclose(float(metrics[f"{phase}_{label}"]),
                                       np.sqrt(np.mean(data**2)), rtol=1e-8, atol=1e-11)
    return np.sqrt(np.mean(diff ** 2, axis=0))


def check(exe, root, name):
    work = root / name
    work.mkdir(parents=True, exist_ok=True)
    xml = HERE / (name + ".xml")
    nominal = mj.MjModel.from_xml_path(str(xml))
    truth = ground_truth(xml)
    train = generate(name, truth, False)
    test = generate(name, truth, True)
    np.savetxt(work / "train.csv", train, delimiter=",")
    np.savetxt(work / "test.csv", test, delimiter=",")
    output = subprocess.check_output([exe, xml, "train.csv", "test.csv"], text=True, cwd=work)
    print(output, end="")
    train_report, test_report = csv.DictReader(output.splitlines())
    if (train_report["split"], test_report["split"]) != ("train", "test"):
        raise ValueError("unexpected training and test split")
    fitted = mj.MjModel.from_binary_path(str(work / "fitted.mjb"))

    # Verify both exports by joint name so a swapped actuator order cannot pass.
    with open(work / "parameters.csv", newline="") as file:
        rows = list(csv.DictReader(file))
    if sorted(row["joint"] for row in rows) != sorted(TRUTH[name]):
        raise ValueError(f"{name}: incorrect set of optimized joints")
    for row in rows:
        p = [float(row[k]) for k in ("damping", "armature", "frictionloss")]
        np.testing.assert_allclose(p, TRUTH[name][row["joint"]], rtol=0.01)
    reference = parameters(truth)
    np.testing.assert_allclose(parameters(fitted), reference, rtol=0.01, atol=0)
    active = reference != 0
    max_relative = np.max(np.abs(parameters(fitted)[active] / reference[active] - 1))

    # Validate the entire held-out replay via the Python API, including base motion.
    before = replay_error(name, nominal, test, test_report, "before")
    after = replay_error(name, fitted, test, test_report, "after")
    print(f"{name} max parameter error {max_relative:.3g}, per-DoF test RMSE "
          f"{before} -> {after}", flush=True)
    if np.any(after >= 1e-5) or np.any(after >= 0.01 * np.maximum(before, 1e-7)):
        raise ValueError(f"{name}: held-out replay failed")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("exe", type=Path, help="path to the C++ sysid binary")
    parser.add_argument("--output", type=Path, help="keep CSV and fitted models here")
    args = parser.parse_args()
    with TemporaryDirectory() as tmp:
        for name in TRUTH:
            check(args.exe.resolve(), args.output or Path(tmp), name)


if __name__ == "__main__":
    main()
