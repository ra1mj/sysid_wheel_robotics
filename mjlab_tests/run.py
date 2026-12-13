"""Generate independent mjlab rollouts and identify armature from command/angle logs."""

import argparse
import csv
import os
import subprocess
import xml.etree.ElementTree as ET
from importlib.metadata import version
from pathlib import Path

os.environ.setdefault("MJLAB_WARP_QUIET", "1")
import mujoco as mj
import numpy as np
import torch
import warp as wp
from mjlab.sim import MujocoCfg, Simulation, SimulationCfg

from . import contact, mobile, models

ROOT = Path("data/mjlab")
AXES = {
    "piper": ("joint2", "joint4", "joint6"),
    "openarm": ("openarm_joint2", "openarm_joint4", "openarm_joint6"),
    "g1": ("left_knee_joint", "waist_yaw_joint", "right_elbow_joint"),
    "luna": ("front_left_wheel_joint_2", "Joint4_L", "Joint4_R"),
    "galbot": ("wheel1_joint", "left_arm_joint4", "right_arm_joint4"),
}
LOG_DT = 0.004


def table(path, rows):
    with path.open("w", newline="") as f:
        output = csv.DictWriter(f, fieldnames=rows[0].keys(), lineterminator="\n")
        output.writeheader()
        output.writerows(rows)


def bench_model(path, out):
    """Clamp the root, lock the grippers and unobserved omniwheel rollers.

    Keep body inertias, main wheel axes and joint controllers. No optical or
    force data enters identification. Full floating models are tested separately.
    """
    root = ET.parse(path).getroot()
    for tag in ("keyframe", "sensor", "equality", "tendon", "contact"):
        for item in root.findall(tag):
            root.remove(item)
    for parent in root.find("worldbody").iter():
        for item in list(parent):
            if (
                item.tag in ("freejoint", "geom")
                or item.tag == "joint"
                and any(k in item.get("name", "") for k in ("finger", "gripper", "passive"))
            ):
                parent.remove(item)
    drives = root.find("actuator")
    for drive in list(drives):
        if any(k in drive.get("joint", "") for k in ("finger", "gripper")):
            drives.remove(drive)
    root.find("option").set("iterations", "20")
    root.find("option").set("ls_iterations", "15")
    ET.ElementTree(root).write(out, encoding="utf-8", xml_declaration=True)
    m = mj.MjModel.from_xml_path(str(out))
    if (
        m.nq != m.nv
        or m.nu != m.nv
        or m.na
        or m.ngeom
        or not np.array_equal(np.sort(m.actuator_trnid[:, 0]), np.arange(m.nu))
    ):
        raise ValueError(f"Unexpected bench model layout for {path}")
    return m


def excitation(name, m):
    home = np.zeros(m.nq)
    if name == "piper":
        home[1:3] = [0.7, -1.1]
    elif name == "openarm":
        home[3] = 1.4
    elif name == "g1":
        for side in ("left", "right"):
            home[m.joint(side + "_knee_joint").id] = 0.25
            home[m.joint(side + "_elbow_joint").id] = 1.0
            home[m.joint(side + "_shoulder_roll_joint").id] = 0.25 if side == "left" else -0.25
    elif name == "galbot":
        home[:3] = [0.15, 0.25, 0.25]
    t = LOG_DT * np.arange(501)
    u = np.broadcast_to(home[m.actuator_trnid[:, 0]], (4, len(t), m.nu)).copy()
    for n, joint in enumerate(AXES[name]):
        i = int(np.flatnonzero(m.actuator_trnid[:, 0] == m.joint(joint).id)[0])
        velocity = m.actuator_biasprm[i, 1] == 0
        for trial in range(4):
            # Index 1 is reserved for a descending frequency sweep. Other runs ramp up.
            a = 1.45 if velocity else 0.14
            cycles = (0.6 + 0.28 * n + 0.43 * trial) * t + (0.48 + 0.26 * trial) * t * t
            if trial == 1:
                cycles = (4.1 + 0.25 * n) * t - 0.8 * t * t
            u[trial, :, i] += (
                a
                * (1.0, 0.8, 0.9, 0.7)[trial]
                * np.minimum(t / 0.15, 1)
                * np.sin(2 * np.pi * cycles + trial)
            )
    lim = m.actuator_ctrllimited.astype(bool)
    if np.any(u[:, :, lim] < m.actuator_ctrlrange[lim, 0]) or np.any(
        u[:, :, lim] > m.actuator_ctrlrange[lim, 1]
    ):
        raise ValueError(f"{name}: command outside model limits")
    return t, home, u.astype(np.float32)


def rollout(m, home, u, indices, values):
    """Advance mjlab/MuJoCo Warp on CPU with a fresh state for each trial."""
    m.dof_armature[indices] = values
    mj.mj_setConst(m, mj.MjData(m))
    dt = m.opt.timestep
    repeat = round(LOG_DT / dt)
    if repeat < 1 or abs(dt * repeat - LOG_DT) > 1e-10:
        raise ValueError("Nonintegral substep count")
    cfg = MujocoCfg(
        timestep=dt,
        integrator="implicitfast",
        iterations=20,
        ls_iterations=15,
        cone="elliptic" if m.opt.cone == mj.mjtCone.mjCONE_ELLIPTIC else "pyramidal",
        impratio=m.opt.impratio,
    )
    sim = Simulation(num_envs=len(u), cfg=SimulationCfg(mujoco=cfg), model=m, device="cpu")
    ctrl = torch.from_numpy(u)
    sim.data.qpos[:] = torch.as_tensor(home, dtype=torch.float32)
    pos = np.empty_like(u, dtype=np.float64)
    for k in range(u.shape[1]):
        pos[:, k] = sim.data.qpos[:].numpy()
        if k + 1 < u.shape[1]:
            sim.data.ctrl[:] = ctrl[:, k]
            for _ in range(repeat):
                sim.step()
    if (
        sim.wp_data.overflow.numpy().any()
        or not np.isfinite(pos).all()
        or not np.allclose(sim.data.time[:].numpy(), (u.shape[1] - 1) * LOG_DT, atol=0.0001)
    ):
        raise RuntimeError("Non-finite or interrupted mjlab rollout")
    return pos


def identify(name, path, exe, out, all_axes):
    bench = out / "bench.xml"
    m = bench_model(path, bench)
    t, home, u = excitation(name, m)
    indices = [m.joint(j).id for j in AXES[name]]
    x0 = m.dof_armature[indices].copy()
    target = x0 * np.array([1.8, 0.6, 1.5])
    truth = rollout(m, home, u, indices, target)
    if min(np.ptp(truth[1][:, indices], axis=0)) < 0.01:
        raise RuntimeError(f"{name}: inadequate test motion")
    original = rollout(m, home, u[1:2], indices, x0)[0]
    results = []
    conditions = [(16, 1, "lm", False), (12, 1, "lm", False)]
    conditions += [
        (12, 3, solver, bin_loss) for bin_loss in (False, True) for solver in ("lm", "hybrid")
    ]
    for bits, ntrain, solver, bin_loss in conditions:
        loss = "interval" if bin_loss else "l2"
        folder = out / f"{bits}bit_{ntrain}train_{solver}_{loss}"
        folder.mkdir(exist_ok=True)
        # Only the simulated commands and quantized angular displacement
        # reach the C++ optimizer. Keep true states for independent scoring.
        tick = 2 * np.pi / (2**bits)
        observed = home + tick * np.rint((truth - home) / tick)
        options = ["--solver", solver]
        if bin_loss:
            options += ["--encoder-ticks", str(2**bits)]
        x, limits, test = fit(exe, folder, bench, m, name, t, u, x0, observed, ntrain, options)
        tuned = rollout(m, home, u[1:2], indices, x)[0]

        def rmse(a):
            return float(np.sqrt(np.mean((a[:, indices] - truth[1][:, indices]) ** 2)))

        before, after = rmse(original), rmse(tuned)
        err = abs(x / target - 1)
        axes = [
            {"joint": j, "nominal": a, "synthetic": b, "estimated": c, "relative_error": e}
            for j, a, b, c, e in zip(AXES[name], x0, target, x, err)
        ]
        table(folder / "armature.csv", axes)
        case = {"robot": name, "bits": bits, "train_runs": ntrain, "solver": solver, "loss": loss}
        all_axes.extend([{**case, **axis} for axis in axes])
        np.savetxt(
            folder / "replay.csv",
            np.column_stack([t, truth[1][:, indices], original[:, indices], tuned[:, indices]]),
            delimiter=",",
            header="time,ref0,ref1,ref2,base0,base1,base2,fit0,fit1,fit2",
            comments="",
        )
        results.append(
            {
                **case,
                "bench_axes": m.nu,
                "cpp_initial_rad": float(test["initial_rad"]),
                "cpp_fit_rad": float(test["fitted_rad"]),
                "lab_initial_rad": before,
                "lab_fit_rad": after,
                "max_relative_error": float(err.max()),
                "at_bound": limits,
            }
        )
        print(results[-1], flush=True)
    return results


def fit(exe, out, bench, m, name, t, u, x0, observed, ntrain, options):
    qnames = [m.joint(i).name for i in range(m.nv)]
    header = ["time", *("q:" + j for j in qnames), *("u:" + qnames[j] for j in m.actuator_trnid[:, 0])]
    files = ("train", "test", "extra_1", "extra_2")[: 1 + ntrain]
    for k, split in enumerate(files):
        np.savetxt(
            out / (split + ".csv"),
            np.column_stack([t, observed[k], u[k]]),
            header=",".join(header),
            comments="",
            delimiter=",",
            fmt="%.12g",
        )
    params = out / "params.txt"
    params.write_text(
        "".join(f"armature {j} {v * 0.2:.10g} {v * 3:.10g}\n" for j, v in zip(AXES[name], x0))
    )
    proc = subprocess.run(
        [
            exe,
            "--onboard",
            "--from-rest",
            *options,
            "--params",
            params,
            *[arg for key in files[2:] for arg in ("--train", out / (key + ".csv"))],
            bench,
            out / "train.csv",
            out / "test.csv",
            "--out",
            out / "fit",
        ],
        text=True,
        capture_output=True,
        check=False,
    )
    (out / "solver.log").write_text(proc.stderr)
    if proc.returncode:
        raise RuntimeError(proc.stderr)
    (out / "scores.csv").write_text(proc.stdout)
    scores = list(csv.DictReader(proc.stdout.splitlines()))
    if [row["split"] for row in scores] != ["train"] * ntrain + ["test"]:
        raise RuntimeError(f"Unexpected split for {name}")
    test = scores[-1]
    with (out / "fit/fit.csv").open() as f:
        fit = list(csv.DictReader(f))
    if [row["targets"] for row in fit] != list(AXES[name]):
        raise RuntimeError("Bad split or parameter map")
    x = np.array([float(r["fitted"]) for r in fit])
    if not np.isfinite(x).all() or "local sensitivity rank 3/3" not in proc.stderr:
        raise RuntimeError(f"{name}: invalid fit or insufficient excitation")
    return x, sum(int(r["at_bound"]) for r in fit), test


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--sysid", type=Path, default=Path("build/sysid"))
    parser.add_argument("--robots", choices=AXES, nargs="+", default=list(AXES))
    parser.add_argument("--skip-ground", action="store_true")
    parser.add_argument("--out", type=Path, default=ROOT / "results")
    args = parser.parse_args()
    if len(set(args.robots)) != len(args.robots):
        parser.error("repeated robot name")
    if not args.sysid.is_file():
        parser.error(f"Build the native sysid executable first: {args.sysid}")
    wp.config.quiet = True
    print({p: version(p) for p in ("mjlab", "mujoco", "mujoco-warp", "torch", "warp-lang")})
    results, ground, axes = [], [], []
    for name in args.robots:
        out = args.out / name
        out.mkdir(exist_ok=True, parents=True)
        print("Running", name, flush=True)
        path = models.prepare(name)
        results.extend(identify(name, path, args.sysid.resolve(), out, axes))
        if name in contact.DRIVES and not args.skip_ground:
            full = mobile.prepare_ground() if name == "luna" else path
            ground.append(contact.check(name, full, out))
            print(ground[-1], flush=True)
    table(args.out / "identification.csv", results)
    table(args.out / "parameters_by_axis.csv", axes)
    if ground:
        table(args.out / "contact.csv", ground)
    # Regression gate for the high-resolution calibration. Coarse encoders
    # are a sensitivity study, not an assumption of successful recovery.
    for row in results:
        if row["bits"] == 16 and not (
            row["cpp_fit_rad"] < row["cpp_initial_rad"]
            and row["lab_fit_rad"] < row["lab_initial_rad"]
            and row["max_relative_error"] < 0.1
            and row["at_bound"] == 0
        ):
            raise RuntimeError(f"Identification check failed: {row}")


if __name__ == "__main__":
    main()
