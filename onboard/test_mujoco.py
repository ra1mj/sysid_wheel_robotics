"""Exercise reduced instrumentation, torque conversion and hidden-state carryover."""

import csv
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory

import mujoco as mj
import numpy as np

exe = Path(sys.argv[1]).resolve()
repo = Path(__file__).resolve().parents[1]
ex = repo / "power/example"
xml = ex / "robot.xml"


def verify(root):
    def save(name, head, data):
        with (root / name).open("w", newline="") as f:
            out = csv.writer(f, lineterminator="\n")
            if head:
                out.writerow(head.split(","))
            out.writerows(data)

    def run(*opts, reject=False):
        p = subprocess.run([exe, *opts], cwd=root, capture_output=True, text=True)
        if reject:
            assert p.returncode == 1, (p.stdout, p.stderr)
            return
        if p.returncode:
            raise RuntimeError(p.stderr)
        return list(csv.DictReader(p.stdout.splitlines()))

    # Current is an independent input, not computed from the desired command.
    # Reversed header order tests mapping by joint name.
    model = mj.MjModel.from_xml_path(str(xml))
    model.dof_damping[:] = [0.091, 0.087]
    model.dof_armature[:] = [0.015, 0.012]
    model.dof_frictionloss[:] = [0.08, 0.09]
    mj.mj_setConst(model, mj.MjData(model))
    (root / "motors.txt").write_text("R 0.11 -0.003\nL 0.12 -0.002\n")
    for phase, name in [(0, "train.csv"), (0.8, "test.csv")]:
        d = mj.MjData(model)
        rows = []
        for i in range(1801):
            t = 0.005 * i
            current = np.array(
                [
                    5 * np.sin(4 * t + phase) + np.sin(11 * t),
                    6 * np.cos(2.2 * t + phase),
                ]
            )
            temp = 30 + np.array([t * 3, 2 * t])
            rows.append(
                [current[1], t, d.qpos[0], temp[0], d.qpos[1], current[0], temp[1]]
            )
            d.ctrl[:] = (
                current * [0.12, 0.11] * (1 + np.array([-0.002, -0.003]) * (temp - 25))
            )
            mj.mj_step(model, d)
        save(name, "iq:right,time,q:left,temp:left,q:right,iq:left,temp:right", rows)
    args = ["--onboard", "--from-rest", "--iq-map", "motors.txt"]
    train, test = run(*args, xml, "train.csv", "test.csv", "--out", "current")
    print("Iq + encoder test RMSE", test["initial_rad"], test["fitted_rad"])
    assert float(test["fitted_rad"]) < 1e-6
    result = mj.MjModel.from_binary_path(str(root / "current/fitted.mjb"))
    for field in ["dof_damping", "dof_armature", "dof_frictionloss"]:
        np.testing.assert_allclose(
            getattr(result, field), getattr(model, field), rtol=1e-5
        )
    run(
        "--onboard", "--iq-map", "motors.txt", xml, "train.csv", "test.csv", reject=True
    )

    # Filter state after the first frame must evolve across training windows.
    wheels = repo / "examples/wheels.xml"
    m = mj.MjModel.from_xml_path(str(wheels))
    m.dof_damping[:] = 0.09
    mj.mj_setConst(m, mj.MjData(m))
    for phase, name in [(0.5, "wheels_train.csv"), (0.8, "wheels_test.csv")]:
        d = mj.MjData(m)
        rows = []
        for i in range(600):
            t = 0.002 * i
            d.ctrl[:] = [10 * np.sin(8 * t + phase), 12 * np.cos(5 * t + phase)]
            rows.append([t, *d.qpos, *d.ctrl])
            mj.mj_step(m, d)
        save(name, "time,q:left,q:right,u:left,u:right", rows)
    (root / "params.txt").write_text("damping left,right 0 0.2\n")
    rows = run(
        "--onboard",
        "--from-rest",
        "--window",
        "15",
        "--params",
        "params.txt",
        wheels,
        "wheels_train.csv",
        "wheels_test.csv",
        "--out",
        "wheels",
    )
    assert float(rows[1]["fitted_rad"]) < 1e-6
    print("Position-only filtered velocity servo with windows", rows[1]["fitted_rad"])

    # Build a reference trajectory by replaying an initially stationary rig
    # with an explicit initial state and no further telemetry.
    rows = []
    for i in range(401):
        t = i * 0.005
        rows.append(
            [
                t,
                0,
                0,
                0,
                0,
                0.5 * np.sin(3 * t),
                6 * np.cos(8 * t),
                22,
                *([0.6, 22, 0, 22, 22, 22, 22] if not i else ["?"] * 7),
                "?",
                "?",
            ]
        )
    save("reference.csv", None, rows)
    power = ["--power", ex / "power.txt"]
    run(*power, "--replay", "--out", "reference", xml, "reference.csv")
    source = np.genfromtxt(root / "reference/power_0.csv", names=True, delimiter=",")
    # Recover the position from speed at each step (semi-implicit Euler).
    speed = np.column_stack(
        [source["m0_speed_rad_s"] / 2, source["m1_speed_rad_s"] / 1.5]
    )
    q = 0.005 * np.cumsum(speed, axis=0)
    compact = [
        [r[0], *pos, *r[5:7], i["m0_current_A"], i["m1_current_A"], 52, 58]
        for r, pos, i in zip(rows, q, source)
    ]
    head = "time,q:left,q:right,u:left,u:right,iq:left,iq:right,temp:left,temp:right"
    save("compact.csv", head, compact)
    # Decimate electrical observations to mimic sparse CAN feedback.
    for i, r in enumerate(compact):
        if i % 5:
            r[5:7] = ["?", "?"]
        r[7:] = [65, 70]
    save("sparse.csv", head, compact)
    reduced = ["--onboard", "--from-rest", "--soc", ".6", "--cold-start", "22", *power]
    report = run(*reduced, "--replay", "--out", "minimal", xml, "sparse.csv")[0]
    assert not report["winding_rmse_C"] and not report["power_rmse_W"]
    assert float(report["fitted_rad"]) < 1e-8 and float(report["iq_rmse_A"]) < 1e-8
    compare = np.genfromtxt(root / "minimal/power_0.csv", names=True, delimiter=",")
    for key in compare.dtype.names:
        np.testing.assert_allclose(compare[key], source[key][:-1], atol=1e-8)
    (root / "r.params").write_text("r_scale L,R .7 1.4\n")
    # Deliberately perturb the profile; reset mechanical state every 10 frames,
    # with no measurements of SOC, temperature or polarization at those points.
    (root / "winding.csv").write_text(
        (ex / "winding.csv").read_text().replace("0.65,", "0.6,")
    )
    (root / "pack.csv").write_text((ex / "pack.csv").read_text())
    (root / "power.txt").write_text((ex / "power.txt").read_text())
    fitting = [
        *reduced[:-1],
        "power.txt",
        "--iq-weight",
        ".1",
        "--window",
        "10",
        "--params",
        "r.params",
        "--out",
        "window",
        xml,
        "sparse.csv",
        "compact.csv",
    ]
    scores = run(*fitting)
    assert float(scores[-1]["iq_rmse_A"]) < 1e-7
    # Holdout observations are scored but never reset or fed to the model.
    for row in compact:
        row[5:7] = [91, 92]
    save("altered.csv", head, compact)
    changed = run(*fitting[:-1], "altered.csv")
    assert changed[-1]["net_Wh"] == scores[-1]["net_Wh"]
    assert changed[-1]["fitted_rad"] == scores[-1]["fitted_rad"]
    assert float(changed[-1]["iq_rmse_A"]) > 80
    run("--onboard", "--from-rest", *power, "--replay", xml, "sparse.csv", reject=True)
    run(*reduced, "--iq-map", "motors.txt", "--replay", xml, "sparse.csv", reject=True)
    print(
        "Unmeasured state propagation, sparse Iq, and no future observation feedback passed"
    )


with TemporaryDirectory() as tmp:
    verify(Path(tmp))
