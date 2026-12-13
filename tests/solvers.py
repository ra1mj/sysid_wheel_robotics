"""End-to-end optimizer tests with independent reference MJCF and analytic LS."""
import csv
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory

import mujoco as mj
import numpy as np

DT = 0.005
MASS = 1.47
GAIN = 1.31
SHARED = "mass_scale rail,rotor 0.6 2.3\n"
BOTH = SHARED + "gain_scale servo 0.5 1.8  # scale gain and feedback\n"


def xml(mass, gain):
    # Independent motor axes with known mass and inertia, plus one PD actuator.
    return f"""<mujoco>
      <option timestep="{DT}" gravity="0 0 0" integrator="Euler"/>
      <worldbody>
        <body name="rail">
          <joint type="slide" name="travel" axis="1 0 0"/>
          <inertial mass="{mass}" pos="0 0 0" diaginertia="{0.01*mass} {0.01*mass} {0.01*mass}"/>
        </body>
        <body name="rotor">
          <joint name="spin" axis="0 0 1"/>
          <inertial mass="{2*mass}" pos="0 0 0" diaginertia="{0.02*mass} {0.02*mass} {0.02*mass}"/>
        </body>
        <body name="arm">
          <joint name="arm_angle" axis="0 0 1"/>
          <inertial mass="1" pos="0 0 0" diaginertia="0.05 0.05 0.05"/>
        </body>
      </worldbody>
      <actuator>
        <motor name="linear_motor" joint="travel"/>
        <motor name="torque_motor" joint="spin"/>
        <position name="servo" joint="arm_angle" kp="{7*gain}" kv="{0.6*gain}"/>
      </actuator>
    </mujoco>"""


def record(truth, active, phase):
    state = mj.MjData(truth)
    t = DT*np.arange(201)
    ctrl = np.column_stack((1.3*np.sin(8*t + phase), 0.04*np.cos(6*t + phase),
                            0.7*np.sin(9*t - phase))) * active
    samples = []
    for ti, u in zip(t, ctrl):
        samples.append([ti, *state.qpos, *state.qvel, *u])
        state.ctrl[:] = u
        mj.mj_step(truth, state)
    return np.array(samples)


def reference_scale(data, window, translation, velocity):
    # For these two uncoupled motors, the windowed Euler prediction is affine
    # in 1/mass_scale. Solve for that scalar using the measured start of each
    # window. This also checks whether the last transition of a window counts.
    numerator = denominator = 0
    weights = np.array([translation, 1, translation*velocity, velocity])
    for k in range(0, len(data)-1, window):
        block = data[k:k+window+1]
        dv = DT*np.cumsum(block[:-1, 7:9] / [1.0, 0.02], axis=0)
        dq = DT*np.cumsum(dv, axis=0)
        elapsed = (block[1:, 0] - block[0, 0])[:, None]
        bq = block[1:, 1:3] - block[0, 1:3] - elapsed*block[0, 4:6]
        bv = block[1:, 4:6] - block[0, 4:6]
        x, y = np.hstack((dq, dv))*weights, np.hstack((bq, bv))*weights
        numerator += np.sum(x*y)
        denominator += np.sum(x*x)
    return denominator/numerator


def check(exe, root):
    def save(name, data):
        np.savetxt(root / name, data, delimiter=",")

    def fit(label, *opts, config=SHARED, train="a.csv", test="motors.csv", fail=None):
        (root / "params.txt").write_text(config)
        result = subprocess.run(
            [exe, "nominal.xml", train, test, "--params", "params.txt",
             "--out", label, "--threads", "2", *opts],
            cwd=root, text=True, capture_output=True)
        if fail:
            if result.returncode == 0 or fail not in result.stderr or (root / label).exists():
                raise AssertionError(f"{label} expected rejection: {result.stderr}")
            return
        if result.returncode:
            raise RuntimeError(f"{label}: {result.stderr}")
        with (root / label / "fit.csv").open() as f:
            report = list(csv.DictReader(f))
        if config.startswith(SHARED) and report[0]["targets"] != "rail,rotor":
            raise AssertionError("wrong shared parameter export")
        params = np.array([float(r["fitted"]) for r in report])
        rows = list(csv.DictReader(result.stdout.splitlines()))
        print(label, params, "test RMSE", rows[-1]["fitted_rmse"])
        return params, rows, result.stderr

    (root / "nominal.xml").write_text(xml(1, 1))
    truth = mj.MjModel.from_xml_string(xml(MASS, GAIN))
    a = record(truth, [1, 1, 0], 0.7)  # gain is unobservable in this recording
    save("a.csv", a)
    save("b.csv", record(truth, [0, 0, 1], 1.1))
    save("test.csv", record(truth, [1, 1, 1], 2.2))
    motors = record(truth, [1, 1, 0], 2.2)
    save("motors.csv", motors)

    de = ["--population", "12", "--generations", "20", "--seed", "9"]
    p, rows, log = fit("de", "--solver", "de", *de)
    np.testing.assert_allclose(p, [MASS], rtol=0.01)
    if float(rows[-1]["fitted_rmse"]) >= 0.04*float(rows[-1]["initial_rmse"]):
        raise AssertionError("DE failed to improve held-out mass test")
    if "DE best" not in log or "LM " in log:
        raise AssertionError("standalone DE did not run independently")

    for algorithm in ("lm", "hybrid"):
        opts = ["--solver", algorithm, "--train", "b.csv"]
        if algorithm == "hybrid":
            opts += ["--population", "8", "--generations", "2", "--seed", "21"]
        p, rows, log = fit(algorithm, *opts, config=BOTH, test="test.csv")
        if ("DE best" in log) != (algorithm == "hybrid") or "LM " not in log:
            raise AssertionError("unexpected solver stages")
        if [r["split"] for r in rows] != ["train", "train", "test"]:
            raise AssertionError("wrong training split")
        np.testing.assert_allclose(p, [MASS, GAIN], rtol=1e-6)
        fitted = mj.MjModel.from_binary_path(str(root / algorithm / "fitted.mjb"))
        for key in ("body_mass", "body_inertia", "actuator_gainprm", "actuator_biasprm"):
            np.testing.assert_allclose(getattr(fitted, key), getattr(truth, key), rtol=1e-6)
        if float(rows[-1]["fitted_rmse"]) > 1e-7:
            raise AssertionError("poor full held-out replay")

    # Perturb positions and velocities differently so changing weights, omitting
    # a reset or dropping window endpoints changes the analytic optimum.
    mismatch = a.copy()
    mismatch[:, 1] *= 1.035
    mismatch[:, 5] *= 0.96
    save("mismatch.csv", mismatch)
    p, rows, _ = fit("window", "--window", "37", "--velocity", "0.14",
                     "--translation", "4", train="mismatch.csv")
    np.testing.assert_allclose(p, [reference_scale(mismatch, 37, 4, 0.14)], rtol=1e-6)
    metrics = rows[-1]
    # Zero initial position and velocity make full replay errors proportional
    # to the inverse mass change, even though fitting used 37-step restarts.
    full_error = (MASS/p[0]-1)*motors[:, 1:4]
    expected = np.sqrt(np.mean((full_error*[4, 1, 1])**2))
    np.testing.assert_allclose(float(metrics["fitted_rmse"]), expected, rtol=1e-8)

    # Inside a half-tick bin, hinge residuals have 0.001 weight. The
    # independent slide and the reported held-out error stay unmodified.
    wobble = a.copy()
    wobble[:, 2] *= 1.03
    save("wobble.csv", wobble)
    x, y = a[:, 1:3].T
    expected_gain = (x @ x + 1e-6*1.03*(y @ y)) / (x @ x + 1e-6*(y @ y))
    assert np.max(np.abs(y*(1.03-expected_gain))) < np.pi/64
    p, rows, _ = fit("ticks", "--encoder-ticks", "64", train="wobble.csv")
    np.testing.assert_allclose(p, [MASS/expected_gain], rtol=1e-6)
    expected = (MASS/p[0]-1)*motors[:, 1:4]
    np.testing.assert_allclose(float(rows[-1]["fitted_rmse"]), np.sqrt(np.mean(expected**2)), atol=1e-12)
    fit("invalid_ticks", "--encoder-ticks", "1", fail="out of range")

    corrupted = a.copy()
    corrupted[6::9, 2] += 0.2
    save("outliers.csv", corrupted)
    plain, plain_rows, _ = fit("plain", train="outliers.csv")
    robust, robust_rows, _ = fit("robust", "--huber", "0.001", train="outliers.csv")
    if abs(robust[0]-MASS) >= 0.1*abs(plain[0]-MASS):
        raise AssertionError("Huber did not reduce outlier sensitivity")
    if float(robust_rows[-1]["fitted_rmse"]) >= float(plain_rows[-1]["fitted_rmse"]):
        raise AssertionError("Huber failed to improve holdout against outliers")

    # Uneven block widths, shuffled parameters, zero-width third block.
    cfg = "armature spin 0 0.1\ndamping travel 0 2\ndamping spin 0 0.3\n"
    flags = ["--velocity", "0.05", "--translation", "2", "--window", "42",
             "--huber", "0.03", "--iterations", "3"]
    fast, _, log = fit("packed", *flags, config=cfg)
    dense, _, ref = fit("dense", "--dense", *flags, config=cfg)
    assert "Jacobian 2/3" in log and "Jacobian 3/3" in ref
    np.testing.assert_allclose(fast, dense, atol=1e-9)
    # An equality couples the two axes and must force uncompressed differences.
    (root/"nominal.xml").write_text(xml(1,1).replace("</mujoco>",
        '<equality><joint joint1="travel" joint2="spin"/></equality></mujoco>'))
    _, _, log = fit("coupled", *flags, config=cfg)
    assert "Jacobian 3/3" in log
    (root/"nominal.xml").write_text(xml(1,1))

    fit("static", train="b.csv", fail="no measurable sensitivity")
    fit("repeated", config=SHARED*2, fail="repeated target")
    fit("leak", "--train", "motors.csv", fail="training file repeated")
    malformed = a.copy()
    malformed[10, 0] += DT/2
    save("bad.csv", malformed)
    fit("bad_time", train="bad.csv", fail="uniform samples")
    save("bad.csv", a[:, :-1])
    fit("bad_columns", train="bad.csv", fail="columns")
    print("invalid input, data leakage, missing excitation and repeated targets rejected")


if __name__ == "__main__":
    with TemporaryDirectory() as tmp:
        check(Path(sys.argv[1]).resolve(), Path(tmp))
