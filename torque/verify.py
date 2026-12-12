"""Exercise torque_id on analytic motion traces. Python 3 standard library only."""
import argparse
import csv
import io
import math
from pathlib import Path
import random
import subprocess
import tempfile


WHEELS = {"left": (.072, .117, .241, -.032), "right": (.045, .18, .17, .051)}
ARM = {"shoulder": (.19, .16, .35, .05, 1.8, .43)}
COLUMNS = ["inertia", "damping", "coulomb", "bias", "gravity_sin", "gravity_cos"]


def generate(path, joints, *, test=False, direct=False, spikes=False, drift=False):
    rng = random.Random(41 if test else 17)
    with path.open("w", newline="") as sink:
        writer = csv.writer(sink)
        header = ["time", "joint", "q", "dq", "tau"]
        writer.writerow(header + (["ddq"] if direct else []))
        t = 0.
        for k in range(2700 if test else 4500):
            t += .005 * (1 + rng.uniform(-.08, .08))
            for j, (name, beta) in enumerate(joints.items()):
                # Independent multi-tone motion with analytic derivatives.
                omega = (2.1, 5.4) if test else (1.6, 4.1)
                q = v = a = 0.
                for amplitude, w in zip((1.25, .38), omega):
                    phase = t * w + .6 * (j + int(test))
                    q += amplitude * math.sin(phase)
                    v += amplitude * w * math.cos(phase)
                    a -= amplitude * w * w * math.sin(phase)
                terms = (a, v, math.copysign(1., v), 1., math.sin(q), math.cos(q))
                tau = sum(x * b for x, b in zip(terms, beta))
                if drift and k < 3000:
                    tau += .25 * v
                if spikes:
                    tau += rng.gauss(0., .006)
                    if k % 67 == 7:
                        tau += math.copysign(9., v)
                writer.writerow([t, name, q, v, tau] + ([a] if direct else []))


def run(exe, train, test, *args, fail=""):
    proc = subprocess.run([exe, *args, train, test], capture_output=True, text=True)
    if fail:
        if not proc.returncode or fail not in proc.stderr or proc.stdout:
            raise RuntimeError(f"Expected failure containing {fail}: {proc}")
        return
    proc.check_returncode()
    return {row["joint"]: row for row in csv.DictReader(io.StringIO(proc.stdout))}


def check_fit(rows, expected, tolerance):
    if rows.keys() != expected.keys():
        raise RuntimeError("Wrong joints")
    for name, beta in expected.items():
        row = rows[name]
        for column, value in zip(COLUMNS, beta):
            if not math.isclose(float(row[column]), value, abs_tol=tolerance):
                raise RuntimeError(f"{name}: {column} != {value}, got {row}")
        if row["physical"] != "1" or not float(row["test_rmse"]) < tolerance:
            raise RuntimeError(f"Bad held-out result {row}")


def verify(exe, directory):
    def pair(prefix, joints, **options):
        train = directory / (prefix + "_train.csv")
        test = directory / (prefix + "_test.csv")
        generate(train, joints, **options)
        generate(test, joints, test=True, direct=options.get("direct", False))
        return train, test

    wheels = pair("wheel", WHEELS, spikes=True)
    ordinary = run(exe, *wheels, "--method", "ols")
    robust = run(exe, *wheels, "--method", "huber", "--window", "5")
    check_fit(robust, WHEELS, .002)
    for name in WHEELS:
        before = float(ordinary[name]["test_rmse"])
        after = float(robust[name]["test_rmse"])
        print(f"{name} measured-speed integral model, test RMSE (Nm): "
              f"OLS {before:.6g}, Huber {after:.6g}")
        if not after < .05 * before:
            raise RuntimeError("Huber failed to suppress torque spikes")

    arm = pair("arm", ARM, direct=True)
    for method in ("ols", "huber", "rls"):
        options = ("--forget", "1") if method == "rls" else ()
        result = run(exe, *arm, "--method", method, "--gravity", *options)
        check_fit(result, ARM, 1e-10)
        print(f"single-link gravity {method}, test RMSE (Nm): "
              + result["shoulder"]["test_rmse"])

    drift = pair("drift", ARM, direct=True, drift=True)
    before = run(exe, *drift, "--method", "ols", "--gravity")
    after = run(exe, *drift, "--method", "rls", "--forget", ".995", "--gravity")
    check_fit(after, ARM, .003)
    baseline = float(before["shoulder"]["test_rmse"])
    rls = float(after["shoulder"]["test_rmse"])
    if not rls < baseline * .02:
        raise RuntimeError("RLS failed to adapt to the damping change")
    print(f"damping change, test RMSE (Nm): OLS {baseline:.6g}, RLS {rls:.6g}")

    # Reject degenerate excitation and invalid records before reporting results.
    with tempfile.TemporaryDirectory() as scratch:
        bad = Path(scratch) / "bad.csv"
        lines = arm[0].read_text().splitlines()
        # One direction only: bias and Coulomb terms become indistinguishable.
        positive = [line for line in lines[1:] if float(line.split(",")[3]) > 0]
        bad.write_text("\n".join(lines[:1] + positive))
        run(exe, bad, arm[1], fail="insufficient excitation")
        bad.write_text("\n".join(lines[:2] + lines[1:3]))
        run(exe, bad, arm[1], fail="time must increase")
        bad.write_text(lines[0] + "\n0,shoulder,0,1,nan,1\n")
        run(exe, bad, arm[1], fail="finite")
        run(exe, arm[0], arm[0], fail="separate train")
        run(exe, *arm, "--window", "3", fail="without ddq")
        run(exe, *arm, "--method", "rls", "--forget", "1.1", fail="--forget")
    print("torque_id checks passed")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("executable", type=Path)
    parser.add_argument("--examples", type=Path, help="write example CSVs to a new directory")
    args = parser.parse_args()
    if args.examples:
        args.examples.mkdir(parents=True)
        verify(args.executable.resolve(), args.examples)
    else:
        with tempfile.TemporaryDirectory() as tmp:
            verify(args.executable.resolve(), Path(tmp))
