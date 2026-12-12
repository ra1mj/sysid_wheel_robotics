"""Independent inverse kinematics and circular arc integration, no dependencies."""
import argparse
import csv
import io
import math
from pathlib import Path
import random
import subprocess
import tempfile

CASES = {
    "diff": ([.074, .076], .406),
    "mecanum": ([.071, .073, .074, .076], .345),
    "omni3": ([.075, .078, .073], .221),
}


def encoders(mode, x, y, yaw_distance):
    if mode == "diff":
        return [x - yaw_distance / 2, x + yaw_distance / 2]
    if mode == "mecanum":
        z = yaw_distance
        return [x-y-z, x+y+z, x+y-z, x-y+z]
    return [-x * math.sin(a) + y * math.cos(a) + yaw_distance
            for a in (0, math.tau / 3, -math.tau / 3)]


def make_log(path, mode, phase, noisy=False, straight=False):
    r, span = CASES[mode]
    rng = random.Random(286)
    x, y, a = .35, -.2, 3.04
    phi = [0.] * len(r)
    with path.open("w", newline="") as file:
        out = csv.writer(file)
        for i in range(601):
            sigma = 0.
            if noisy and i:
                sigma = .00008 if i % 29 else .08
            out.writerow([.08*i, x+rng.gauss(0, sigma), y+rng.gauss(0, sigma),
                          math.remainder(a+rng.gauss(0, 2*sigma), math.tau), *phi])
            t = i * .08 + phase
            dx = .03 * math.cos(.57*t) + .009
            dy = 0 if mode == "diff" else .02 * math.sin(.37*t)
            da = 0 if straight else .045 * math.sin(.83*t) + .012
            for k, u in enumerate(encoders(mode, dx, dy, span*da)):
                phi[k] += u/r[k]
            if da:
                c = (math.sin(a+da) - math.sin(a))/da
                s = (math.cos(a) - math.cos(a+da))/da
            else:
                c, s = math.cos(a), math.sin(a)
            x += c*dx - s*dy
            y += s*dx + c*dy
            a += da


def check(exe, folder):
    for mode, (r, span) in CASES.items():
        train, test = (folder / f"{mode}_{name}.csv" for name in ("train", "test"))
        make_log(test, mode, 2.73)
        command = [exe, mode, train, test, ".08", str(span * .94)]

        def run(*args):
            result = subprocess.check_output([*command, *args], text=True)
            table = list(csv.DictReader(io.StringIO(result)))
            nominal, fit = table[1], table[3]
            assert fit["source"] == "fitted" and fit["split"] == "test"
            truth = [*r, span]
            estimate = [float(x) for x in list(fit.values())[2:-2]]
            assert len(estimate) == len(truth)
            error = max(abs(x/v-1.) for x, v in zip(estimate, truth))
            return (error, float(fit["position_rmse_m"]), float(fit["yaw_rmse_rad"]),
                    float(nominal["position_rmse_m"]))

        make_log(train, mode, 0)
        err, pos, yaw, _ = run()
        assert max(err, pos, yaw) < 1e-9, (mode, err, pos, yaw)
        make_log(train, mode, 0, straight=True)
        failure = subprocess.run(command, text=True, capture_output=True)
        assert failure.returncode != 0 and "insufficient" in failure.stderr, failure
        make_log(train, mode, 0, noisy=True)
        err, pos, yaw, initial = run()
        _, ols, _, _ = run("--ols")
        assert err < .003 and yaw < .01 and pos < min(.01, ols, initial), (mode, err, pos, yaw, ols)
        print(f"{mode}: max geometry error {err:.3%}, test yaw {yaw:.6f} rad,"
              f" test position [m] nominal {initial:.6f}, OLS {ols:.6f}, Huber {pos:.6f}")

    for content in ("0,1,2,3,4,5\n0,1,2,3,4,5\n", "0,1,nan,3,4,5\n", "0,,1,2,3,4,5\n"):
        bad = folder / "invalid.csv"
        bad.write_text(content)
        failure = subprocess.run([exe, "diff", bad, folder / "diff_test.csv"],
                                 text=True, capture_output=True)
        assert failure.returncode != 0 and "invalid.csv:" in failure.stderr, failure
        bad.unlink()


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("exe", type=Path)
    parser.add_argument("--save", type=Path, help="retain noisy train and clean test CSVs")
    args = parser.parse_args()
    if args.save:
        args.save.mkdir(parents=True, exist_ok=True)
        check(args.exe.resolve(), args.save)
    else:
        with tempfile.TemporaryDirectory() as tmp:
            check(args.exe.resolve(), Path(tmp))
