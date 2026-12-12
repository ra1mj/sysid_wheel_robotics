"""Independent two-wheel kinematic and gyroscope logs, no extra packages."""
import argparse
import csv
import io
import math
from pathlib import Path
import random
import subprocess
from tempfile import TemporaryDirectory

LEFT, RIGHT, TRACK, BIAS = .073, .077, .394, .012
HEADER = "time,left,right,gz"


def generate(path, lag, phase, noisy=False, spikes=False, kind="", asynchronous=False):
    rng = random.Random(901)

    def motion(t):
        # Integrate a twist analytically, independent of the C++ window method.
        a, b = 1.8 + .1*phase, 3.71 - .4*phase
        y = t + phase
        dist = .17*y - .37*math.cos(1.31*y)/1.31 + .12*math.sin(.41*y)/.41
        angle = -.7*math.cos(a*y)/a + .5*math.sin(b*y)/b - .3*math.cos(.9*y)/.9
        rate = .7*math.sin(a*y) + .5*math.cos(b*y) + .3*math.sin(.9*y)
        if kind == "spin":
            dist = 0.
        elif kind == "straight":
            rate = angle = 0.
        elif kind == "affine":
            angle, rate = .024*y*y, .048*y
        elif kind == "periodic":
            angle, rate = math.sin(math.tau*y/.2)*.02, .02*math.tau/.2*math.cos(math.tau*y/.2)
        return ((dist-TRACK*angle/2)/LEFT, (dist+TRACK*angle/2)/RIGHT, rate)

    tick = math.tau / 4096
    rows = []
    for i in range(4501):
        t = .01*i
        te = t + (.002 + .0004*rng.random() if asynchronous else 0.)
        l, r, _ = motion(te)
        z = BIAS + motion(t-lag)[2]
        if noisy:
            l, r = [round(x/tick)*tick for x in (l, r)]
            z += rng.gauss(0, .004)
        if spikes and i % 271 == 11:
            z += 8.
        if asynchronous:
            rows.append([t, '?', '?', z])
            if not i % 2:
                rows.append([te, l, r, '?'])
        else:
            rows.append([t, l, r, z])
    with path.open("w", newline="") as f:
        writer = csv.writer(f, lineterminator="\n")
        writer.writerow(HEADER.split(','))
        writer.writerows(rows)


def check(exe, root):
    train, test = root/"train.csv", root/"test.csv"

    def invoke(*args, reject=False):
        result = subprocess.run([exe, train, test, *map(str, args)], capture_output=True, text=True)
        if reject:
            if result.returncode != 1 or not result.stderr:
                raise AssertionError(result)
            return
        if result.returncode:
            raise RuntimeError(result.stderr)
        rows = list(csv.DictReader(io.StringIO(result.stdout)))
        if [row["split"] for row in rows] != ["train", "test"]:
            raise AssertionError(rows)
        return rows

    def parameters(row, lag, tolerance):
        for key, expected in [('lag_s', lag), ('bias_rad_s', BIAS),
                              ('left_over_track', LEFT/TRACK), ('right_over_track', RIGHT/TRACK)]:
            if abs(float(row[key])-expected) > tolerance:
                raise AssertionError((key, expected, row))

    for name in ("spin", "straight", "affine", "periodic"):
        generate(train, 0., .3 if name != "periodic" else 0., kind=name)
        generate(test, 0., 2.1)
        invoke(reject=True)
        if name == 'affine':
            # Angular acceleration is constant so delay and bias are confounded.
            parameters(invoke("--lag", 0)[0], 0., .0001)
    generate(train, -.042, 1.)
    generate(test, -.042, 2.1)
    parameters(invoke()[0], -.042, .0001)
    invoke("--max-lag", .015, reject=True)
    invoke("--track", 0, reject=True)
    invoke("--straight", 1, 3, 6, reject=True)
    invoke("--track", .39, "--straight", 1, 13, 13, reject=True)
    invoke("--lag", 0, "--max-lag", .2, reject=True)
    if subprocess.run([exe, train, train], capture_output=True).returncode != 1:
        raise AssertionError("accepted reused test log")
    for line in ("0,1,?,0", "0,?,?,?", "0,1,1,NaN", "0,1,1,1,", "0,1,1,0\n0,1,1,2"):
        train.write_text(HEADER+"\n"+line+"\n")
        invoke(reject=True)

    lag = .037
    generate(train, lag, .45, noisy=True, spikes=True, asynchronous=True)
    generate(test, lag, 2.35, noisy=True, asynchronous=True)
    fitted, held = invoke()
    parameters(fitted, lag, .0015)
    if any(fitted[key] for key in ("track_m", "left_m", "right_m")):
        raise AssertionError("absolute scale must be left blank without anchor")
    assert float(held["rate_rmse_rad_s"]) < .003
    assert float(held["rate_rmse_rad_s"]) < .1 * float(held["raw_rate_rmse_rad_s"])
    assert float(held["yaw_rmse_rad"]) < .015
    for args in (("--track", TRACK), ("--straight", 2., 2./LEFT, 2./RIGHT)):
        anchored = invoke(*args)[1]
        for key, expected in (("track_m", TRACK), ("left_m", LEFT), ("right_m", RIGHT)):
            assert abs(float(anchored[key])/expected-1.) < .002, anchored
    # Reuse, even via a copy, does not validate the model.
    backup = test.read_bytes()
    test.write_bytes(train.read_bytes())
    invoke(reject=True)
    test.write_bytes(backup)
    # Change all held-out measurements. The training report must not move.
    backup = test.read_bytes()
    generate(test, -.02, 1.2, noisy=True)
    assert invoke()[0] == fitted
    test.write_bytes(backup)
    print("Asynchronous, noisy gyro and quantized encoder test", held)
    print("Anchored by a separate 2 m straight segment", anchored)
    print("Degenerate motion, delay ambiguity, malformed input, reuse checks passed")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("exe", type=Path)
    parser.add_argument("--save", type=Path)
    args = parser.parse_args()
    with TemporaryDirectory() as temp:
        output = args.save or Path(temp)
        output.mkdir(parents=True, exist_ok=True)
        check(args.exe.resolve(), output)
