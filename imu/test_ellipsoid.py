"""Generate static IMU means, calibrate, reload and test. Python stdlib only."""
import argparse
import csv
import io
import math
from pathlib import Path
import random
import subprocess
import tempfile

G = 9.792
BIAS = (.24, -.18, .08)
DISTORT = ((1.036, .017, -.009), (.017, .963, .012), (-.009, .012, 1.022))
HEADER = ["time", "ax", "ay", "az", "gx", "gy", "gz"]


def dot(x, y):
    return sum(a*b for a, b in zip(x, y))


def points(n, offset=0):
    # Fibonacci sphere in the sensor frame, without specifying orientation to the fit.
    for i in range(n):
        a = i*math.pi*(3-math.sqrt(5)) + offset
        z = (i+.5)*2/n-1
        s = math.sqrt(1-z*z)
        yield (s*math.cos(a), s*math.sin(a), z)


def write(path, directions, *, temperature=False, noisy=False, spin=0.):
    rng = random.Random(813)
    with path.open("w", newline="") as f:
        out = csv.writer(f)
        out.writerow(HEADER + (["temperature"] if temperature else []))
        for i, u in enumerate(directions):
            raw = [G*dot(m, u)+b for m, b in zip(DISTORT, BIAS)]
            if noisy:
                raw = [x+rng.gauss(0, .002) for x in raw]
                if i % 12 == 0:
                    raw[2] += .85
            row = [i*4, *raw, .001, -.002, spin]
            out.writerow(row + ([20+i*.05] if temperature else []))


def read(path):
    with path.open() as f:
        data = csv.reader(f)
        header = next(data)
        return header, [list(map(float, row)) for row in data]


def check(exe, folder):
    train, test, params, output = [folder / (name+".csv") for name in
                                   ("imu_train", "imu_test", "ellipsoid", "corrected")]
    directions = list(points(48, .72))
    write(test, directions, temperature=True)
    fit = [exe, "fit", train, test, params, str(G)]
    apply = [exe, "apply", params, test, output]

    def verify(tolerance):
        report = list(csv.DictReader(io.StringIO(subprocess.check_output(fit, text=True))))
        before, after = (float(report[1][key]) for key in
                         ("raw_norm_rmse_m_s2", "corrected_norm_rmse_m_s2"))
        assert after < tolerance < before, report
        _, rows = read(params)
        gravity, bx, by, bz, xx, yy, zz, xy, xz, yz = rows[0]
        assert gravity == G
        assert math.dist((bx, by, bz), BIAS) < tolerance
        correction = ((xx, xy, xz), (xy, yy, yz), (xz, yz, zz))
        for i, row in enumerate(correction):
            for j, column in enumerate(zip(*DISTORT)):
                assert abs(dot(row, column) - int(i == j)) < tolerance
        subprocess.check_call(apply)
        h0, raw = read(test)
        h1, corrected = read(output)
        assert h0 == h1 and len(raw) == len(corrected)
        for old, row, u in zip(raw, corrected, directions):
            assert old[0] == row[0] and old[4:] == row[4:]
            assert math.dist(row[1:4], [G*v for v in u]) < 3*tolerance
        print(f"test norm RMSE [m/s^2] {before:.8g} -> {after:.8g}")

    write(train, points(12))
    verify(1e-10)
    with tempfile.TemporaryDirectory() as tmp:
        invalid = Path(tmp) / "invalid.csv"
        for d, spin in ((points(11), 0), (points(24), 1),
                        (((x,y,0) for x,y,z in points(12)), 0),
                        (((x,y,abs(z)) for x,y,z in points(30)), 0),
                        (((1.,0.,0.), (-1.,0.,0.), (0.,1.,0.), (0.,-1.,0.),
                          (0.,0.,1.), (0.,0.,-1.))*4, 0)):
            write(invalid, d, spin=spin)
            bad_fit = [exe, "fit", invalid, test, Path(tmp) / "bad.csv", str(G)]
            res = subprocess.run(bad_fit, text=True, capture_output=True)
            assert res.returncode == 1 and res.stderr, res
        header, rows = read(params)
        rows[0][4] = -1
        with invalid.open("w", newline="") as f:
            csv.writer(f).writerows([header, *rows])
        res = subprocess.run([exe, "apply", invalid, test, output], capture_output=True)
        assert res.returncode == 1 and b"invalid bias" in res.stderr
    write(train, points(96), temperature=True, noisy=True)
    verify(.004)
    for cmd in [["fit", train, train, params], ["apply", params, test, test]]:
        assert subprocess.run([exe, *cmd], capture_output=True).returncode == 1


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("exe", type=Path)
    parser.add_argument("--save", type=Path, help="keep the synthetic dataset and calibration")
    args = parser.parse_args()
    if args.save:
        args.save.mkdir(parents=True, exist_ok=True)
        check(args.exe.resolve(), args.save)
    else:
        with tempfile.TemporaryDirectory() as directory:
            check(args.exe.resolve(), Path(directory))
