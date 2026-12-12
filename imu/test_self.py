"""No turntable or angle labels: simulate tilted, multi-axis handheld motions."""
import argparse
import csv
import math
from pathlib import Path
import random
import subprocess
from tempfile import TemporaryDirectory

GAINS = [1.042, .975, 1.017]
BIAS = [.013, -.016, .007]
HEADER = 'time,ax,ay,az,gx,gy,gz'


def unit(v):
    return [x/math.hypot(*v) for x in v]


def rotate(v, u, theta):
    # Rotate the initial vector by a cumulative angle using the quaternion
    # rotation matrix, independent of the C++ sample-by-sample propagation.
    a = math.cos(.5*theta)
    x, y, z = [-k*math.sin(.5*theta) for k in u]
    m = [[1-2*(y*y+z*z), 2*(x*y-z*a), 2*(x*z+y*a)],
         [2*(x*y+z*a), 1-2*(x*x+z*z), 2*(y*z-x*a)],
         [2*(x*z-y*a), 2*(y*z+x*a), 1-2*(x*x+y*y)]]
    return [sum(b*c for b, c in zip(row, v)) for row in m]


def simulate(path, seed, count=14, mode='multi', noise=True):
    rng = random.Random(seed)
    gravity = unit([.21, .35, .95]) if mode != 'yaw' else [0., 0., 1.]
    rows, truth = [], []

    def sample(a, w):
        def eps(s):
            return rng.gauss(0, s) if noise else 0
        measured = [gain*rate+bias+eps(.0007) for gain, rate, bias in zip(GAINS, w, BIAS)]
        rows.append([len(rows)*.01, *[9.807*k+eps(.014) for k in a], *measured])
        truth.append(w)

    for j in range(count):
        for _ in range(rng.randrange(180, 235)):
            sample(gravity, (0., 0., 0.))
        if j+1 == count:
            break
        axis = unit([rng.uniform(-1, 1) for _ in range(3)])
        if mode == 'single':
            axis = unit([.2, .8, -.4])
        elif mode == 'yaw':
            axis = [0., 0., 1.]
        angle = rng.uniform(.65, 2.5)*rng.choice([1, -1])
        n = rng.randrange(69, 175)
        for i in range(n):
            # Smooth variable speed. The measured acceleration includes
            # translational acceleration during the dynamic intervals.
            phase = math.pi*i/n
            partial = angle*(1-math.cos(phase))/2
            change = angle*(math.cos(phase)-math.cos(math.pi*(i+1)/n))/2
            direction = rotate(gravity, axis, partial)
            sample([k+.15*math.sin(phase) for k in direction], [x*change/.01 for x in axis])
        gravity = rotate(gravity, axis, angle)
    write(path, rows)
    return rows, truth


def write(path, rows):
    with path.open("w", newline="") as f:
        out = csv.writer(f, lineterminator='\n')
        out.writerow(HEADER.split(','))
        out.writerows(rows)


def verify(exe, folder):
    def invoke(*args, reject=False):
        p = subprocess.run([exe, *args], cwd=folder, capture_output=True, text=True)
        if p.returncode != int(reject):
            raise AssertionError((args, p.stderr, p.stdout))
        return list(csv.DictReader(p.stdout.splitlines()))

    for noise in [False, True]:
        train, _ = simulate(folder/'train.csv', 51, noise=noise)
        test, truth = simulate(folder/'test.csv', 289, 10, noise=noise)
        report = invoke('self', 'train.csv', 'test.csv', 'gyro.csv')
        print('noisy' if noise else 'ideal', report)
        assert [r['split'] for r in report] == ['train', 'test']
        for row in report:
            assert float(row['corrected_rmse_deg']) < .08
            assert float(row['corrected_rmse_deg']) < .1*float(row['bias_only_rmse_deg'])
        lines = (folder/'gyro.csv').read_text().splitlines()
        for k, row in enumerate(csv.DictReader(lines[2:])):
            if k >= 3:
                assert abs(float(row['bias'])-BIAS[k-3]) < .00012
                assert abs(float(row['k'+'xyz'[k-3]])-GAINS[k-3]) < .001
        invoke('apply', 'gyro.csv', 'test.csv', 'corrected.csv')
        with (folder/'corrected.csv').open() as f:
            output = list(csv.reader(f))[1:]
        assert len(output) == len(test)
        for i, row in enumerate(output):
            assert list(map(float, row[:4])) == test[i][:4]
            assert math.dist(list(map(float, row[4:])), truth[i]) < .007
    original = (folder/'gyro.csv').read_bytes()
    simulate(folder/'other.csv', 123, 9)
    invoke('self', 'train.csv', 'other.csv', 'copy.csv')
    assert (folder/'copy.csv').read_bytes() == original
    invoke('self', 'train.csv', 'train.csv', 'bad.csv', reject=True)
    invoke('self', 'train.csv', 'test.csv', 'test.csv', reject=True)
    for mode in ('single', 'yaw'):
        simulate(folder/'bad_input.csv', 15, mode=mode)
        invoke('self', 'bad_input.csv', 'test.csv', 'bad.csv', reject=True)
    bad_acc = [[r[0], *[a*1.08 for a in r[1:4]], *r[4:]] for r in train]
    for rows in (train[:320], train[:800]+train[850:], bad_acc, test):
        write(folder/'bad_input.csv', rows)
        invoke('self', 'bad_input.csv', 'test.csv', 'bad.csv', reject=True)
    print('Unlabeled gyro calibration, held-out application, invalid excitation and missing samples passed')


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('exe', type=Path)
    parser.add_argument('--save', type=Path)
    args = parser.parse_args()
    with TemporaryDirectory() as temp:
        folder = args.save or Path(temp)
        folder.mkdir(parents=True, exist_ok=True)
        verify(args.exe.resolve(), folder.resolve())
