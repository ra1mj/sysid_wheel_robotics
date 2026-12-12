"""Synthetic motor dynamometer logs, RK4 reference independent of C++ propagation."""
import argparse
import csv
import math
from pathlib import Path
import random
import subprocess
import tempfile


HEADER = "time,current,omega,voltage,temperature,ambient,torque".split(",")
TRUTH = dict(r25=.18, alpha=.0039, k25=.09, beta=-.0011, capacity=45., cooling=1.4)


def generate(split, noisy=True):
    test = split == "test"
    cold = split == "cold"
    rng = random.Random(231 if test else 1247)
    t = 0.
    temp = 52. if test else 17.
    rows = []

    def resistance(x):
        return .18 * (1 + .0039 * (x - 25))

    for i in range(1700 if test else 700 if cold else 2700):
        dt = rng.uniform(.07, .16)
        phase = 1.3 if test else 0.
        ambient = (29 if test else 18) + .8 * math.sin(.06 * t)
        freq = .48 if test else .62
        current = (19 if test else 22) * math.sin(t * freq) + 3 * math.cos(t * 1.34)
        if cold:
            current *= .35
        if 39 < t % (77 if test else 104) < 72:
            current *= .12
        omega = 96 * math.sin(t * .316 + phase) + 32 * math.cos(t * .72)
        k = .09 * (1 - .0011 * (temp - 25))
        v = current * resistance(temp) + k * omega
        torque = k * current
        noise = rng.gauss if noisy else lambda *args: 0.
        rows.append([t, current, omega, v + noise(0, .012),
                     temp + (noise(0, .025) if i else 0), ambient,
                     torque + noise(0, .002)])

        # Charge heating and cooling are integrated with four RK stages.
        def rate(x):
            return (current**2 * resistance(x) - 1.4 * (x - ambient)) / 45

        a = rate(temp)
        b = rate(temp + dt * a / 2)
        c = rate(temp + dt * b / 2)
        d = rate(temp + dt * c)
        temp += dt / 6 * (a + 2*b + 2*c + d)
        t += dt
    return rows


def write(path, rows, torque=True):
    with path.open("w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(HEADER if torque else HEADER[:-1])
        for row in rows:
            writer.writerow(row if torque else row[:-1])


def profile(path):
    with path.open() as f:
        row, = csv.DictReader(f)
    return {k: float(v) for k, v in row.items()}


def check(exe, root):
    def invoke(*args, reject=False):
        result = subprocess.run([exe, *args], cwd=root, text=True, capture_output=True)
        if result.returncode != int(reject):
            raise AssertionError((args, result.returncode, result.stderr))
        return result

    def verify(train, test, torque=True, tol=.02):
        write(root/'train.csv', train, torque)
        write(root/'test.csv', test, torque)
        r = invoke('--fixed-profile', 'fixed.csv', 'train.csv', 'test.csv', 'motor.csv')
        fit, fixed = profile(root/'motor.csv'), profile(root/'fixed.csv')
        assert fixed['alpha'] == fixed['beta'] == 0
        for key, truth in TRUTH.items():
            assert abs(fit[key]/truth - 1) < tol, (key, fit[key], truth)
        metrics = list(csv.DictReader(r.stdout.splitlines()))
        assert len(metrics) == 4
        const, dynamic = metrics[2:]
        assert const['model'] == 'fixed' and dynamic['model'] == 'thermal'
        for row in metrics:
            assert math.isclose(float(row['predicted_Wh']),
                                float(row['copper_Wh']) + float(row['electromagnetic_Wh']),
                                rel_tol=1e-10, abs_tol=1e-12)
        for metric in ('voltage_rmse_V', 'temperature_rmse_C', 'power_rmse_W',
                       *(['torque_rmse_Nm'] if torque else [])):
            assert float(dynamic[metric]) < .5 * float(const[metric]), (metric, dynamic, const)
        if not torque:
            assert dynamic['torque_rmse_Nm'] == ''
        # Integrate signed measured work independently; generating intervals matter.
        work = sum(r[1]*r[3]*(s[0]-r[0])/3600 for r, s in zip(test, test[1:]))
        assert math.isclose(work, float(dynamic['measured_Wh']), abs_tol=1e-11)
        assert any(row[1]*row[3] < -1 for row in test)
        return fit, r.stdout

    verify(generate('train', noisy=False), generate('test', noisy=False),
           torque=False, tol=1e-7)
    train, test = generate('train'), generate('test')
    _, light = verify(train, generate('cold'))
    fit, hot = verify(train, test)
    print("Light load, cold start:\n" + light)
    print("High load, warm start:\n" + hot)
    print("Fitted profile:", fit)
    (root/'metrics.csv').write_text(hot)
    (root/'cold_metrics.csv').write_text(light)
    write(root/'cold.csv', generate('cold'))

    # A held-out temperature corruption must affect its own metric only.
    with tempfile.TemporaryDirectory() as tmp:
        bad = Path(tmp)/'bad.csv'
        out = Path(tmp)/'out.csv'
        def corrupt(rows, j, value):
            copy = [row.copy() for row in rows]
            for k, row in enumerate(copy):
                row[j] = value(k, row)
            return copy
        changed = corrupt(test, 4, lambda k, x: x[4] + (25 if k else 0))
        write(bad, changed)
        result = invoke('train.csv', bad, out)
        assert profile(out) == fit
        assert 'outside training' in result.stderr
        a = list(csv.DictReader(result.stdout.splitlines()))[-1]
        b = list(csv.DictReader(hot.splitlines()))[-1]
        assert float(a['temperature_rmse_C']) > 20
        for key in ['voltage_rmse_V','torque_rmse_Nm','power_rmse_W','predicted_Wh']:
            assert a[key] == b[key], key
        for rows in (
            corrupt(train, 4, lambda k, x: 30.),
            corrupt(train, 0, lambda k, x: 0.),
            corrupt(train, 3, lambda k, x: float("nan")),
            corrupt(train, 1, lambda k, x: 0.),
            corrupt(train, 1, lambda k, x: x[2] * .003),
            corrupt(train, 3, lambda k, x: -x[3]),
            corrupt(train, 5, lambda k, x: -300),
        ):
            write(bad, rows, torque=False)
            invoke(bad, 'test.csv', out, reject=True)
        invoke('train.csv', 'train.csv', out, reject=True)
        invoke('train.csv', 'test.csv', 'train.csv', reject=True)
        invoke('--fixed-profile', out, 'train.csv', 'test.csv', out, reject=True)
    print("Motor model tests passed")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("exe", type=Path)
    parser.add_argument("--save", type=Path, help="directory to write synthetic logs and results")
    args = parser.parse_args()
    if args.save:
        args.save.mkdir(exist_ok=True, parents=True)
        check(args.exe.resolve(), args.save)
    else:
        with tempfile.TemporaryDirectory() as tmp:
            check(args.exe.resolve(), Path(tmp))
