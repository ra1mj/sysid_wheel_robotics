"""Recover J/K, b/K, Fc/K and local slopes without any torque label."""

import argparse
import csv
import math
from pathlib import Path
import random
import subprocess
from tempfile import TemporaryDirectory

parser = argparse.ArgumentParser()
parser.add_argument("exe", type=Path)
parser.add_argument("--save", type=Path)
args = parser.parse_args()
exe = args.exe.resolve()
rng = random.Random(92)
base = [0.082, 0.31, 0.52, 0.067]
slope = [0.0004, -0.003, 0.004, 0.0025]


def write(path, phase, hot=True, fixed=False, reverse=True):
    with path.open("w", newline="") as stream:
        w = csv.writer(stream, lineterminator="\n")
        w.writerow(["time", "q:L", "iq:L"] + (["temp:L"] if hot else []))
        for i in range(12001):
            t = i / 100
            temp = 30 if fixed else 35 + 15 * math.sin(t * 0.065 + phase)
            omega = 1.6 + phase * 0.1
            q = 2.4 * math.sin(t * omega) + 1.3 * math.cos(3.1 * t + phase)
            v = 2.4 * omega * math.cos(t * omega) - 1.3 * 3.1 * math.sin(
                3.1 * t + phase
            )
            a = -2.4 * omega**2 * math.sin(t * omega) - 1.3 * 3.1**2 * math.cos(
                3.1 * t + phase
            )
            if not reverse:
                q += t * 15
                v += 15
            x = [a, v, math.copysign(1.0, v), 1.0]
            iq = sum(xi * (bi + di * (temp - 35)) for xi, bi, di in zip(x, base, slope))
            iq += rng.gauss(0, 0.01)
            if i % 379 == 0:
                iq += 0.45
            tick = 2 * math.pi / 8192
            w.writerow([t, round(q / tick) * tick, iq] + ([temp] if hot else []))


def check(root):
    model = root / "model.csv"

    def evaluate(*options, reject=False):
        p = subprocess.run(
            [exe, "--evaluate", "model.csv", "test.csv", *options],
            cwd=root,
            text=True,
            capture_output=True,
        )
        if reject:
            assert p.returncode == 1 and not p.stdout, p
            return
        assert not p.returncode, p.stderr
        return list(csv.DictReader(p.stdout.splitlines()))[0]

    def run(reject=False):
        p = subprocess.run(
            [exe, "train.csv", "test.csv"], cwd=root, text=True, capture_output=True
        )
        if reject:
            assert p.returncode == 1, p
            return
        if p.returncode:
            raise RuntimeError(p.stderr)
        print(p.stdout.strip().splitlines()[1])
        row = list(csv.DictReader(p.stdout.splitlines()))[0]
        model.write_text(p.stdout)
        replay = evaluate()
        fields = ["axis", "test_windows", "test_rmse_A", "out_of_range"]
        assert replay == {key: row[key] for key in fields}
        return row

    tr, te = root / "train.csv", root / "test.csv"
    write(tr, 0.02, reverse=False)
    write(te, 1.6)
    run(True)
    write(tr, 0.02, hot=False)
    row = run()
    assert row["selection"] == "no_temp" and row["physical"] == "1"
    write(tr, 0.02, fixed=True)
    assert run()["selection"] == "limited_span"
    write(tr, 0.02)
    signed = tr.read_text()
    body = signed.splitlines()
    values = [s.split(",") for s in body[1:]]
    for cols in values:
        cols[2] = str(abs(float(cols[2])))
    tr.write_text(body[0] + "\n" + "\n".join(",".join(row) for row in values) + "\n")
    run(True)
    tr.write_text(signed)
    row = run()
    assert row["selection"] == "thermal"
    assert float(row["fixed_test_rmse_A"]) < float(row["baseline_rmse_A"])
    assert float(row["test_rmse_A"]) < 0.25 * float(row["fixed_test_rmse_A"])
    names = ["J_over_K", "b_over_K", "Fc_over_K", "bias_A"]
    for k, truth, rate in zip(names, base, slope):
        assert abs(float(row[k]) - truth - rate * (float(row["ref_C"]) - 35)) < 0.007
    for k, rate in zip(
        ["dJ_over_K_dT", "db_over_K_dT", "dFc_over_K_dT", "dbias_dT"], slope
    ):
        assert abs(float(row[k]) - rate) < 0.0006
    saved, frozen = te.read_text(), model.read_text()
    write(te, 2.4)
    new_score = evaluate()
    changed = run()
    assert new_score["test_rmse_A"] == changed["test_rmse_A"] != row["test_rmse_A"]
    assert all(
        row[k] == changed[k]
        for k in row
        if not k.startswith("test_")
        and k not in ["out_of_range", "fixed_test_rmse_A", "baseline_rmse_A"]
    )
    model.write_text(frozen)
    lines = saved.splitlines()
    lines[1] = lines[1].rsplit(",", 1)[0] + ",80"
    te.write_text("\n".join(lines) + "\n")
    assert int(evaluate()["out_of_range"]) == int(row["out_of_range"]) + 1
    te.write_text(saved.replace("iq:L", "motor_A:L"))
    evaluate("--signal", "motor_A", reject=True)
    te.write_text(saved)
    evaluate("--window", "16", reject=True)
    for invalid in [
        frozen.replace(row["J_over_K"], "nan"),
        frozen.replace("L,thermal", "R,thermal"),
        frozen.replace("thermal,1,", "thermal,0,"),
        frozen + frozen.splitlines()[1] + "\n",
    ]:
        model.write_text(invalid)
        evaluate(reject=True)
    model.write_text(frozen)


with TemporaryDirectory() as tmp:
    output = args.save or Path(tmp)
    output.mkdir(parents=True, exist_ok=True)
    check(output)
