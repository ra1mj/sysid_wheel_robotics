"""Replay independent work shifts, a change in gain, and a regression."""

import argparse
import csv
import json
import math
import subprocess
import sys
import tempfile
from pathlib import Path

from daily_models import compare, samples
from run import read
from test_suite import synth


def shift(path, day, gain, bias):
    """No pack, reference pose, torque or extra sensors."""
    dt = 0.01
    q = v = 0.0
    commands = [0.0] * 4
    with path.open("w", newline="") as f:
        out = csv.writer(f, lineterminator="\n")
        out.writerow(["time", "q:left", "u:left", "q:right", "gz"])
        for i in range(2001):
            t = i * dt
            cmd = 0.0 if t < 2 or t >= 16 else 0.72 * math.sin(t * 1.52 + day) + 0.21 * math.cos(4.31 * t)
            commands.append(cmd)
            out.writerow([t, round(q, 5), cmd, 0.0, bias + 0.0002 * math.sin(t * 11 + day) + 0.2 * v])
            target = gain * math.copysign(max(0.0, abs(commands[i]) - 0.04), commands[i])
            end = target + (v - target) * math.exp(-dt / 0.16)
            q += target * dt + 0.16 * (v - end)
            v = end


def pack(day):
    # Training spans both idle and heavier loads, followed by separate work shifts.
    log = {key: [] for key in ("time", "q:wheel", "iq:wheel", "v:wheel", "wh")}
    wh = q = 0.0
    for i in range(7501):
        t = i * 0.01
        scale = 1 if day or t >= 30 else (0 if t < 5 else 2)
        v = scale * (
            7 * math.sin(t * 1.7 + 0.3 * day) + 6 * math.cos(0.68 * t + day) + 6 * math.sin(0.25 * t)
        )
        iq = scale * (4 * math.sin(t * 0.8 + day) + 3 * math.cos(0.51 * t) + 0.5 * v)
        for key, val in zip(log, [t, q, iq, v, wh if i % 100 == 0 else "?"]):
            log[key].append(val)
        wh += 0.01 * (13 + 0.33 * iq**2 + 0.25 * iq * v) / 3600
        q += 0.01 * v
    return next(data for key, data, _ in samples(log) if key == "energy:pack")


def check(root, bin_dir):
    def run(*args, robot="demo", ok=True, binaries=bin_dir):
        command = [
            sys.executable,
            Path(__file__).with_name("daily.py"),
            "--robot",
            robot,
            "--store",
            root / "registry",
            "--bin",
            binaries,
            *args,
        ]
        p = subprocess.run(command, text=True, capture_output=True, check=False)
        assert (p.returncode == 0) == ok, (command, p.stdout, p.stderr)
        return [json.loads(line) for line in p.stdout.splitlines()]

    inbox = root / "inbox"
    inbox.mkdir()
    days = [inbox / f"{i}.csv" for i in range(1, 5)]
    for i, path in enumerate(days):
        shift(path, i, 11 if i < 2 else 8, 0.009 if i < 2 else 0.015)
    (inbox / "unfinished.csv.part").write_text("time,invalid")
    first = run("ingest", days[0])[0]
    assert first["version"] == 0 and first["decisions"]["speed:left"]["action"] == "waiting"
    assert run("ingest", days[0])[0]["duplicate"]
    # A failed executable launch must not consume the file or corrupt pending evidence.
    run("ingest", days[1], ok=False, binaries=root / "absent")
    logs = run("watch", inbox, "--once")
    assert len(logs) == 3 and run("watch", inbox, "--once") == []
    old = logs[0]["decisions"]
    new = logs[-1]["decisions"]
    assert set(old) == {"speed:left", "gyro:gz"}, old
    for key in old:
        assert old[key]["action"] == "accepted", old
        assert new[key]["action"] == "accepted" and new[key]["rmse"] < 0.05 * new[key]["incumbent"], new
    assert all(d["action"] == "held" for d in logs[1]["decisions"].values())
    assert [r["version"] for r in logs] == [1, 1, 2]
    state = run("status")[0]
    assert run("status", robot="second")[0]["version"] == 0
    assert len(state["models"]) == 2
    run("export", root / "latest")
    with (root / "latest/speed-left.csv").open() as stream:
        assert abs(float(next(csv.DictReader(stream))["gain"]) - 8) < 0.01
    run("export", root / "latest", ok=False)
    run("rollback", "9999", ok=False)
    assert run("status")[0] == state
    # Replay with a new clock, numeric formatting and an unrelated field.
    copy = root / "same.csv"
    with days[0].open() as inp, copy.open("w") as f:
        f.write(next(inp).strip() + ",extra\n")
        for row in inp:
            t, values = row.strip().split(",", 1)
            fields = values.split(",")
            if float(fields[1]) == 0.0:
                fields[1] = "-0.0"
            f.write(f"{1700000000 + float(t)},{','.join(fields)},42\n")
    assert run("ingest", copy)[0]["decisions"]["speed:left"]["action"] == "duplicate"
    assert run("status")[0] == state
    first_version = logs[0]["version"]
    run("export", root / "original", "--version", str(first_version))
    run("rollback", str(first_version))
    restored = run("status")[0]
    assert restored["version"] > state["version"] and restored["pending"] == []
    run("export", root / "restored")
    for file in (root / "original").glob("*.csv"):
        assert file.read_bytes() == (root / "restored" / file.name).read_bytes()
    assert any(r.get("reason", "").startswith("rollback") for r in run("history"))
    run("status", robot="../bad", ok=False)
    quiet = root / "idle.csv"
    quiet.write_text("time,u:left,q:left\n" + "".join(f"{i / 100},0,0\n" for i in range(600)))
    assert run("ingest", quiet)[0]["decisions"]["log"]["action"] == "skipped"
    assert run("status")[0] == restored
    # Temperature and pack data are entirely optional. Reject extrapolation.
    synth(root, "train", 90, 0.5)
    synth(root, "test", 60, 1.3)
    result = run("ingest", root / "train.csv", root / "test.csv", robot="thermal")[-1]
    assert result["decisions"]["iq:left"]["action"] == "accepted", result
    assert result["decisions"]["energy:pack"]["action"] == "held"
    second = run("ingest", root / "test_minimal.csv", robot="thermal")[0]
    assert all(r["action"] == "duplicate" for r in second["decisions"].values())
    energy, score, *_ = compare("energy:pack", pack(0), pack(2), None, bin_dir)
    assert score < 1e-8
    _, score, _, old, _ = compare("energy:pack", pack(0), pack(3), energy, bin_dir)
    assert score == old
    # Current response needs no position or pack sensor. Distinct case must survive export.
    current = []
    for day in (1, 2):
        path = root / f"iq{day}.csv"
        current.append(path)
        with path.open("w") as out:
            out.write("time,iq_cmd:X,iq:X,iq_cmd:x,iq:x\n")
            y = 0.0
            for i in range(901):
                u = math.sin(i * 0.05 + day) + 0.25 * math.sin(i * 0.099)
                out.write(f"{i * 0.01},{u},{y},{u},{y}\n")
                y += 0.16 * (0.94 * u - y)
    current_result = run("ingest", *current, robot="drive")[-1]
    assert set(current_result["decisions"]) == {"current:X", "current:x"}
    run("export", root / "drive", robot="drive")
    assert len(list((root / "drive").glob("*.csv"))) == 2
    # Select a clean rest-start segment after a clock gap, reject a broken input.
    log = read(days[0])
    log["time"] = [t + int(t > 0.8) for t in log["time"]]
    clip = next(meta for key, _, meta in samples(log) if key == "speed:left")
    assert clip["start"] >= 1.8
    broken = root / "broken.csv"
    broken.write_text("time,q:left\n0,0\n1,nan\n2,0\n")
    run("ingest", broken, ok=False)
    assert run("status")[0] == restored
    for line in [first, *logs]:
        print(
            "v",
            line["version"],
            line["file"],
            [(k, r["action"], r.get("incumbent"), r.get("rmse")) for k, r in line["decisions"].items()],
        )


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("bin", type=Path)
    p.add_argument("--save", type=Path)
    args = p.parse_args()
    with tempfile.TemporaryDirectory() as tmp:
        if args.save:
            args.save.mkdir(parents=True)
        check(args.save or Path(tmp), args.bin.resolve())
