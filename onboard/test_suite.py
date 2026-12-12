"""Synchronized differential-drive example and missing-sensor ablations."""

import argparse
import csv
import math
from pathlib import Path
import random
import subprocess
import sys
import tempfile


def synth(root, name, seconds, phase):
    rng = random.Random(seconds)
    dt = 0.01
    state = [(0.0, 0.0), (0.0, 0.0)]
    commands = [[0.0, 0.0]] * 4
    gyro = [0.0] * 3
    rows = []
    ref_wh = 0.0
    for i in range(100 * seconds + 1):
        t = i * dt
        control = [
            0.65 * math.sin((1.34 + j * 0.19) * t + phase)
            + 0.27 * math.cos((4.7 - j * 0.4) * t)
            + 0.12 * math.sin(0.77 * t)
            for j in range(2)
        ]
        if t < 0.3:
            control = [0.0, 0.0]
        commands.append(control)
        row = [t]
        yaw = 0.0
        power = 14.0
        for j, key in enumerate(("left", "right")):
            q, v = state[j]
            u = commands[i][j]
            command = (11 - j) * math.copysign(max(0.0, abs(u) - 0.04), u)
            tau = 0.16 + 0.02 * j
            end = command + (v - command) * math.exp(-dt / tau)
            dist = command * dt + tau * (v - end)
            temp = 34 + 12 * math.sin(t * 0.1 + j * 0.4 + phase)
            dv = (command - v) / tau
            amp = (
                0.043 * dv
                + (0.33 - 0.003 * (temp - 34)) * v
                + (0.5 + 0.005 * (temp - 34)) * math.tanh(3 * v)
                + 0.02
            )
            tick = math.tau / 8192
            row.extend(
                [
                    control[j],
                    round(q / tick) * tick,
                    amp + rng.gauss(0, 0.009),
                    temp if i % 20 == 0 else "?",
                ]
            )
            yaw += dist / dt * [-0.19, 0.2][j]
            power += 0.3 * amp * v + (0.53 + 0.002 * (temp - 25)) * amp**2
            state[j] = (q + dist, end)
        gyro.append(yaw)
        # Report the delayed angular velocity for the preceding interval.
        row.extend(
            [
                0.009 + gyro[max(0, i - 1)] + rng.gauss(0, 0.002),
                round(ref_wh, 5) if i % 100 == 0 else "?",
            ]
        )
        rows.append(row)
        ref_wh += dt * power / 3600
    header = [
        "time",
        "u:left",
        "q:left",
        "iq:left",
        "temp:left",
        "u:right",
        "q:right",
        "iq:right",
        "temp:right",
        "gz",
        "wh",
    ]
    for suffix, subset in [
        ("", list(range(len(header)))),
        ("_no_bms", list(range(10))),
        ("_minimal", [0, 1, 2, 5, 6]),
    ]:
        with (root / (name + suffix + ".csv")).open("w", newline="") as f:
            out = csv.writer(f, lineterminator="\n")
            out.writerow([header[j] for j in subset])
            out.writerows([[row[j] for j in subset] for row in rows])


def check(root, bin_dir):
    synth(root, "train", 90, 0.5)
    synth(root, "test", 60, 1.3)
    for suffix in ("", "_no_bms", "_minimal"):
        dest = root / ("run" + suffix)
        cmd = [
            sys.executable,
            Path(__file__).with_name("run.py"),
            root / ("train" + suffix + ".csv"),
            root / ("test" + suffix + ".csv"),
            "--bin",
            bin_dir,
            "--out",
            dest,
            "--energy-window",
            "2",
        ]
        result = subprocess.run(cmd, text=True, capture_output=True)
        if result.returncode:
            raise RuntimeError(result.stderr + result.stdout)
        if not suffix:
            print(result.stdout)
        files = {f.name for f in dest.iterdir()}
        assert ("energy.csv" in files) == (suffix == "")
        assert ("load.csv" in files) == (suffix != "_minimal")

        def read(file):
            with (dest / file).open() as inp:
                return list(csv.DictReader(inp))

        for row in read("speed_response.csv"):
            assert abs(float(row["delay_s"]) - 0.04) < 0.003
            assert float(row["test_rmse"]) < 0.2 * float(row["baseline_rmse"])
        if suffix != "_minimal":
            for row in read("load.csv"):
                assert row["physical"] == "1" and row["selection"] == "thermal"
                assert float(row["test_rmse_A"]) < 0.4 * float(row["fixed_test_rmse_A"])
            assert read("yaw.csv")[1]["track_m"] == ""
            assert float(read("yaw.csv")[1]["rate_rmse_rad_s"]) < 0.008
        if not suffix:
            scores = read("energy.csv")[1]
            assert float(scores["window_rmse_W"]) < 0.2 * float(
                scores["baseline_window_rmse_W"]
            )
        else:
            # BMS removal must not change command/encoder calibration.
            other = root / "run" / "speed_response_model.csv"
            assert (
                dest / "speed_response_model.csv"
            ).read_bytes() == other.read_bytes()


    # Same synthetic motion in vendor-specific units. No fabricated pack/Iq telemetry.
    for vendor, header, task, unit in [
        ("unitree","q,tau_est,temperature","torque_proxy","Nm"),
        ("odrive","Pos_Estimate:L,Iq_Measured:L,FET_Temperature:L","load","A"),
        ("xm430","Present_Position:L,Present_Current:L,Present_Temperature:L","motor_current","A"),
    ]:
        files = [root / f"{vendor}_{n}.csv" for n in ("train","test")]
        for source, dest in zip(("train","test"),files):
            with (root/f"{source}.csv").open() as inp, dest.open("w") as out:
                out.write("time,"+header+"\n")
                for row in csv.DictReader(inp):
                    q, iq = float(row["q:left"]), float(row["iq:left"])
                    if vendor=="xm430":
                        q,iq=round(q*4096/math.tau),round(iq/.00269)
                    elif vendor=="odrive":
                        q/=math.tau
                    out.write(f"{row['time']},{q},{iq},{row['temp:left']}\n")
        target=root/vendor
        subprocess.run([sys.executable,Path(__file__).with_name("run.py"),*files,"--source",vendor,"--bin",bin_dir,"--out",target],check=True,capture_output=True)
        assert not (target/"energy.csv").exists() and not (target/"current_response.csv").exists()
        if vendor!="odrive":
            assert not (target/"load.csv").exists()
        with (target/(task+".csv")).open() as f:
            row=next(csv.DictReader(f))
            assert abs(float(row["J_proxy" if unit=="Nm" else "J_over_K"])-.043)<.005
            assert float(row["test_rmse_"+unit])<.06

if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("bin", type=Path)
    p.add_argument("--save", type=Path)
    args = p.parse_args()
    with tempfile.TemporaryDirectory() as tmp:
        directory = args.save or Path(tmp)
        directory.mkdir(exist_ok=True, parents=True)
        check(directory.resolve(), args.bin.resolve())
