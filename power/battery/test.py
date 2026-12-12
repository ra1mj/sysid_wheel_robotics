"""Offline battery identification and negative controls. Python standard library."""
import argparse
import csv
import io
import math
from pathlib import Path
import random
import subprocess
import tempfile

parser = argparse.ArgumentParser()
parser.add_argument("exe", type=Path)
parser.add_argument("--save", type=Path)
args = parser.parse_args()
exe = args.exe.resolve()
tmp = tempfile.TemporaryDirectory()
base = args.save or Path(tmp.name)
base.mkdir(parents=True, exist_ok=True)
truth = dict(ocv=44.2, ocv_soc=9., ocv_temp=.007, r0=.062, r0_soc=-.013,
             r0_temp=-.0008, rp=.017, tau=7.8)


def call(*cmd, reject=False):
    proc = subprocess.run([exe, *cmd], cwd=base, text=True, capture_output=True)
    if proc.returncode != int(reject):
        raise AssertionError((cmd, proc.returncode, proc.stderr))
    return list(csv.DictReader(io.StringIO(proc.stdout))), proc.stderr


def make(name, temp, seed, noise=0., thermal=True, rc=True):
    rng = random.Random(seed)
    rows = []
    total = vp = 0.
    soc = .91
    for k in range(1800):
        if k % 29 == 0:
            current = rng.uniform(-12., 27.)
        if k % 103 < 15:
            i = 0.
        else:
            i = current + 2. * math.sin(.3*k)
        dt = rng.uniform(.2, .5)
        t = temp + (2.*math.sin(k/217.) if thermal else 0.)
        e = 44.2 + 9.*(soc-.5) + .007*(t-25.)
        r = .062 - .013*(soc-.5) - .0008*(t-25.)
        v = e-i*r-vp + rng.gauss(0., noise)
        rows.append((total, soc, t, i, v))
        if rc:
            # Hold the current constant until the next timestamp.
            decay = math.exp(-dt / 7.8)
            vp = vp * decay + .017 * i * (1 - decay)
        soc -= i * dt / (3600*6.)
        total += dt
    write(name, rows)
    return rows


def write(name, rows, header="time,soc,temperature,current,voltage"):
    with (base / name).open("w", newline="") as f:
        f.write(header + "\n")
        csv.writer(f).writerows(rows)


def verify_model(name):
    with (base / name).open() as f:
        model = next(csv.DictReader(f))
    for key, expected in truth.items():
        delta = abs(float(model[key])/expected - 1)
        if delta > 1e-5:
            raise AssertionError((key, model[key], expected))


cold = make("cold.csv", 5., 1)
make("hot.csv", 48., 2)
held = make("held.csv", 35., 3)
fits, _ = call("fit", "cold.csv", "held.csv", "profile.csv", "--train", "hot.csv", "--rc")
verify_model("profile.csv")
test = fits[-1]
assert test["split"] == "test" and float(test["voltage_rmse_V"]) < 1e-6
write("inputs.csv", [row[:4] for row in held], "time,soc,temperature,current")
prediction, _ = call("predict", "profile.csv", "inputs.csv")
assert len(prediction) == len(held)
for ref, row in zip(held, prediction):
    assert abs(float(row["voltage_pred"]) - ref[4]) < 1e-6
    assert abs(float(row["power_pred"]) - ref[3]*ref[4]) < 1e-5
    assert float(row["series_heat_W"]) >= 0.
# Signed integration of measured pack power and regenerative braking.
net = sum((nxt[0]-now[0])*now[3]*now[4]/3600 for now, nxt in zip(held, held[1:]))
assert abs(net - float(test["measured_net_Wh"])) < 1e-7
discharged, returned = map(float, (test["discharged_Wh"], test["returned_Wh"]))
assert returned > 0 and abs(net - (discharged-returned)) < 1e-6
print("thermal 1-RC exact recovery and energy checks", test["voltage_rmse_V"])

# Voltage is scored only. Changing every held-out voltage cannot alter a fit.
write("perturbed.csv", [(*row[:4], 2.*row[4]) for row in held])
call("fit", "cold.csv", "perturbed.csv", "same.csv", "--train", "hot.csv", "--rc")
assert (base / "profile.csv").read_bytes() == (base / "same.csv").read_bytes()

make("cool_noise.csv", 3., 4, noise=.007)
make("hot_noise.csv", 54., 5, noise=.007)
for temperature, name in [(11., "light_cold"), (44., "heavy_hot")]:
    make(name+".csv", temperature, 6 if temperature < 25 else 7, noise=.007)
    rmse = []
    for flags in [("--isothermal",), ("--rc", "--isothermal"), ("--rc",)]:
        result, _ = call("fit", "cool_noise.csv", name+".csv", "noisy.csv",
                         "--train", "hot_noise.csv", *flags)
        rmse.append(float(result[-1]["voltage_rmse_V"]))
    print(name, "isothermal R, isothermal RC, thermal RC volts", rmse)
    assert rmse[2] < .012 and rmse[2] < .2 * min(rmse[:2])

make("steady.csv", 25., 12, thermal=False, rc=False)
call("fit", "steady.csv", "held.csv", "invalid.csv", reject=True)
fits, _ = call("fit", "steady.csv", "held.csv", "steady_model.csv", "--isothermal")
assert float(fits[0]["voltage_rmse_V"]) < 1e-8
call("fit", "steady.csv", "held.csv", "steady_model.csv", "--isothermal", "--fixed-resistance")
call("fit", "cold.csv", "cold.csv", "invalid.csv", reject=True)
call("fit", "cold.csv", "held.csv", "held.csv", reject=True)
call("fit", "cold.csv", "held.csv", "invalid.csv", "--rc", "--tau-min", "1000", reject=True)
write("same.csv", [(i, .5, 22, 4, 39) for i in range(40)])
call("fit", "same.csv", "held.csv", "invalid.csv", "--rc", reject=True)
for bad in [(0, .5, 22, 1, 20), (1, 1.1, 25, 1, 20), (1, .5, 23, math.nan, 20)]:
    write("bad.csv", [cold[0], bad])
    call("predict", "profile.csv", "bad.csv", reject=True)
write("extra.csv", [(0, .5, 58, 1, 20)])
_, warning = call("predict", "profile.csv", "extra.csv")
assert "extrapolates" in warning
header, line = (base / "profile.csv").read_text().splitlines()
for k, value in [(0, "-400"), (3, "-1"), (6, "-1"), (7, "0"), (8, "-0.01"), (10, "NaN")]:
    parts = line.split(",")
    parts[k] = value
    (base / "invalid.csv").write_text(header+"\n"+",".join(parts)+"\n")
    call("predict", "invalid.csv", "held.csv", reject=True)
print("thermal rank, invalid telemetry, extrapolation and train/test controls passed")

# Independent thermal model, alternating duty/rest periods and changing ambient.
heat_header = "time,soc,temperature,current,ambient"


def make_heat(name, seed, ambient0, noise):
    rng = random.Random(seed)
    time, temp, soc, vp = 0., ambient0 + 1., .89, 0.
    rows = []
    for k in range(2400):
        ambient = ambient0 + 1.1 * math.sin(k/450.)
        i = rng.uniform(-12., 27.) if (k+seed*25) % 350 < 190 else 0.
        rows.append((time, soc, temp + rng.gauss(0., noise), i, ambient))
        dt = rng.uniform(.25, .55)
        ohms = .062 - .013 * (soc - .5) - .0008 * (temp - 25.)
        watts = i*i*ohms + vp*vp/.017
        steady = ambient + watts/1.6
        temp = steady + (temp-steady) * math.exp(-dt*1.6/285.)
        decay = math.exp(-dt / 7.8)
        vp = vp*decay + .017*i*(1-decay)
        soc -= i*dt/21600.
        time += dt
    write(name, rows, heat_header)
    return rows


make_heat("heat_train.csv", 8, 15., .012)
heat_test = make_heat("heat_test.csv", 10, 34., .012)
scores, _ = call("thermal", "profile.csv", "heat_train.csv", "heat_test.csv")
result = scores[-1]
print("thermal capacity, cooling and test RMSE", result)
assert abs(float(result["capacity_J_K"]) - 285.) < 1.
assert abs(float(result["cooling_W_K"]) - 1.6) < .005
assert float(result["thermal_rmse_C"]) < .016 < float(result["initial_hold_rmse_C"])
perturbed = [(t, s, temp + (8 if t else 0), i, ambient) for t, s, temp, i, ambient in heat_test]
write("wrong_temperature.csv", perturbed, heat_header)
wrong, _ = call("thermal", "profile.csv", "heat_train.csv", "wrong_temperature.csv")
assert abs(float(wrong[1]["thermal_rmse_C"]) - 8.) < .02
assert wrong[0] == scores[0]
write("flat.csv", [(k, .5, 22, 0, 22) for k in range(400)], heat_header)
call("thermal", "profile.csv", "flat.csv", "heat_test.csv", reject=True)
call("thermal", "profile.csv", "heat_train.csv", "heat_train.csv", reject=True)
