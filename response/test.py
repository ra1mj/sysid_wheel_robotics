"""Independent convolution tests for command-to-motion and command-to-current."""
import argparse
import csv
from io import StringIO
from math import cos, exp, isfinite, pi, sin, sqrt
from pathlib import Path
from random import Random
import subprocess
import tempfile


def write(path, rows):
    with path.open("w", newline="") as stream:
        csv.writer(stream, lineterminator="\n").writerows(rows)


def generate(path, specs, *, train, current=False, duty=False, ticks=512,
             noise=True, initial_speed=0.0):
    # Independent step superposition: integrate individual delayed exponentials,
    # without using the recursive filter or any optimizer code from C++.
    rng = Random(425 if train else 976)
    records = [["time", "joint", "command", "current" if current else "q"]]
    controls = [["time", "joint", "command"]]
    if duty:
        records[0].append("voltage")
        controls[0].append("voltage")
    histories = {j: [] for j in specs}
    exact = {j: [] for j in specs}
    t = command = 0
    dt = .005 if current else .01
    for i in range(730 if train else 530):
        if i > 0:
            t += dt*(1 + rng.uniform(-.04, .04))
        if i % (23 if train else 19) == 0:
            command = rng.choice([0., -.13, .7, .38, -.35, .92, -.98, .24, -.51])
        if i < 16:
            command = 0.
        v = (26 - 3*t/4 if train else 19.5 + 2*sin(4.5*t)) if duty else 1.
        for j, (delay, tau, dead, gain) in specs.items():
            history = histories[j]
            target = gain * (max(0., command*v - dead) + min(0., command*v + dead))
            if not history or history[-1][1] != target:
                history.append((t+delay, target))
            q = initial_speed*tau*(1-exp(-t/tau))
            y = initial_speed*exp(-t/tau)
            previous = 0.
            for event, after in history:
                z = t-event
                if z > 0:
                    response = (after-previous)*(1-exp(-z/tau))
                    y += response
                    q += (after-previous)*z - tau*response
                previous = after
            exact[j].append((q, y))
            value = y if current else q
            if noise:
                if current:
                    value += rng.gauss(0., .015) if i else 0
                    if train and i % 117 == 63:
                        value -= 1.7
                else:
                    tick_angle = 2*pi/ticks
                    value = round(q/tick_angle)*tick_angle
                    if train and i % 131 == 41:
                        value += 2*tick_angle
            fields = [t, j, command]
            tail = [v] if duty else []
            records.append(fields + [value] + tail)
            controls.append(fields + tail)
    write(path, records)
    if not train:
        write(path.parent/(path.stem+"_controls.csv"), controls)
    return exact


def check(root, exe):
    def run(*args, reject=False):
        p = subprocess.run([exe, *args], cwd=root, text=True, capture_output=True)
        if p.returncode != int(reject):
            raise AssertionError((args,p.returncode,p.stderr))
        return list(csv.DictReader(StringIO(p.stdout)))

    def verify(name, specs, window=5, **options):
        current, duty = options.get("current"), options.get("duty")
        args = (["--current"] if current else []) + (["--duty"] if duty else [])
        profile, out = name+".csv", name+"_report.csv"
        train, test = name+"_train.csv", name+"_test.csv"
        generate(root/train,specs,train=True,**options)
        truth = generate(root/test,specs,train=False,**options)
        speed_arg = ["--initial-speed",str(options.get("initial_speed",0.))]
        score_args = [*speed_arg, "--window", str(window)]
        args += score_args
        summary = run(*args,"--profile",profile,"--out",out,train,test)
        assert len(summary)==len(specs)
        assert run("--evaluate", profile, *score_args, test) == [
            {"joint": row["joint"], "test_rmse": row["test_rmse"]} for row in summary
        ]
        prediction = run("--predict",profile,*speed_arg,name+"_test_controls.csv")
        for row in summary:
            j = row["joint"]
            estimate = [float(row[k]) for k in ["delay_s","tau_s","deadzone","gain"]]
            print(name, j, "params", [round(x,6) for x in estimate],
                  "holdout RMSE",row["baseline_rmse"],"->",row["test_rmse"])
            limits = [.003,.004,.01,.06] if not current else [.0006,.001,.035,.003]
            for got,want,limit in zip(estimate,specs[j],limits):
                assert abs(got-want)<limit, (got,want,limit)
            assert float(row["test_rmse"]) < .2*float(row["baseline_rmse"])
            if not current:
                assert float(row["test_q_rmse"]) < .1*float(row["baseline_q_rmse"])
            else:
                assert not row["test_q_rmse"]
            pred = [p for p in prediction if p['joint']==j]
            assert len(pred)==len(truth[j])
            values = [float(p["current_A" if current else "speed_rad_s"]) for p in pred]
            rmse = sqrt(sum((y-v)**2 for y,(_,v) in zip(values,truth[j]))/len(values))
            print("blind instantaneous response RMSE",rmse)
            assert isfinite(rmse) and rmse < (.025 if not current else .01)
        with (root/out).open() as f:
            rows = list(csv.DictReader(f))
            assert len(rows)==(530-(1 if current else window))*len(specs)
            assert all(len(row)==8 for row in rows)

    verify("wheel", {"left":(.032,.127,.078,13.3),"right":(.0155,.093,.052,-9.7)})
    verify("driver", {"axis":(.0084,.028,1.65,.41)},current=True,duty=True)
    verify("nonzero", {"axis":(.025,.158,.095,6.5)},window=7,initial_speed=1.6,noise=False)
    # A driver with current commands needs no bus voltage record. Optional
    # single-axis format has no joint field and works with CRLF line endings.
    for split in ("train", "test"):
        with (root/("driver_"+split+".csv")).open() as f:
            samples = list(csv.DictReader(f))
        with (root/("single_"+split+".csv")).open("w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["time","command","current"])
            for r in samples:
                u = float(r["command"])*float(r["voltage"])
                w.writerow([r["time"],u/3,r["current"]])
    summary = run("--current","single_train.csv","single_test.csv")
    assert summary[0]["joint"]=="axis"
    assert abs(float(summary[0]["gain"])-1.23) < .01
    assert abs(float(summary[0]["tau_s"])-.028) < .001

    # Slow multi-sines make time constant and transport delay strongly
    # correlated. An axis-aligned grid alone got stuck in this valley.
    for split, count, phase in [("train",2201,.5),("test",1501,1.3)]:
        slow = [["time", "command", "q"]]
        pending = [0.]*4
        q, speed, tick = 0., 0., 2*pi/8192
        for i in range(count):
            t = i*.01
            command = .65*sin(1.53*t+phase)+.27*cos(4.3*t)+.12*sin(.77*t) if t>=.3 else 0.
            slow.append([t, command, round(q/tick)*tick])
            pending.append(command)
            u = pending[i]
            target = 10*(max(0.,u-.04)+min(0.,u+.04))
            end = target+(speed-target)*exp(-.01/.18)
            q += .01*target+.18*(speed-end)
            speed = end
        write(root/("slow_"+split+".csv"), slow)
    r = run("slow_train.csv","slow_test.csv")[0]
    print("slow input delay, tau and holdout RMSE",r["delay_s"],r["tau_s"],r["test_rmse"])
    assert abs(float(r["delay_s"])-.04)<.0002
    assert abs(float(r["tau_s"])-.18)<.0002
    assert abs(float(r["deadzone"])-.04)<.0001
    assert abs(float(r["gain"])-10)<.002
    assert float(r["test_rmse"])<.008
    # Changing only evaluation labels cannot change the model.
    with (root/"wheel_test.csv").open() as f:
        held = list(csv.reader(f))
    for row in held[1:]:
        row[3] = "0"
    write(root/"other.csv",held)
    run("--profile","refit.csv","wheel_train.csv","other.csv")
    assert (root/"refit.csv").read_bytes()==(root/"wheel.csv").read_bytes()
    # An incumbent is frozen. Different observations must change its score.
    assert run("--evaluate","wheel.csv","other.csv") != run("--evaluate","wheel.csv","wheel_test.csv")
    run("--evaluate","wheel.csv","--out","wheel.csv","wheel_test.csv",reject=True)
    run("--evaluate","wheel.csv","--predict","wheel.csv","wheel_test.csv",reject=True)
    run("--evaluate","wheel.csv","wheel_test_controls.csv",reject=True)
    profile = (root/"wheel.csv").read_text()
    for bad in (profile.replace("right,", "another,"), profile.replace("right,", "left,"),
                profile.replace("speed,", "current,", 1), profile.replace("command,", "command,nan,", 1)):
        (root/"bad_profile.csv").write_text(bad)
        run("--evaluate","bad_profile.csv","wheel_test.csv",reject=True)
    assert (root/"refit.csv").read_bytes()==(root/"wheel.csv").read_bytes()

    run("wheel_train.csv","wheel_train.csv",reject=True)
    run("--profile","wheel_train.csv","wheel_train.csv","wheel_test.csv",reject=True)
    run("--duty","wheel_train.csv","wheel_test.csv",reject=True)
    run("--current","driver_train.csv","driver_test.csv",reject=True)
    run("--window","0","wheel_train.csv","wheel_test.csv",reject=True)

    with (root/"wheel_train.csv").open() as f:
        rows = list(csv.reader(f))
    for key, bad in [(0,"-1"),(2,"nan"),(3,"inf")]:
        copy = [r.copy() for r in rows]
        copy[10][key] = bad
        write(root/"bad.csv",copy)
        run("bad.csv","wheel_test.csv",reject=True)
    for key, bad in [(2,"0.5"),(3,"0")]:
        copy = [r.copy() for r in rows]
        for row in copy[1:]:
            row[key]=bad
        write(root/"bad.csv",copy)
        run("bad.csv","wheel_test.csv",reject=True)
    print("Input validation and no-test-leakage checks passed")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("exe", type=Path)
    parser.add_argument("--save",type=Path)
    args = parser.parse_args()
    with tempfile.TemporaryDirectory() as tmp:
        root=args.save or Path(tmp)
        root.mkdir(exist_ok=True,parents=True)
        check(root,args.exe.resolve())
