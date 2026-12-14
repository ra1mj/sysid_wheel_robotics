"""Choose contiguous onboard evidence and compare frozen models on one future run."""

import csv
import hashlib
import io
import json
import math
import re
import statistics
import subprocess
from pathlib import Path
from tempfile import TemporaryDirectory

from idle_gyro import estimate
from run import energy_columns, hold_temperature

LOADS = ("iq", "motor_A", "tau_est")
WINDOW = "5"  # seconds per BMS measurement window


def encode(header, rows):
    buf = io.StringIO()
    writer = csv.writer(buf, lineterminator="\n")
    writer.writerow(header)
    writer.writerows(rows)
    return buf.getvalue()


def spans(log, fields, dt):
    """Break at missing samples or gaps. Never join disconnected movements."""
    start = 0
    times = log["time"]
    for i, t in enumerate(times):
        missing = any(log[k][i] == "?" for k in fields)
        if missing or (i and abs(t - times[i - 1] - dt) > 0.1 * dt):
            if i - start >= 100:
                yield start, i
            start = i + int(missing)
    if len(times) - start >= 100:
        yield start, len(times)


def motion(log, fields, kind, dt):
    # Bound optimization time. Start a speed replay only after observed rest.
    a, b = (log[k] for k in fields)
    times = log["time"]
    cap = min(15000, round(120 / dt) + 1)
    best, quality = None, 0
    for start, end in spans(log, fields, dt):
        while start + 100 <= end:
            if kind == "speed":
                quiet = max(4, round(0.1 / dt))
                i = start
                while i < end:
                    if abs(a[i]) > 1e-6 or abs(b[i] - b[start]) > 0.002:
                        if abs(a[i]) > 1e-6 and i - start >= quiet:
                            start = i - quiet
                            break
                        start = i + 1
                    i += 1
                else:
                    break
            stop = min(start + cap, end)
            if stop - start < 100 or times[stop - 1] - times[start] < 3:
                break
            x, y = a[start:stop], b[start:stop]
            if kind in LOADS:
                # Both directions of travel and signed feedback are needed.
                x = [r - l for l, r in zip(x, x[1:])]
                travel = min(sum(v for v in x if v > 0), -sum(v for v in x if v < 0))
                valid = travel >= 0.1 and min(y) < 0 < max(y)
            else:
                valid = min(x) < 0 < max(x) and max(y) > min(y)
            if valid:
                scale = max(map(abs, x))
                score = min(sum(v > 0.05 * scale for v in x), sum(v < -0.05 * scale for v in x))
                if score >= 10 and score > quality:
                    best, quality = (start, stop), score
            start = stop
    return best


def samples(log):
    """Return one independent candidate segment per available channel."""
    times = log["time"]
    dt = statistics.median(b - a for a, b in zip(times, times[1:]))
    if not math.isfinite(dt) or dt < 1e-6:
        raise ValueError("invalid sampling interval")
    log = {k: v.copy() if k.startswith("temp:") else v for k, v in log.items()}
    hold_temperature(log, 1.0)
    axes = sorted({k.partition(":")[2] for k in log if k.startswith(("q:", "iq_cmd:"))})
    for axis in axes:
        if not re.fullmatch(r"[A-Za-z0-9_.-]{1,100}", axis):
            raise ValueError("invalid axis name")
        q, temp = "q:" + axis, "temp:" + axis
        inputs = {"speed": ["u:" + axis, q], "current": ["iq_cmd:" + axis, "iq:" + axis]}
        inputs.update({signal: [q, signal + ":" + axis] for signal in LOADS})
        for kind, fields in inputs.items():
            if not all(k in log for k in fields):
                continue
            interval = motion(log, fields, kind, dt)
            if not interval:
                continue
            i, j = interval
            relative = [round(t - times[i], 9) for t in times[i:j]]
            cols = [log[k][i:j] for k in fields]
            if q in fields:
                angles = cols[fields.index(q)]
                cols[fields.index(q)] = [round(v - angles[0], 12) for v in angles]
            if kind in LOADS:
                if temp in log and "?" not in log[temp][i:j]:
                    fields.append(temp)
                    cols.append(log[temp][i:j])
                data = encode(["time", *fields], zip(relative, *cols))
            else:
                data = encode(
                    ["time", "joint", "command", "q" if kind == "speed" else "current"],
                    ((t, axis, a, b) for t, a, b in zip(relative, *cols)),
                )
            yield (
                kind + ":" + axis,
                data,
                dict(
                    fields=fields,
                    samples=j - i,
                    start=times[i],
                    end=times[j - 1],
                    dt=dt,
                    digest=fingerprint(cols[:2]),
                ),
            )

    for axis, values in estimate(log).items():
        yield (
            "gyro:" + axis,
            json.dumps(values),
            dict(fields=[axis], stops=len(values), digest=fingerprint([values])),
        )

    axes = [j for j in axes if "q:" + j in log]
    # Absolute power needs actual pack telemetry, even if every motor reports Iq.
    complete = {k for k, col in log.items() if "?" not in col}
    meter = next(
        (
            keys
            for keys in [("wh",), ("ah", "bus_V"), ("bus_V", "bus_A")]
            if all(k in log and log[k][0] != "?" and log[k][-1] != "?" for k in keys)
        ),
        None,
    )

    def all_axes(prefix):
        return all(prefix + ":" + j in complete for j in axes)

    if not (axes and meter and all_axes("q") and (all_axes("iq") or all_axes("u"))):
        return
    if times[-1] - times[0] < 60 or list(spans(log, [], dt)) != [(0, len(times))]:
        return
    iq, measured = all_axes("iq"), all_axes("v")
    head, rows = energy_columns(log, axes, meter, iq, iq and all_axes("temp"), measured)
    digest = fingerprint([log["q:" + j] for j in axes])
    yield (
        "energy:pack",
        encode(head, rows),
        dict(fields=[axes, head, measured], samples=len(times), dt=dt, digest=digest),
    )


def fingerprint(columns):
    # Raw motion, independent of the clock epoch, optional columns and filename.
    digest = hashlib.sha256()
    for col in columns:
        digest.update(json.dumps([float(v) if v else 0.0 for v in col], allow_nan=False).encode())
    return digest.hexdigest()


def execute(command):
    result = subprocess.run(command, capture_output=True, text=True, timeout=180, check=False)
    if result.returncode:
        raise ValueError(result.stderr.strip()[-350:] or "fit failed")
    if "solution at search limit" in result.stderr:
        raise ValueError("响应参数达到搜索边界")
    return list(csv.DictReader(result.stdout.splitlines()))[-1], result.stdout


def compare(key, train, test, old, bin_dir):
    """Return native export, test error, baseline, incumbent error and unit."""
    kind, axis = key.split(":")
    if kind == "gyro":
        bias = statistics.median(json.loads(train))
        observed = json.loads(test)
        if max(abs(v - bias) for v in observed) > 0.005:
            raise ValueError("跨记录的静止零偏差异过大")

        def error(x):
            return math.sqrt(statistics.fmean((v - x) ** 2 for v in observed))

        frozen = float(next(csv.DictReader(old.splitlines()))["bias_rad_s"]) if old else None
        return (
            encode(["axis", "bias_rad_s"], [[axis, bias]]),
            error(bias),
            error(0),
            error(frozen) if old else None,
            "rad/s",
        )
    with TemporaryDirectory() as tmp:
        a, b, c, d = [Path(tmp) / name for name in ("train.csv", "test.csv", "candidate.csv", "old.csv")]
        a.write_text(train)
        b.write_text(test)
        if old:
            d.write_text(old)
        if kind in ("speed", "current"):
            tool = bin_dir / "response_id"
            flags = ["--current"] if kind == "current" else []
            row, _ = execute([tool, *flags, "--profile", c, a, b])
            if old and float(next(csv.DictReader(old.splitlines()))["gain"]) * float(row["gain"]) <= 0:
                raise ValueError("响应增益方向改变")
            unit = "A" if flags else "rad/s"
            metric, baseline = "test_rmse", "baseline_rmse"
            prior = execute([tool, "--evaluate", d, b])[0] if old else None
        elif kind in LOADS:
            tool = bin_dir / "current_id"
            flags = ["--signal", kind]
            row, profile = execute([tool, a, b, *flags])
            if row["physical"] != "1" or int(row["test_windows"]) < 8:
                raise ValueError("参数符号异常或有效运动窗口太少")
            if int(row["out_of_range"]):
                raise ValueError("温度超出训练范围")
            unit = "Nm" if kind == "tau_est" else "A"
            if row["selection"] == "thermal" and float(row["test_rmse_" + unit]) >= float(
                row["fixed_test_rmse_" + unit]
            ):
                raise ValueError("温度模型未优于固定参数")
            c.write_text(profile)
            metric, baseline = "test_rmse_" + unit, "baseline_rmse_" + unit
            prior = execute([tool, "--evaluate", d, b, *flags])[0] if old else None
            if prior and int(prior["out_of_range"]):
                raise ValueError("温度超出旧模型范围")
        else:
            tool = bin_dir / "onboard_energy_id"
            row, _ = execute([tool, "fit", a, b, c, "--window", WINDOW])
            prior = execute([tool, "evaluate", d, b, "--window", WINDOW])[0] if old else None
            if int(row["windows"]) < 12:
                raise ValueError("整包电量验证窗口太少")
            if any(int(r["extrapolated_windows"]) for r in (row, prior) if r):
                raise ValueError("能耗特征超出拟合范围")
            actual = float(row["measured_net_Wh"])
            net = abs(float(row["estimated_net_Wh"]) - actual)
            if net > abs(float(row["baseline_net_Wh"]) - actual) or (
                prior and net > abs(float(prior["estimated_net_Wh"]) - actual)
            ):
                raise ValueError("净电量误差增大")
            unit, metric, baseline = "W", "window_rmse_W", "baseline_window_rmse_W"
        return (
            c.read_text(),
            float(row[metric]),
            float(row[baseline]),
            float(prior[metric]) if prior else None,
            unit,
        )
