"""Project two synchronized onboard logs into the C++ tools, without extra packages."""

import argparse
import csv
import math
from pathlib import Path
import subprocess
import sys


# Decoded signals only. A device bus current is not a pack measurement.
SOURCES = {
    "native": {},
    "unitree": {
        "dq": ("v", 1),
        "temp": ("temp", 1),
        "temperature": ("temp", 1),
        "temperature[0]": ("temp", 1),
        "tau": ("tau_est", 1),
    },
    "odrive": {
        "Pos_Estimate": ("q", math.tau),
        "Vel_Estimate": ("v", math.tau),
        "Iq_Setpoint": ("iq_cmd", 1),
        "Iq_Measured": ("iq", 1),
        "FET_Temperature": ("temp", 1),
        "Torque_Estimate": ("tau_est", 1),
    },
    "xm430": {
        "Present_Position": ("q", math.tau / 4096),
        "Present_Velocity": ("v", 0.229 * math.tau / 60),
        "Present_Current": ("motor_A", 0.00269),
        "Present_Temperature": ("temp", 1),
    },
}


def read(path, source="native"):
    with path.open(encoding="utf-8-sig") as f:
        reader = csv.reader(f)
        result, columns = {}, []
        for field in next(reader, []):
            prefix, sep, axis = field.partition(":")
            name, scale = SOURCES[source].get(prefix, (prefix, 1))
            if source != "native" and not sep and name in ("q", "v", "iq", "iq_cmd", "u", "temp", "tau_est", "motor_A"):
                sep, axis = ":", "axis"
            k = name + sep + axis
            if not k or (sep and not axis) or k in result:
                raise ValueError(f"{path}: empty or conflicting column {field}")
            result[k] = []
            columns.append((result[k], scale, k))
        if "time" not in result:
            raise ValueError(f"{path}: need time in seconds")
        t = result["time"]
        for i, row in enumerate(reader, 2):
            if len(row) != len(columns):
                raise ValueError(f"{path}:{i} wrong column count")
            for (dest, scale, k), value in zip(columns, row):
                if value == "?" and k != "time":
                    dest.append("?")
                else:
                    x = float(value) * scale
                    if not math.isfinite(x):
                        raise ValueError(f"{path}:{i} invalid {k}")
                    dest.append(x)
            if len(t) > 1 and t[-1] <= t[-2]:
                raise ValueError(f"{path}:{i} time must increase")
    if len(t) < 3:
        raise ValueError(f"{path}: short log")
    return result


def write(path, head, rows):
    with path.open("w", newline="") as f:
        out = csv.writer(f, lineterminator="\n")
        out.writerow(head)
        out.writerows(rows)


def hold_temperature(log, age):
    for key, values in log.items():
        if not key.startswith("temp:"):
            continue
        last = -math.inf
        for i, (t, x) in enumerate(zip(log["time"], values)):
            if x != "?":
                last, previous = t, x
            elif t - last <= age:
                values[i] = previous


def project(args, root, logs):
    a, b = logs
    for log in logs:
        hold_temperature(log, args.temp_age)
    common = set(a) & set(b)
    axes = sorted(k[2:] for k in common if k.startswith("q:"))
    if not axes:
        raise ValueError("need q:<joint> in both logs")
    complete = {k for k in common if "?" not in a[k] and "?" not in b[k]}
    notes, jobs = ([f"字段格式为 {args.source}。"] if args.source != "native" else []), []
    for idx, log in enumerate(logs):
        times = log["time"]
        notes.append(f"{['训练', '验证'][idx]}记录有 {len(times)} 帧，持续 {times[-1] - times[0]:.2f} s。")
    if a == b:
        raise ValueError("identical training and validation data")

    if args.temp_age:
        notes.append(f"低频温度只用先前值向前保持，最长 {args.temp_age:g} s。")
    for axis in axes:
        key = "iq:" + axis
        if key in complete and not (min(a[key]) < 0 < max(a[key])):
            complete.remove(key)
            notes.append(f"{axis} 训练电流缺少正反向变化，忽略该通道。请确认记录的是带符号的实测 Iq。")

    def pair(task, project_one):
        paths = []
        for name, log in zip(("train", "test"), logs):
            file = root / f"{task}_{name}.csv"
            head, rows = project_one(log)
            write(file, head, rows)
            paths.append(file)
        return paths

    for kind, field in [("speed_response", "q:"), ("current_response", "iq:")]:
        current = field == "iq:"
        channels = [(j, "iq_cmd:" + j if current and "iq_cmd:" + j in complete else "u:" + j) for j in axes]
        channels = [(j, c) for j, c in channels if c in complete and field + j in complete]
        if not channels:
            notes.append(f"跳过 {kind}，缺少完整的指令与响应。")
            continue
        if current:
            notes.append(
                "电流响应的输入为 "
                + "、".join(c for j, c in channels)
                + "。速度指令到电流的拟合包含控制器与负载影响，不能当成电流环带宽。"
            )

        def parts(log):
            return (
                ["time", "joint", "command", "current" if current else "q"],
                (
                    (t, j, log[c][i], log[field + j][i])
                    for i, t in enumerate(log["time"])
                    for j, c in channels
                ),
            )

        opts = ["--current"] if current else []
        jobs.append(
            (kind, "response_id", opts + ["--profile", root / (kind + "_model.csv"), *pair(kind, parts)])
        )

    amps = [j for j in axes if "iq:" + j in complete and "q:" + j in complete]
    if not amps:
        notes.append("无可用实测 Iq，不从力矩、相电流或母线电流反推。")
    for signal, kind in [("iq", "load"), ("tau_est", "torque_proxy"), ("motor_A", "motor_current")]:
        names = (
            amps
            if signal == "iq"
            else [j for j in axes if j not in amps and signal + ":" + j in complete and "q:" + j in complete]
        )
        if not names:
            continue
        fields = ["time"]
        for j in names:
            fields.extend(["q:" + j, signal + ":" + j])
            if "temp:" + j in complete:
                fields.append("temp:" + j)
            else:
                notes.append(f"{j} 缺温度，只拟合固定系数。")
        files = pair(kind, lambda d: (fields, zip(*(d[k] for k in fields))))
        jobs.append((kind, "current_id", [*files, "--signal", signal, "--window", str(args.current_window)]))

    if {"q:left", "q:right", "gz"} <= common:
        files = pair(
            "yaw",
            lambda d: (
                ["time", "left", "right", "gz"],
                zip(d["time"], d["q:left"], d["q:right"], d["gz"]),
            ),
        )
        scale = ["--track", str(args.track)] if args.track else []
        if args.straight:
            scale = ["--straight", *map(str, args.straight)]
        jobs.append(("yaw", "gyro_drive_id", [*files, *scale]))
        if not scale:
            notes.append("差速模型只报告轮径与轮距的比值。可用已有轮距或一段已知直线距离补足尺度。")
    else:
        notes.append("未提供完整的左右轮和车身垂向角速度通道，跳过差速偏航标定。")

    meter = next(
        (
            keys
            for keys in [("wh",), ("ah", "bus_V"), ("bus_V", "bus_A")]
            if all(k in common and all(d[k][0] != "?" and d[k][-1] != "?" for d in logs) for k in keys)
        ),
        None,
    )
    iq_all = len(amps) == len(axes)
    if not meter:
        notes.append("没有可用的整包电量或电压电流记录，跳过绝对能耗估计。驱动器电流不等于电池电流。")
    elif not all("q:" + j in complete for j in axes) or not (
        iq_all or all("u:" + j in complete for j in axes)
    ):
        notes.append("能耗模型需要完整轮角和各轴电流或指令。")
    else:
        temp = iq_all and all("temp:" + j in complete for j in axes)
        measured = all("v:" + j in complete for j in axes)
        if not measured:
            notes.append("能耗特征使用相邻编码器角度的后向差分，初始速度按静止处理。")

        def energy(log):
            head = ["time"]
            cols = [log["time"]]
            for k, j in enumerate(axes):
                t, q = log["time"], log["q:" + j]
                if not iq_all:
                    head.append(f"u{k}")
                    cols.append(log["u:" + j])
                head.append(f"w{k}")
                cols.append(
                    log["v:" + j]
                    if measured
                    else [0.0] + [(q[i] - q[i - 1]) / (t[i] - t[i - 1]) for i in range(1, len(q))]
                )
                if iq_all:
                    head.append(f"iq{k}")
                    cols.append(log["iq:" + j])
                if temp:
                    head.append(f"temp{k}")
                    cols.append(log["temp:" + j])
            head.extend({"bus_V": "voltage", "bus_A": "current"}.get(k, k) for k in meter)
            return head, zip(*cols, *(log[k] for k in meter))

        files = pair("energy", energy)
        jobs.append(
            (
                "energy",
                "onboard_energy_id",
                [
                    "fit",
                    *files,
                    root / "energy_model.csv",
                    "--window",
                    str(args.energy_window),
                ],
            )
        )
        notes.append(f"能耗输入轴顺序为 {', '.join(axes)}，整包参考采用 {', '.join(meter)}。")
    return jobs, notes


def section(kind, rows):
    name = {
        "speed_response": "指令到轮速",
        "current_response": "指令到实测电流",
        "yaw": "差速偏航",
        "load": "运动对应的等效电流",
        "torque_proxy": "驱动器力矩估计的一致性（非独立测力）",
        "motor_current": "电机反馈电流（非 Iq）",
        "energy": "整包窗口平均功率",
    }[kind]
    lines = [
        "## " + name,
        "",
        "| 通道 | 对照 RMSE | 拟合 RMSE | 单位 | 备注 |",
        "|---|---:|---:|---|---|",
    ]
    for r in rows:
        if r.get("split", "test") != "test":
            continue
        if kind == "energy":
            base, score, unit = "baseline_window_rmse_W", "window_rmse_W", "W"
            info = f"实测 {float(r['measured_net_Wh']):.4f} Wh，预测 {float(r['estimated_net_Wh']):.4f} Wh，越界窗口 {r['extrapolated_windows']}"
        elif kind == "yaw":
            base, score, unit = "raw_rate_rmse_rad_s", "rate_rmse_rad_s", "rad/s"
            info = f"相对延迟 {1000 * float(r['lag_s']):.1f} ms"
        elif kind in ("load", "torque_proxy", "motor_current"):
            unit = "Nm" if kind == "torque_proxy" else "A"
            base, score = "fixed_test_rmse_" + unit, "test_rmse_" + unit
            info = {
                "thermal": "温度模型",
                "no_temp": "缺温度，固定参数",
                "limited_span": "温差小，固定参数",
                "nonphysical": "温度项不符合物理符号",
                "no_cv_gain": "温度项无明显收益",
                "insufficient_excitation": "温度与运动激励不足",
            }.get(r["selection"], r["selection"]) + ("，参数符号异常" if r["physical"] == "0" else "")
            if int(r["out_of_range"]):
                info += "，有温度外推"
        else:
            base, score = "baseline_rmse", "test_rmse"
            unit = "A" if kind == "current_response" else "rad/s"
            info = f"等效延迟 {1000 * float(r['delay_s']):.1f} ms"
        if kind == "energy" and abs(float(r["estimated_net_Wh"]) - float(r["measured_net_Wh"])) >= abs(
            float(r["baseline_net_Wh"]) - float(r["measured_net_Wh"])
        ):
            info += "，净能量未优于均值对照"
        if kind in ("current_response", "speed_response") and float(r["delay_s"]) < 1e-5:
            info += "，位于零延迟边界"
        if float(r[score]) > float(r[base]):
            info += "，验证误差增大"
        lines.append(
            f"| {r.get('joint', r.get('axis', '整车'))} | {float(r[base]):.5g} | {float(r[score]):.5g} | {unit} | {info} |"
        )
    return lines + [""]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("train", type=Path)
    parser.add_argument("test", type=Path)
    parser.add_argument("--source", choices=SOURCES, default="native")
    parser.add_argument("--bin", type=Path, default=Path("build"))
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--current-window", type=int, default=20)
    parser.add_argument("--energy-window", type=float, default=5.0)
    parser.add_argument(
        "--temp-age",
        type=float,
        default=1.0,
        help="maximum causal temperature hold, seconds",
    )
    group = parser.add_mutually_exclusive_group()
    group.add_argument("--track", type=float)
    group.add_argument("--straight", type=float, nargs=3)
    args = parser.parse_args()
    if args.train.samefile(args.test):
        raise ValueError("separate files required")
    if not math.isfinite(args.temp_age) or args.temp_age < 0 or (args.track is not None and args.track <= 0):
        raise ValueError("invalid temperature age or track")
    root = args.out.resolve()
    root.mkdir(exist_ok=True, parents=True)
    if any(root.iterdir()):
        raise ValueError("choose an empty output directory")
    jobs, notes = project(args, root, [read(args.train, args.source), read(args.test, args.source)])
    lines = ["# 车载日志留出验证", "", "两段日志分开使用。下列误差均来自验证段。", ""]
    failures = 0
    for kind, tool, cmd in jobs:
        try:
            p = subprocess.run([args.bin.resolve() / tool, *cmd], capture_output=True, text=True)
        except OSError as err:
            failures += 1
            notes.append(f"{tool} 启动失败，{err}")
            continue
        (root / (kind + ".log")).write_text(p.stderr)
        if p.returncode:
            failures += 1
            notes.append(f"{kind} 未完成。{p.stderr.strip()}")
            continue
        (root / (kind + ".csv")).write_text(p.stdout)
        lines += section(kind, list(csv.DictReader(p.stdout.splitlines())))
    if not jobs:
        notes.append("没有足够的共同通道。请提供完整的轮角与指令、电流或估计力矩。")
    report = "\n".join(lines + ["## 输入与限制", ""] + ["- " + n for n in notes]) + "\n"
    (root / "report.md").write_text(report, encoding="utf-8")
    print(report)
    return int(bool(failures) or not jobs)


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (OSError, ValueError) as err:
        sys.exit(str(err))
