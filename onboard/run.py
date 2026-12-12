"""Project two synchronized onboard logs into the C++ tools, without extra packages."""

import argparse
import csv
import math
from pathlib import Path
import subprocess
import sys


def read(path):
    with path.open(encoding="utf-8-sig") as f:
        reader = csv.reader(f)
        head = next(reader, [])
        if (
            "time" not in head
            or len(set(head)) != len(head)
            or any(not k for k in head)
        ):
            raise ValueError(f"{path}: require unique headers including time")
        result = {k: [] for k in head}
        for i, row in enumerate(reader, 2):
            if len(row) != len(head):
                raise ValueError(f"{path}:{i} wrong column count")
            for k, value in zip(head, row):
                if value == "?" and k != "time":
                    result[k].append("?")
                else:
                    x = float(value)
                    if not math.isfinite(x):
                        raise ValueError(f"{path}:{i} invalid {k}")
                    result[k].append(x)
            t = result["time"]
            if len(t) > 1 and t[-1] <= t[-2]:
                raise ValueError(f"{path}:{i} time must increase")
    if len(result["time"]) < 3:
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
    notes, jobs = [], []
    for idx, log in enumerate(logs):
        times = log["time"]
        notes.append(
            f"{['训练', '验证'][idx]}记录有 {len(times)} 帧，持续 {times[-1] - times[0]:.2f} s。"
        )
    if a == b:
        raise ValueError("identical training and validation data")

    if args.temp_age:
        notes.append(f"低频温度只用先前值向前保持，最长 {args.temp_age:g} s。")
    for axis in axes:
        key = "iq:" + axis
        if key in complete and not (min(a[key]) < 0 < max(a[key])):
            complete.remove(key)
            notes.append(
                f"{axis} 训练电流缺少正反向变化，忽略该通道。请确认记录的是带符号的实测 Iq。"
            )

    def pair(task, project_one):
        paths = []
        for name, log in zip(("train", "test"), logs):
            file = root / f"{task}_{name}.csv"
            head, rows = project_one(log)
            write(file, head, rows)
            paths.append(file)
        return paths

    def add_response(current):
        kind, field = (
            ("current_response", "iq:") if current else ("speed_response", "q:")
        )
        commands = {
            j: ("iq_cmd:" + j if current and "iq_cmd:" + j in complete else "u:" + j)
            for j in axes
        }
        names = [j for j in axes if commands[j] in complete and field + j in complete]
        if current and names:
            notes.append(
                "电流响应的输入为 "
                + "、".join(commands[j] for j in names)
                + "。速度指令到电流的拟合包含控制器与负载影响，不能当成电流环带宽。"
            )
        if not names:
            notes.append(f"跳过 {kind}，缺少完整的指令与响应。")
            return

        def parts(log):
            return (
                ["time", "joint", "command", "current" if current else "q"],
                (
                    (t, j, log[commands[j]][i], log[field + j][i])
                    for i, t in enumerate(log["time"])
                    for j in names
                ),
            )

        jobs.append(
            (
                kind,
                "response_id",
                (["--current"] if current else [])
                + ["--profile", root / (kind + "_model.csv"), *pair(kind, parts)],
            )
        )

    add_response(False)
    add_response(True)
    amps = [j for j in axes if "iq:" + j in complete and "q:" + j in complete]
    if amps:
        fields = ["time"]
        for j in amps:
            fields.extend(["q:" + j, "iq:" + j])
            if "temp:" + j in complete:
                fields.append("temp:" + j)
            else:
                notes.append(f"{j} 没有完整的驱动器温度，电流模型仅拟合固定系数。")
        files = pair("load", lambda d: (fields, zip(*(d[k] for k in fields))))
        jobs.append(
            ("load", "current_id", [*files, "--window", str(args.current_window)])
        )
    else:
        notes.append("缺少带符号的实际电流，跳过负载与温度系数辨识。")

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
            notes.append(
                "差速模型只报告轮径与轮距的比值。可用已有轮距或一段已知直线距离补足尺度。"
            )
    else:
        notes.append("未提供完整的左右轮和车身垂向角速度通道，跳过差速偏航标定。")

    meter = next(
        (
            keys
            for keys in [("wh",), ("ah", "bus_V"), ("bus_V", "bus_A")]
            if all(
                k in common and all(d[k][0] != "?" and d[k][-1] != "?" for d in logs)
                for k in keys
            )
        ),
        None,
    )
    iq_all = len(amps) == len(axes)
    if not meter:
        notes.append(
            "没有可用的整包电量或电压电流记录，跳过绝对能耗估计。驱动器电流不等于电池电流。"
        )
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
                    else [0.0]
                    + [(q[i] - q[i - 1]) / (t[i] - t[i - 1]) for i in range(1, len(q))]
                )
                if iq_all:
                    head.append(f"iq{k}")
                    cols.append(log["iq:" + j])
                if temp:
                    head.append(f"temp{k}")
                    cols.append(log["temp:" + j])
            head.extend(
                {"bus_V": "voltage", "bus_A": "current"}.get(k, k) for k in meter
            )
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
        notes.append(
            f"能耗输入轴顺序为 {', '.join(axes)}，整包参考采用 {', '.join(meter)}。"
        )
    return jobs, notes


def section(kind, rows):
    name = {
        "speed_response": "指令到轮速",
        "current_response": "指令到实测电流",
        "yaw": "差速偏航",
        "load": "运动对应的等效电流",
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
        elif kind == "load":
            base, score, unit = "fixed_test_rmse_A", "test_rmse_A", "A"
            info = {
                "thermal": "温度模型",
                "no_temp": "缺温度，固定参数",
                "limited_span": "温差小，固定参数",
                "nonphysical": "温度项不符合物理符号",
                "no_cv_gain": "温度项无明显收益",
                "insufficient_excitation": "温度与运动激励不足",
            }.get(r["selection"], r["selection"]) + (
                "，参数符号异常" if r["physical"] == "0" else ""
            )
            if int(r["out_of_range"]):
                info += "，有温度外推"
        else:
            base, score = "baseline_rmse", "test_rmse"
            unit = "A" if kind == "current_response" else "rad/s"
            info = f"等效延迟 {1000 * float(r['delay_s']):.1f} ms"
        if kind == "energy" and abs(
            float(r["estimated_net_Wh"]) - float(r["measured_net_Wh"])
        ) >= abs(float(r["baseline_net_Wh"]) - float(r["measured_net_Wh"])):
            info += "，净能量未优于均值对照"
        if (
            kind in ("current_response", "speed_response")
            and float(r["delay_s"]) < 1e-5
        ):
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
    if (
        not math.isfinite(args.temp_age)
        or args.temp_age < 0
        or (args.track is not None and args.track <= 0)
    ):
        raise ValueError("invalid temperature age or track")
    root = args.out.resolve()
    root.mkdir(exist_ok=True, parents=True)
    if any(root.iterdir()):
        raise ValueError("choose an empty output directory")
    jobs, notes = project(args, root, [read(args.train), read(args.test)])
    lines = ["# 车载日志留出验证", "", "两段日志分开使用。下列误差均来自验证段。", ""]
    failures = 0
    for kind, tool, cmd in jobs:
        try:
            p = subprocess.run(
                [args.bin.resolve() / tool, *cmd], capture_output=True, text=True
            )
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
        notes.append(
            "没有足够的共同通道。至少提供一对完整的 q:轴名 和 u:轴名 或 iq:轴名。"
        )
    report = "\n".join(lines + ["## 输入与限制", ""] + ["- " + n for n in notes]) + "\n"
    (root / "report.md").write_text(report, encoding="utf-8")
    print(report)
    return int(bool(failures) or not jobs)


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (OSError, ValueError) as err:
        sys.exit(str(err))
