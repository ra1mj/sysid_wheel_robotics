"""Private local experiment files. All user-selected IDs refer to this store only."""

import csv
import hashlib
import io
import json
import math
import re
import uuid
from collections import deque
from datetime import datetime
from zipfile import ZIP_DEFLATED, ZipFile

import acquisition
from fixture_tracking import Orientation, Progress

G = 9.80665
HEADER = ["time", "ax", "ay", "az", "gx", "gy", "gz"]
FRAME_HEADER = [
    "time",
    "host_monotonic_s",
    "rtt_ms",
    "ax_g",
    "ay_g",
    "az_g",
    "gx_dps",
    "gy_dps",
    "gz_dps",
    "mx_raw",
    "my_raw",
    "mz_raw",
    "roll_deg",
    "pitch_deg",
    "yaw_deg",
    "temperature_C",
    "reply_hex",
]
ROLES = {
    "live": "自由记录",
    "static": "静置记录",
    "train": "训练记录",
    "test": "验证记录",
}
SOURCES = {"demo": "演示", "example": "合成样例", "device": "设备", "import": "导入"}


def now():
    return datetime.now().astimezone().isoformat(timespec="seconds")


def save_json(path, payload):
    temp = path.with_suffix(".tmp")
    temp.write_text(
        json.dumps(payload, ensure_ascii=False, indent=2, allow_nan=False),
        encoding="utf-8",
    )
    temp.replace(path)


def create_folder(root):
    uid = uuid.uuid4().hex[:16]
    folder = root / uid
    folder.mkdir(mode=0o700, parents=True)
    return folder


def lookup(root, uid):
    if not isinstance(uid, str) or not re.fullmatch("[a-f0-9]{16}", uid):
        raise ValueError("记录编号无效")
    sub = root / uid
    if sub.is_symlink() or not (sub / "meta.json").is_file():
        raise ValueError("未找到记录")
    return sub, json.loads((sub / "meta.json").read_text(encoding="utf-8"))


def entries(root):
    result = []
    for path in root.glob("*/meta.json"):
        try:
            _, meta = lookup(root, path.parent.name)
            result.append(meta)
        except (OSError, ValueError):
            continue
    return sorted(result, key=lambda r: r["created"], reverse=True)


class Stats:
    def __init__(self):
        self.count = 0
        self.first = self.last = None
        self.min_dt, self.max_dt = math.inf, 0
        self.min_temp, self.max_temp = math.inf, -math.inf
        self.zero_count = 0
        self.window = deque()
        self.directions = []
        self.faces = set()
        self.still = 0
        self.step = None
        self.run_start = 0
        self.best = [0, 0]

    def add(self, t, a, w, temp, guide=False):
        if self.count:
            dt = t - self.last
            if dt <= 0:
                raise ValueError("采样时间必须严格递增")
            if self.step is None or abs(self.step - dt) > 1e-9:
                self.run_start = self.count - 1
                self.step = dt
            if self.count + 1 - self.run_start > self.best[1] - self.best[0]:
                self.best = [self.run_start, self.count + 1]
            self.min_dt = min(dt, self.min_dt)
            self.max_dt = max(dt, self.max_dt)
        else:
            self.first = t
        self.last = t
        self.count += 1
        self.zero_count += int(not any(w))
        if temp is not None:
            self.min_temp = min(self.min_temp, temp)
            self.max_temp = max(self.max_temp, temp)
        if guide:
            self._guide(t, a, w)

    def _guide(self, t, a, w):
        # Live feedback only. The original C++ detector rechecks the saved SI series.
        n = math.hypot(*a)
        if (
            abs(n - 1) > 0.055
            or math.hypot(*w) > 2.5
            or (
                self.window
                and (
                    t - self.window[-1][0] >= 0.10
                    or math.dist(a, self.window[0][1]) > 0.030
                )
            )
        ):
            self.window.clear()
            self.still = 0
            return
        self.window.append((t, a))
        while t - self.window[0][0] > 3:
            self.window.popleft()
        self.still = t - self.window[0][0]
        if self.still >= 2 and len(self.window) >= 20:
            unit = [v / n for v in a]
            # A precise face can be reached after a nearby oblique pose.
            # Track these separately from the 10-degree novelty counter.
            for i, component in enumerate(unit):
                if abs(component) >= math.cos(math.radians(5)):
                    self.faces.add(2 * i + int(component < 0))
            if all(math.dist(unit, d) > 0.1744 for d in self.directions):
                self.directions.append(unit)

    def info(self):
        dt = (self.last - self.first) / (self.count - 1) if self.count >= 2 else 0
        return {
            "count": self.count,
            "duration": round(self.last - self.first, 4) if self.count else 0,
            "hz": round(1 / dt, 3) if dt else 0,
            "zero": self.zero_count,
            "best": list(self.best),
            "min_dt_ms": round(self.min_dt * 1000, 4) if dt else None,
            "max_dt_ms": round(self.max_dt * 1000, 4) if dt else None,
            "regular": bool(
                dt and self.min_dt >= 0.99 * dt and self.max_dt <= 1.01 * dt
            ),
            "temp_span": round(self.max_temp - self.min_temp, 3)
            if self.min_temp < math.inf
            else None,
            "still": round(self.still, 2),
            "poses": len(self.directions),
            "directions": [list(d) for d in self.directions],
            "faces": sorted(self.faces),
        }


def header(role, source, folder, label):
    if role not in ROLES or source not in SOURCES:
        raise ValueError("未知的记录类型")
    label = " ".join(str(label).split())[:64]
    return {
        "id": folder.name,
        "role": role,
        "source": source,
        "created": now(),
        "name": label
        or f"{ROLES[role]} · {datetime.now().astimezone():%m/%d %H:%M:%S}",
    }


class Recording:
    def __init__(
        self, root, role, source, limit, label="", guided=False, orientation=None
    ):
        self.progress = Progress(role) if guided else None
        self.orientation = orientation or Orientation()
        self.folder = create_folder(root)
        self.meta = header(role, source, self.folder, label)
        self.meta["magnetic"] = True
        self.meta["limit"] = limit
        self.stats = Stats()
        self.start = None
        self.raw_file = (self.folder / "frames.csv").open("x", newline="")
        self.raw = csv.writer(self.raw_file)
        self.raw.writerow(FRAME_HEADER)
        self.si_file = (self.folder / "samples.csv").open("x", newline="")
        self.si = csv.writer(self.si_file, lineterminator="\n")
        save_json(
            self.folder / "meta.json",
            dict(self.info(), status="partial"),
        )

    def add(self, f):
        if self.start is None:
            self.start = f["t"]
            self.temp = f["temp"] is not None
            self.si.writerow(HEADER + (["temperature"] if self.temp else []))
        if self.temp and f["temp"] is None:
            raise ValueError("温度通道中断")
        t = round(f["t"] - self.start, 9)
        a, w = f["a"], f["w"]
        self.stats.add(t, a, w, f["temp"], True)
        self.orientation.add(f)
        if self.progress:
            self.progress.add(self.orientation, t)
        self.raw.writerow(
            [t, f["host"], f["rtt"], *a, *w, *f["m"], *f["rpy"], f["temp"], f["raw"]]
        )
        self.si.writerow(
            [
                t,
                *(x * G for x in a),
                *(math.radians(x) for x in w),
                *([f["temp"]] if self.temp else []),
            ]
        )
        if self.stats.count % 50 == 0:
            self.si_file.flush()
            self.raw_file.flush()
        return self.meta["limit"] and t >= self.meta["limit"]

    def info(self):
        info = {**self.meta, **self.stats.info()}
        if self.progress:
            info["guide"] = self.progress.info()
        return info

    def finish(self, reason=""):
        self.si_file.close()
        self.raw_file.close()
        result = dict(
            self.info(),
            status="partial" if reason or self.stats.count < 2 else "ready",
            error=reason,
        )
        save_json(self.folder / "meta.json", result)
        return result


def _check_frame(frame, reply, first_tick):
    """Verify recorded values against the original response without accessing USB."""
    if not re.fullmatch("[0-9a-fA-F]{78}", reply):
        raise ValueError("回包长度无效")
    tick, data = acquisition._decode(bytes.fromhex(reply))
    if first_tick is None:
        first_tick = tick
    if abs((tick - first_tick) / 1000 - frame[0]) > 1e-9 or frame[3:] != [
        *data["a"],
        *data["w"],
        *data["m"],
        *data["rpy"],
        data["temp"],
    ]:
        raise ValueError("测量值或时间与原始回包不一致")
    return first_tick


def ingest(root, content, role, label, source="import"):
    """Accept SI or an exported frames.csv, preserving magnetic counts and source time."""
    rows = csv.reader(io.StringIO(content.lstrip("\ufeff")))
    fields = next(rows, [])
    full = fields == FRAME_HEADER
    if not full and fields not in (HEADER, HEADER + ["temperature"]):
        raise ValueError("请导入实验台完整记录 frames.csv 或标准六轴 SI 数据")
    stats = Stats()
    folder = create_folder(root)
    dest = folder / "samples.csv"
    raw = folder / "frames.csv"
    first_tick = None
    try:
        meta = header(role, source, folder, label)
        with dest.open("x", newline="") as output:
            writer = csv.writer(output, lineterminator="\n")
            writer.writerow(HEADER + ["temperature"] if full else fields)
            for i, row in enumerate(rows, 2):
                try:
                    if len(row) != len(fields):
                        raise ValueError
                    if full:
                        frame = list(map(float, row[:-1]))
                        if not all(math.isfinite(x) for x in frame) or any(
                            not x.is_integer() or not -32768 <= x <= 32767
                            for x in frame[9:12]
                        ):
                            raise ValueError
                        if bool(row[-1]) != bool(first_tick is not None) and i > 2:
                            raise ValueError("混合了真机和演示回包")
                        if not row[-1]:
                            # Exported demo frames have no Modbus reply.
                            meta["source"] = "demo"
                        else:
                            first_tick = _check_frame(frame, row[-1], first_tick)
                        v = [
                            frame[0],
                            *(a * G for a in frame[3:6]),
                            *map(math.radians, frame[6:9]),
                            frame[15],
                        ]
                    else:
                        v = list(map(float, row))
                    if not all(math.isfinite(x) for x in v):
                        raise ValueError
                    stats.add(
                        v[0],
                        [x / G for x in v[1:4]],
                        list(map(math.degrees, v[4:7])),
                        v[7] if len(v) == 8 else None,
                        guide=role in ("train", "test"),
                    )
                except (OverflowError, ValueError) as e:
                    detail = (
                        str(e) if full and str(e) else "有缺失、无效数值或时间戳倒退"
                    )
                    raise ValueError(f"第 {i} 行{detail}") from e
                writer.writerow(v)
        if stats.count < 2:
            raise ValueError("至少需要两帧数据")
        if full:
            with raw.open("x", newline="") as stream:
                stream.write(content.lstrip("\ufeff"))
        record = dict(meta, **stats.info(), status="ready", magnetic=full)
        save_json(folder / "meta.json", record)
        return record
    except Exception:
        dest.unlink(missing_ok=True)
        raw.unlink(missing_ok=True)
        folder.rmdir()
        raise


def fingerprint(path):
    # Ignore timestamp origin/format and optional temperature for duplicate checks.
    result = hashlib.sha256()
    with path.open() as f:
        next(f)
        for row in csv.reader(f):
            result.update(
                (",".join(format(float(v), ".10g") for v in row[1:7]) + "\n").encode()
            )
    return result.hexdigest()


def report(folder, meta):
    """A self-contained human-readable summary alongside all upstream outputs."""
    data = meta["result"]
    name = {
        "noise": "六轴静置分析",
        "drift": "静置温度与六轴趋势",
        "fit": "多姿态辨识与独立验证",
        "calibration": "标定实验与独立验证",
    }[meta["kind"]]
    lines = [f"# {name}", "", f"生成时间 {meta['created']}", ""]
    if meta["sim"]:
        lines += ["**演示或合成数据，结果只用于验证软件流程。**", ""]
    for rec in meta["inputs"]:
        lines.append(
            f"- {SOURCES[rec['source']]} · {rec['role']} · {rec['id']} · {rec['count']} 帧 · {rec['hz']:.2f} Hz"
        )
    if meta["kind"] == "calibration":
        from calibration import summary

        lines += summary(data)
    elif meta["kind"] == "drift":
        good = sum(p["stable"] for p in data["points"])
        lines += [
            "",
            f"稳定窗口 {good} / {len(data['points'])}，各窗口数据见 trend.csv。",
        ]
        for key, label in (
            ("temp", "温度变化 (℃)"),
            ("a", "加速度变化 XYZ (m/s²)"),
            ("w", "角速度变化 XYZ (rad/s)"),
        ):
            values = data["delta_" + key]
            if values is not None:
                if key == "temp":
                    values = [values]
                lines += ["", label + "　" + "，".join(f"{x:+.6g}" for x in values)]
    elif meta["kind"] == "noise":
        lines += [
            "",
            "加速度以 m/s² 计，角速度以 rad/s 计。",
            "",
            "| 轴 | 均值 | 标准差 | 最小 Allan 偏差 | 对应时间 (s) |",
            "|---|---:|---:|---:|---:|",
        ]
        for row in data["stats"]:
            lines.append(
                "| "
                + " | ".join(
                    str(row[k])
                    for k in ("axis", "mean", "stddev", "min_adev", "tau_at_min_s")
                )
                + " |"
            )
        lines += [
            "",
            "最小 Allan 偏差受记录时长和设备内部处理影响，不能直接等同于零偏不稳定性。",
        ]
    else:
        lines += [
            "",
            f"训练静止段 {data['train_rests']}，验证静止段 {data['test_rests']}。",
            "",
            "| RMSE | 数据 | 原始 | 仅扣偏 | 修正后 |",
            "|---|---|---:|---:|---:|",
        ]
        for metric, name in (("accel", "加速度模长 (m/s²)"), ("gyro", "终点倾角 (°)")):
            for key, phase in (("train", "训练"), ("test", "验证")):
                x = data[metric][key]
                lines.append(
                    f"| {name} | {phase} | {x['raw']:.6g} | {x.get('bias', '—')} | {x['corrected']:.6g} |"
                )
        lines += [
            "",
            "重力方向不能验证绝对航向。请确认训练和验证来自独立运动，结合验证集误差决定是否使用离线参数。",
        ]
    lines += [""] + [f"- {w}" for w in data.get("warnings", [])]
    lines += [
        "",
        "计算仅针对本地 CSV。未向设备写入参数。",
        "",
        "惯性工具从当前仓库的 imu 目录编译。算法基于 [Wheel Robotics SysID](https://github.com/ra1mj/sysid_wheel_robotics/tree/8d0f1dd6398ee8119f6a47cded90e8b2fcbb8d25)，构建时修正陀螺仪时间边界比较。六面与磁场拟合由 IMU Lab 实现。",
    ]
    (folder / "report.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    save_json(folder / "result.json", meta)
    with ZipFile(folder / "report.zip", "x", ZIP_DEFLATED) as archive:
        for p in sorted(folder.rglob("*")):
            if p.is_file() and p.suffix in {".csv", ".md", ".json", ".log", ".txt"}:
                archive.write(p, p.relative_to(folder))
    save_json(folder / "meta.json", meta)
