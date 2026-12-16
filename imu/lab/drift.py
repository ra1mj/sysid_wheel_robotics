"""Window means of an SI recording. No retiming, fitting or device access."""

import csv
import math
from pathlib import Path

_HEADER = ["time", "ax", "ay", "az", "gx", "gy", "gz"]


def _samples(path):
    with path.open(encoding="utf-8-sig", newline="") as stream:
        reader = csv.reader(stream)
        fields = next(reader, [])
        if fields not in (_HEADER, _HEADER + ["temperature"]):
            raise ValueError("请使用六轴 SI 记录，可附 temperature 列")
        previous = -math.inf
        for i, row in enumerate(reader, 2):
            try:
                values = list(map(float, row))
                if (
                    len(values) != len(fields)
                    or not all(map(math.isfinite, values))
                    or values[0] <= previous
                ):
                    raise ValueError
            except ValueError as exc:
                raise ValueError(f"第 {i} 行数值无效或时间戳未严格递增") from exc
            previous = values[0]
            yield values


class _Window:
    def __init__(self):
        self.count = 0
        self.gap = 0

    def add(self, row):
        if self.count == 0:
            self.first = row[0]
            self.mean, self.lo, self.hi = row.copy(), row.copy(), row.copy()
        else:
            self.gap = max(self.gap, row[0] - self.last)
            for k, v in enumerate(row):
                self.mean[k] += (v - self.mean[k]) / (self.count + 1)
                self.lo[k] = min(self.lo[k], v)
                self.hi[k] = max(self.hi[k], v)
        self.last = row[0]
        self.count += 1

    def point(self, width):
        a, w = self.mean[1:4], self.mean[4:7]
        # Conservative motion screen. Axis ranges bound vector excursions.
        stable = (
            self.count >= 5
            and self.last - self.first >= max(0.2, 0.5 * width)
            and self.gap <= 0.5 * width
            and abs(math.hypot(*a) - 9.80665) < 0.5
            and math.hypot(*w) < 0.05
            and math.dist(self.lo[1:4], self.hi[1:4]) < 0.35
            and math.dist(self.lo[4:7], self.hi[4:7]) < 0.05
        )
        return {
            "t": self.mean[0],
            "temp": self.mean[7] if len(self.mean) == 8 else None,
            "a": a,
            "w": w,
            "stable": stable,
        }


def inspect(path: Path) -> dict:
    """Two streaming passes bound memory to 120 windows even for long logs."""
    count = 0
    for count, row in enumerate(_samples(path), 1):
        if count == 1:
            origin = row[0]
        end = row[0]
    if count == 0:
        raise ValueError("缺少六轴数据")
    duration = end - origin
    bins = min(120, max(1, count // 5), max(20, round(duration / 2)))
    width = duration / bins
    windows = [_Window() for _ in range(bins)]
    for row in _samples(path):
        row[0] -= origin
        index = min(int(row[0] / width), bins - 1) if width else 0
        windows[index].add(row)
    points = [w.point(width) for w in windows if w.count]
    valid = [p for p in points if p["stable"]]
    warnings = []
    result = {
        "points": points,
        "delta_temp": None,
        "delta_a": None,
        "delta_w": None,
        "warnings": warnings,
    }
    if points[0]["temp"] is None:
        warnings.append("记录没有温度列，只能查看六轴随时间的变化。")
    if duration < 60:
        warnings.append("记录不足 1 分钟，只能观察短时变化。")
    if len(valid) < bins:
        warnings.append(
            "检测到运动、采样缺口或样本不足，计算首尾差时已排除不稳定窗口。"
        )
    if len(valid) < 2:
        warnings.append("稳定窗口不足两个，无法计算初末差。请保持同一姿态连续静置。")
        return result
    start, finish = valid[0], valid[-1]
    for key in ("a", "w"):
        result["delta_" + key] = [b - a for a, b in zip(start[key], finish[key])]
    if start["temp"] is not None:
        result["delta_temp"] = finish["temp"] - start["temp"]
        if abs(result["delta_temp"]) < 3:
            warnings.append("首末稳定窗温差不足 3 ℃，难以判断温度关联。")
    unit = [[x / math.hypot(*p["a"]) for x in p["a"]] for p in valid]
    if any(math.dist(unit[0], v) > 2 * math.sin(math.radians(0.5)) for v in unit[1:]):
        warnings.append("稳定窗间的重力方向变化超过 1°，姿态变化可能混入差值。")
    if all(w.lo[4:7] == w.hi[4:7] == windows[0].lo[4:7] for w in windows if w.count):
        warnings.append("三轴角速度输出恒定，无法据此判断陀螺仪的真实漂移。")
    warnings.append(
        "初末差取最后与最早稳定窗均值之差。慢速运动、时间和温度影响可能混杂，不能据此确定温度系数。"
    )
    return result
