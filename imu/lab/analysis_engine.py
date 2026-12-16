"""Build the repository's IMU tools in a temporary tree for offline analysis."""

from __future__ import annotations

import csv
import filecmp
import hashlib
import math
import os
import platform
import random
import shutil
import subprocess
import tempfile
import threading
from pathlib import Path

_SOURCE = Path(__file__).resolve().parents[2]
_TOOLS = {
    "imu_id": ("main", "calibration", "io", "transitions", "static", "self"),
    "imu_noise": ("noise",),
    "imu_ellipsoid": ("ellipsoid",),
}
# Hash and stage the same small set of inputs, even if the data directory
# or the build cache lives inside the checkout.
_INPUTS = (
    "LICENSE",
    "common/csv.hpp",
    "imu/csv.hpp",
    "imu/imu.hpp",
    *(f"imu/{name}.cpp" for names in _TOOLS.values() for name in names),
)
_BUILD_LOCK = threading.Lock()

# Only the interval preflight in imu_id self changes. A 20 ms median admits
# both 10 and 30 ms, but subtracting binary64 seconds can miss either endpoint.
_ORIGINAL_INTERVALS = b"""  std::vector<double> times;
  for (size_t i = 1; i < rows.size(); i++)
    times.push_back(rows[i].time - rows[i - 1].time);
"""
_EXACT_INTERVALS = b"""  // Use integer-valued ns for comparison only when every timestamp
  // round-trips exactly. |t| <= 1e6 keeps 2*dt and 3*step below 2^53.
  const bool exactNs = std::all_of(rows.begin(), rows.end(), [](const Sample &s) {
    return std::abs(s.time) <= 1e6 && std::round(s.time * 1e9) / 1e9 == s.time;
  });
  const auto stamp = [exactNs](double t) {
    return exactNs ? std::round(t * 1e9) : t;
  };
  std::vector<double> times;
  for (size_t i = 1; i < rows.size(); i++)
    times.push_back(stamp(rows[i].time) - stamp(rows[i - 1].time));
"""


class AnalysisError(RuntimeError):
    """The log or the local analysis tools failed validation."""


def _cache_dir(cache: Path) -> Path:
    signature = hashlib.sha256(
        f"{platform.system()}-{platform.machine()}-c++17".encode()
    )
    signature.update(_ORIGINAL_INTERVALS)
    signature.update(_EXACT_INTERVALS)
    for name in _INPUTS:
        signature.update(name.encode())
        signature.update((_SOURCE / name).read_bytes())
    return cache / ("sysid-" + signature.hexdigest()[:16])


def _execute(command, timeout=120):
    try:
        return subprocess.run(
            command,
            check=False,
            capture_output=True,
            text=True,
            timeout=timeout,
            encoding="utf-8",
            errors="replace",
        )
    except subprocess.TimeoutExpired as exc:
        raise AnalysisError(f"{Path(command[0]).name} 超过 {timeout} 秒未完成") from exc
    except OSError as exc:
        raise AnalysisError(f"无法执行 {Path(command[0]).name}。{exc}") from exc


def build(cache: Path) -> None:
    """Build once, outside the source tree. Never expose a partial executable."""
    root = _cache_dir(cache)
    with _BUILD_LOCK:
        if (
            all(
                (root / name).is_file() and os.access(root / name, os.X_OK)
                for name in _TOOLS
            )
            and (root / "LICENSE").is_file()
        ):
            return
        compiler = shutil.which("c++")
        if not compiler:
            raise AnalysisError("未找到 C++17 编译器。macOS 请安装 Xcode 命令行工具。")
        root.mkdir(parents=True, exist_ok=True)
        with tempfile.TemporaryDirectory(dir=cache) as staging:
            stage = Path(staging)
            for name in _INPUTS:
                target = stage / name
                target.parent.mkdir(parents=True, exist_ok=True)
                shutil.copyfile(_SOURCE / name, target)
            imu = stage / "imu"
            gyro = imu / "self.cpp"
            source = gyro.read_bytes()
            if source.count(_ORIGINAL_INTERVALS) != 1:
                raise AnalysisError("上游时间检查代码已变更，请复核构建时的边界修正。")
            gyro.write_bytes(source.replace(_ORIGINAL_INTERVALS, _EXACT_INTERVALS))
            for tool, names in _TOOLS.items():
                files = [imu / (n + ".cpp") for n in names]
                run = _execute(
                    [compiler, "-std=c++17", "-O2", *files, "-o", stage / tool]
                )
                if run.returncode:
                    raise AnalysisError(
                        f"{tool} 编译失败，请检查 C++17 工具链。{run.stderr[:1000]}"
                    )
            for name in (*_TOOLS, "LICENSE"):
                (stage / name).replace(root / name)


_HINTS = (
    ("at least 64", "静置记录至少要有 64 帧。"),
    ("regular sampling", "采样间隔超出均值的 ±1%，请重新采集连续等间隔记录。"),
    (
        "not sufficiently stationary",
        "检测到运动或单位错误，请在无振动台面静置，并核对 SI 单位。",
    ),
    ("no static windows", "未找到至少 1 秒的静止段。每次放稳 2–4 秒，保留转动过程。"),
    ("need >=12", "训练至少需要 12 个分散的静止朝向。建议采集 24 个，包含斜放。"),
    ("rank deficient", "朝向分布不足。请增加不同的斜向姿态，避免只重复六面。"),
    ("both signs", "请分别覆盖每根轴的正、负两个方向。"),
    ("static means", "静止均值不符合范围，请检查单位、重力分量和静止状态。"),
    ("gap or irregular", "出现采样缺口。连续翻转的时间步须为中位数的 0.5–1.5 倍。"),
    ("need 8 train", "校正后至少要检测到 8 个训练静止段和 3 个独立验证静止段。"),
    ("identical", "训练与验证的六轴读数相同，请选两段独立采集的记录。"),
    ("gravity direction", "请在相邻静止段间大幅改变倾斜方向。"),
    ("rotation", "请交替绕三个轴旋转，避免仅水平转圈。"),
    ("weakly observable", "三轴激励不足，请增加不同转轴的翻转。"),
    ("angular step", "相邻采样转角过大，请降低转速并核对采样率、量程和单位。"),
    ("accelerometer calibration", "请检查加速度单位和校正效果。"),
    ("gyro scale", "陀螺增益到达边界，请检查角速度单位和轴对齐。"),
    ("training gravity", "训练终点误差过大，请检查时间同步、单位和安装轴。"),
    ("timestamps", "时间戳必须严格递增。"),
    ("expected time,", "请使用 time,ax,ay,az,gx,gy,gz 表头，可追加 temperature。"),
)


def _run(tools: Path, name: str, *args, save: Path | None = None) -> str:
    run = _execute([tools / name, *args])
    if run.returncode:
        error = run.stderr.strip()[:1000]
        hint = next(
            (msg for pattern, msg in _HINTS if pattern in error),
            "请检查记录格式、采集完整性和 SI 单位。",
        )
        raise AnalysisError(f"{hint} {error}")
    if save is not None:
        save.write_text(run.stdout, encoding="utf-8")
    return run.stderr


def _rows(path: Path):
    with path.open(encoding="utf-8", newline="") as stream:
        return list(csv.DictReader(stream))


def _finite(cell: str) -> float:
    value = float(cell)
    if not math.isfinite(value):
        raise AnalysisError("计算出现非有限值，请检查数据单位、范围与有效性。")
    return value


def _reserve(out: Path, names: tuple[str, ...]) -> None:
    """Each job owns a fresh directory; never overwrite an older CSV or input."""
    out.mkdir(parents=True, exist_ok=True)
    for name in names:
        if os.path.lexists(out / name):
            raise AnalysisError(f"输出文件 {name} 已存在，请使用新的结果目录。")


def noise(cache: Path, samples: Path, out: Path) -> dict:
    """Use every supplied row, without interpolation, re-timing or trimming."""
    _reserve(out, ("stats.csv", "allan.csv"))
    build(cache)
    stats, allan = out / "stats.csv", out / "allan.csv"
    info = _run(_cache_dir(cache), "imu_noise", samples, "--stats", stats, save=allan)
    axes = [
        {k: v if k == "axis" else (_finite(v) if v else None) for k, v in row.items()}
        for row in _rows(stats)
    ]
    series = [
        {k: int(v) if k == "windows" else _finite(v) for k, v in row.items()}
        for row in _rows(allan)
    ]
    warnings = []
    if "changing temperature" in info:
        warnings.append("温差超过 1 ℃，未补偿温漂。")
    constant = [axis["axis"] for axis in axes if axis["stddev"] == 0]
    if constant:
        warnings.append(
            "、".join(constant) + " 输出恒定，无法从这些通道推断传感器底噪。"
        )
    warnings.append("最小 Allan 偏差只覆盖本记录的时间尺度，不能直接当作零偏不稳定性。")
    return {"stats": axes, "allan": series, "warnings": warnings}


def fit(cache: Path, train: Path, test: Path, out: Path) -> dict:
    """Fit on training observations only and score on a separate continuous log."""
    if train.samefile(test) or filecmp.cmp(train, test, shallow=False):
        raise AnalysisError("训练与验证记录相同，请选择两段独立采集的数据。")
    _reserve(
        out,
        (
            "train_means.csv",
            "train_poses.csv",
            "test_means.csv",
            "test_poses.csv",
            "train_accel.csv",
            "test_accel.csv",
            "accel_profile.csv",
            "gyro_profile.csv",
            "accel_metrics.csv",
            "gyro_metrics.csv",
            "corrected.csv",
        ),
    )
    build(cache)
    tools = _cache_dir(cache)
    accel_profile = out / "accel_profile.csv"
    gyro_profile = out / "gyro_profile.csv"
    accel_metrics = out / "accel_metrics.csv"
    gyro_metrics = out / "gyro_metrics.csv"
    inputs = {"train": train, "test": test}
    for split, source in inputs.items():
        _run(
            tools,
            "imu_id",
            "detect",
            source,
            out / f"{split}_means.csv",
            save=out / f"{split}_poses.csv",
        )
    _run(
        tools,
        "imu_ellipsoid",
        "fit",
        out / "train_means.csv",
        out / "test_means.csv",
        accel_profile,
        save=accel_metrics,
    )
    for split, source in inputs.items():
        _run(
            tools,
            "imu_ellipsoid",
            "apply",
            accel_profile,
            source,
            out / f"{split}_accel.csv",
        )
    _run(
        tools,
        "imu_id",
        "self",
        out / "train_accel.csv",
        out / "test_accel.csv",
        gyro_profile,
        save=gyro_metrics,
    )
    _run(
        tools,
        "imu_id",
        "apply",
        gyro_profile,
        out / "test_accel.csv",
        out / "corrected.csv",
    )

    accel = {
        row["split"]: {
            k: _finite(row[k + "_norm_rmse_m_s2"]) for k in ("raw", "corrected")
        }
        for row in _rows(accel_metrics)
    }
    gyro = {}
    rests = {}
    for row in _rows(gyro_metrics):
        split = row["split"]
        rests[split] = int(row["rests"])
        gyro[split] = {
            "raw": _finite(row["raw_rmse_deg"]),
            "bias": _finite(row["bias_only_rmse_deg"]),
            "corrected": _finite(row["corrected_rmse_deg"]),
        }
    warnings = []
    if accel["test"]["corrected"] >= accel["test"]["raw"]:
        warnings.append("验证集的加速度模长误差没有下降。")
    for split, label in (("train", "训练"), ("test", "验证")):
        metrics = gyro[split]
        if metrics["corrected"] >= metrics["bias"]:
            warnings.append(f"{label}集倾角误差未优于仅扣除零偏的结果。")
    if gyro["test"]["corrected"] >= gyro["test"]["raw"]:
        warnings.append("验证集的终点倾角误差未优于原始陀螺输出。")
    return {
        "train_rests": rests["train"],
        "test_rests": rests["test"],
        "accel": accel,
        "gyro": gyro,
        "warnings": warnings,
    }


# Synthetic examples: smooth great-circle rotations about a fixed sensor center.
# In body coordinates the gravity reference obeys dv/dt = -omega cross v.
def _motions(count: int, seed: int):
    rng = random.Random(seed)
    directions = []
    for i in range(count):
        z = 1 - 2 * (i + 0.5) / count
        angle = i * math.pi * (3 - math.sqrt(5)) + seed
        radius = math.sqrt(1 - z * z)
        directions.append((radius * math.cos(angle), radius * math.sin(angle), z))
    rng.shuffle(directions)
    for i, a in enumerate(directions):
        for _ in range(125):
            yield a, (0, 0, 0)
        if i + 1 == count:
            break
        b = directions[i + 1]
        axis = (
            b[1] * a[2] - b[2] * a[1],
            b[2] * a[0] - b[0] * a[2],
            b[0] * a[1] - b[1] * a[0],
        )
        sine = math.hypot(*axis)
        angle = math.atan2(sine, sum(x * y for x, y in zip(a, b)))
        steps = rng.randrange(55, 86)
        for k in range(steps):
            p = 0.5 * (1 - math.cos(math.pi * k / steps))
            q = 0.5 * (1 - math.cos(math.pi * (k + 1) / steps))
            direction = tuple(
                (x * math.sin((1 - p) * angle) + y * math.sin(p * angle)) / sine
                for x, y in zip(a, b)
            )
            omega = tuple(50 * angle * (q - p) * x / sine for x in axis)
            yield direction, omega


def examples(out: Path) -> None:
    """Three deterministic SI fixtures, independent motions and measurement noise."""
    out.mkdir(parents=True, exist_ok=True)
    for name, count, seed in (("train", 24, 17), ("test", 10, 31), ("static", 0, 47)):
        rng = random.Random(seed + 110)
        frames = _motions(count, seed) if count else [((0, 0, 1), (0, 0, 0))] * 4096
        with (out / f"{name}.csv").open("x", encoding="utf-8", newline="") as stream:
            writer = csv.writer(stream, lineterminator="\n")
            writer.writerow(["time", "ax", "ay", "az", "gx", "gy", "gz", "temperature"])
            for i, ((x, y, z), omega) in enumerate(frames):
                force = (
                    1.025 * x + 0.006 * y,
                    0.006 * x + 0.984 * y - 0.008 * z,
                    -0.008 * y + 1.012 * z,
                )
                a = [
                    9.80665 * v + b + rng.gauss(0, 0.005)
                    for v, b in zip(force, (0.12, -0.08, 0.09))
                ]
                w = [
                    v * g + b + rng.gauss(0, 0.0006)
                    for v, g, b in zip(
                        omega, (1.035, 0.974, 1.018), (0.008, -0.01, 0.006)
                    )
                ]
                writer.writerow([i / 50, *a, *w, round(27 + rng.gauss(0, 0.03), 3)])
