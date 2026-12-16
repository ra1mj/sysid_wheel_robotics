"""Offline hard-/soft-iron fits in raw sensor counts, scored on another run.

All three models map a constant field to a unit sphere. The symmetric
positive-definite square root fixes the arbitrary rotation of an ellipsoid
fit. A norm-only experiment cannot establish heading or field strength.
"""

import csv
import math
from pathlib import Path

import numpy as np

_FIELDS = ("time", "mx_raw", "my_raw", "mz_raw")
_PROFILE = "mag_profile.csv"
_CORRECTED = "mag_corrected.csv"


def _load(folder, label, minimum):
    path = folder / "frames.csv"
    missing = f"{label}记录缺少三轴磁场原始计数，请使用含磁场数据的记录"
    if not path.is_file():
        raise ValueError(missing)

    def values():
        previous = -math.inf
        with path.open(encoding="utf-8-sig", newline="") as source:
            rows = csv.reader(source)
            header = next(rows, [])
            if any(header.count(key) != 1 for key in _FIELDS):
                raise ValueError(missing)
            indices = [header.index(key) for key in _FIELDS]
            for i, row in enumerate(rows, 2):
                try:
                    sample = [float(row[j]) for j in indices]
                except (IndexError, ValueError) as exc:
                    raise ValueError(f"{label}第 {i} 行磁场或时间无效") from exc
                if not all(map(math.isfinite, sample)) or sample[0] <= previous:
                    raise ValueError(f"{label}第 {i} 行磁场非有限或时间戳未严格递增")
                if any(x <= -32768 or x >= 32767 for x in sample[1:]):
                    raise ValueError(f"{label}第 {i} 行磁场饱和或越界，请远离强磁源")
                previous = sample[0]
                yield from sample

    data = np.fromiter(values(), dtype=float).reshape(-1, 4)
    if len(data) < minimum:
        raise ValueError(f"磁场{label}至少需要 {minimum} 帧，请绕三个轴连续转动")
    return data


def _norm(x):
    return np.linalg.norm(x, axis=1)


def _solve(design, target):
    solution, _, rank, singular = np.linalg.lstsq(design, target, rcond=None)
    if rank < design.shape[1] or singular[-1] < singular[0] / 100:
        raise ValueError("磁场训练方向不足，请增加不同斜向，避免只绕单轴旋转")
    return solution


def _ellipsoid(x):
    # x.Q.x + 2 h.x = 1, fitted in centered, dimensionless coordinates.
    a, b, c = x.T
    design = np.column_stack(
        (a * a, b * b, c * c, 2 * a * b, 2 * a * c, 2 * b * c, 2 * a, 2 * b, 2 * c)
    )
    weight = np.ones(len(x))
    for _ in range(8):
        params = _solve(design * weight[:, None], weight)
        xx, yy, zz, xy, xz, yz = params[:6]
        q = np.array([[xx, xy, xz], [xy, yy, yz], [xz, yz, zz]])
        eigen, axes = np.linalg.eigh(q)
        if eigen[0] <= 0 or eigen[-1] > 16 * eigen[0]:
            raise ValueError("未得到稳定的正定磁场椭球，请远离磁干扰并覆盖更多方向")
        center = np.linalg.solve(q, -params[6:])
        matrix = (axes * np.sqrt(eigen / (1 + center @ q @ center))) @ axes.T
        # Reduce algebraic leverage of large radii and isolated magnetic spikes.
        radius = _norm((x - center) @ matrix.T)
        error = radius - 1
        cutoff = max(0.005, 2.5 * np.median(np.abs(error)))
        weight = 1 / ((1 + radius) * np.sqrt(1 + (error / cutoff) ** 2))
    return center, matrix


def _fit(train):
    # Bound the fit cost on long recordings. Every frame remains in the scores.
    sample = train[np.linspace(0, len(train) - 1, min(len(train), 16000), dtype=int)]
    origin = np.percentile(sample, [1, 99], axis=0).mean(axis=0)
    scale = float(np.median(_norm(sample - origin)))
    if scale < max(1e-8, 0.05 * np.linalg.norm(origin)):
        raise ValueError("磁场训练记录缺少变化，请翻转设备并覆盖各方向")
    x = (sample - origin) / scale
    x = x[_norm(x) <= 2.5]
    if len(x) < 0.9 * len(sample):
        raise ValueError("磁场训练离群点过多，请远离磁干扰并重新采集")

    # Hard-iron-only baseline fit, independent of the ellipsoid solution.
    sphere = _solve(np.column_stack((2 * x, np.ones(len(x)))), (x * x).sum(axis=1))
    sphere_bias = origin + scale * sphere[:3]
    sphere_radius = float(_norm(x - sphere[:3]).mean() * scale)
    center, matrix = _ellipsoid(x)
    return {
        "raw_radius": float(_norm(train).mean()),
        "sphere_radius": sphere_radius,
        "sphere_bias": sphere_bias.tolist(),
        "bias": (origin + scale * center).tolist(),
        "matrix": (matrix / scale).tolist(),
        "condition": float(np.linalg.cond(matrix)),
    }


def _apply(m, model):
    return (
        m / model["raw_radius"],
        (m - model["sphere_bias"]) / model["sphere_radius"],
        (m - model["bias"]) @ np.asarray(model["matrix"]).T,
    )


def _coverage(vectors, label, minimum):
    length = _norm(vectors)
    valid = length > 1e-8
    directions = vectors[valid] / length[valid, None]
    message = f"磁场{label}方向覆盖不足，请绕三轴转动，包含正反面及斜向"
    if len(directions) < len(vectors) * 0.9:
        raise ValueError(message)
    spread = np.linalg.eigvalsh(np.cov(directions.T))
    if spread[0] < 0.015:
        raise ValueError(message)
    # A handful of spikes alone must not establish opposite-axis coverage.
    required = max(2, math.ceil(len(vectors) * 0.005))
    polarities = np.vstack(((directions > 0.45).sum(0), (directions < -0.45).sum(0)))
    covered = int(np.sum(polarities >= required))
    if covered < minimum:
        raise ValueError(f"{message}（当前 {covered}/6）")
    return covered


def _metrics(vectors):
    return {
        key: float(100 * np.sqrt(np.mean((_norm(value) - 1) ** 2)))
        for key, value in zip(("raw", "sphere", "corrected"), vectors)
    }


def _export(out, model, data, vectors):
    with (out / _PROFILE).open("x", newline="") as dest:
        writer = csv.writer(dest)
        writer.writerow(
            [
                "axis",
                "bias_counts",
                "c_x",
                "c_y",
                "c_z",
                "sphere_bias_counts",
                "sphere_radius_counts",
                "raw_radius_counts",
            ]
        )
        for i, axis in enumerate("xyz"):
            writer.writerow(
                [
                    axis,
                    model["bias"][i],
                    *model["matrix"][i],
                    model["sphere_bias"][i],
                    model["sphere_radius"],
                    model["raw_radius"],
                ]
            )
    with (out / _CORRECTED).open("x", newline="") as dest:
        writer = csv.writer(dest)
        writer.writerow(
            [
                *_FIELDS,
                "mx_unit",
                "my_unit",
                "mz_unit",
                "raw_norm",
                "sphere_norm",
                "corrected_norm",
            ]
        )
        raw, sphere, fixed = vectors
        for row, v, r, s, c in zip(
            data, fixed, _norm(raw), _norm(sphere), _norm(fixed)
        ):
            writer.writerow([*row, *v, r, s, c])


def analyze(train: Path, test: Path, out: Path) -> dict:
    """Fit training counts only. Score all validation samples without re-scaling."""
    if any((out / name).exists() for name in (_PROFILE, _CORRECTED)):
        raise ValueError("磁场结果文件已存在，请使用新的结果目录")
    a = _load(train, "训练", 120)[:, 1:]
    data = _load(test, "验证", 60)
    b = data[:, 1:]
    if len(a) == len(b) and np.array_equal(a[np.lexsort(a.T)], b[np.lexsort(b.T)]):
        raise ValueError("磁场训练和验证样本相同，请另录一段独立动作")
    try:
        model = _fit(a)
        training = _apply(a, model)
        errors = np.abs(_norm(training[2]) - 1)
        inliers = errors <= 0.08
        if inliers.mean() < 0.9 or np.median(errors) > 0.03:
            raise ValueError("训练磁场变化过大，椭球残差过高，请在磁场稳定的位置重录")
        n_train = _coverage(training[2][inliers], "训练", 6)
        validation = _apply(b, model)
        n_test = _coverage(validation[2], "验证", 4)
    except np.linalg.LinAlgError as exc:
        raise ValueError("磁场矩阵求解失败，请增加三维方向覆盖") from exc

    scores = _metrics(validation)
    warnings = []
    if scores["corrected"] >= min(scores["raw"], scores["sphere"]):
        warnings.append("验证集椭球修正未同时优于原始和仅硬铁结果。")
    if scores["corrected"] > 5:
        warnings.append("验证集磁场相对误差超过 5%，请排查环境磁干扰。")
    if n_test < 6:
        warnings.append("磁场验证方向未覆盖全部六个方向，建议补充翻转。")
    if not inliers.all():
        warnings.append(
            f"训练集有 {int((~inliers).sum())} 帧残差超过 8%，评分仍保留全部样本。"
        )
    index = np.linspace(0, len(b) - 1, min(480, len(b)), dtype=int)
    points = [
        {"raw": validation[0][i].tolist(), "corrected": validation[2][i].tolist()}
        for i in index
    ]
    _export(out, model, data, validation)
    return {
        **model,
        **scores,
        **{"train_" + k: v for k, v in _metrics(training).items()},
        "train_count": len(a),
        "test_count": len(b),
        "train_coverage": n_train,
        "test_coverage": n_test,
        "points": points,
        "warnings": warnings,
    }
