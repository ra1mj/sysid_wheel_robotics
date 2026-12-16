"""Compare accelerometer models on identical rests, then score gyro transitions.

All fitting uses the training stream. The validation stream never determines
which accelerometer model is used to provide the gyro gravity references.
"""

from __future__ import annotations

import csv
import math
import statistics
import tempfile
from pathlib import Path

import analysis_engine as engine
from storage import G, fingerprint

FACE_DEG = 5
MIN_SEPARATION_DEG = 10
_ACCELS = ("six", "ellipsoid")
_PROFILE = ("gravity", "bx", "by", "bz", "cxx", "cyy", "czz", "cxy", "cxz", "cyz")


def _rests(tools, source, dest, label):
    try:
        engine._run(tools, "imu_id", "detect", source, dest)
    except engine.AnalysisError as exc:
        raise ValueError(f"{label}记录未通过静止段检查。{exc}") from exc
    return [
        tuple(engine._finite(row[k]) for k in ("time", "ax", "ay", "az"))
        for row in engine._rows(dest)
    ]


def _check_validation(rests):
    # Only a coverage check. Keep every detected segment for the common score.
    directions = []
    chord = 2 * math.sin(math.radians(MIN_SEPARATION_DEG) / 2)
    for _, *a in rests:
        length = math.hypot(*a)
        unit = [v / length for v in a]
        if all(math.dist(unit, other) >= chord for other in directions):
            directions.append(unit)
            if len(directions) == 3:
                return
    raise ValueError(
        f"验证记录至少需要 3 个相距 {MIN_SEPARATION_DEG}° 以上的静止方向。请另录一轮翻转，每次放稳 2–4 秒。"
    )


def _faces(rests):
    groups = {sign + axis: [] for axis in "XYZ" for sign in "+-"}
    for _, *a in rests:
        i = max(range(3), key=lambda j: abs(a[j]))
        if abs(a[i]) >= math.cos(math.radians(FACE_DEG)) * math.hypot(*a):
            face = ("+" if a[i] > 0 else "-") + "XYZ"[i]
            groups[face].append(a[i])
    return groups


def _fit_six(groups, profile):
    missing = [name for name, values in groups.items() if not values]
    if missing:
        raise ValueError(
            f"训练缺少 {'、'.join(missing)} 面。请使各面朝向与对应轴的夹角不超过 {FACE_DEG}°。"
        )
    bias, scale = [], []
    for axis in "XYZ":
        pos = statistics.median(groups["+" + axis])
        neg = statistics.median(groups["-" + axis])
        bias.append((pos + neg) / 2)
        scale.append((pos - neg) / (2 * G))
    # Reuse imu_ellipsoid apply for the diagonal case. CSV stores the
    # correction matrix, i.e. the inverse of the reported sensor gain.
    with profile.open("x", newline="") as f:
        writer = csv.writer(f, lineterminator="\n")
        writer.writerow(_PROFILE)
        writer.writerow([G, *bias, *(1 / k for k in scale), 0, 0, 0])
    return {"bias": bias, "scale": scale}


def _fit_ellipsoid(tools, work, profile):
    engine._run(
        tools,
        "imu_ellipsoid",
        "fit",
        work / "train_means.csv",
        work / "test_means.csv",
        profile,
    )
    row = engine._rows(profile)[0]
    _, bx, by, bz, xx, yy, zz, xy, xz, yz = (engine._finite(row[k]) for k in _PROFILE)
    return {
        "bias": [bx, by, bz],
        "matrix": [[xx, xy, xz], [xy, yy, yz], [xz, yz, zz]],
    }


def _residuals(rests, model=None):
    for _, *a in rests:
        if model:
            centered = [v - b for v, b in zip(a, model["bias"])]
            if "scale" in model:
                a = [x / k for x, k in zip(centered, model["scale"])]
            else:
                a = [
                    sum(x * k for x, k in zip(centered, row)) for row in model["matrix"]
                ]
        yield math.hypot(*a) - G


def _rmse(residuals):
    return math.sqrt(statistics.fmean(v * v for v in residuals))


def _fit_gyro(tools, train, work, accel):
    train_a = work / "train_accel.csv"
    test_a = work / f"{accel}_corrected.csv"
    profile = work / "gyro_profile.csv"
    metrics = work / "gyro_metrics.csv"
    engine._run(
        tools, "imu_ellipsoid", "apply", work / f"{accel}_profile.csv", train, train_a
    )
    engine._run(tools, "imu_id", "self", train_a, test_a, profile, save=metrics)
    engine._run(tools, "imu_id", "apply", profile, test_a, work / "gyro_corrected.csv")
    with profile.open() as stream:
        next(stream)  # imu_v1 metadata
        next(stream)
        axes = {row["axis"]: row for row in csv.DictReader(stream)}
    held = next(row for row in engine._rows(metrics) if row["split"] == "test")
    scores = {
        name: engine._finite(held[name + "_rmse_deg"])
        for name in ("raw", "bias_only", "corrected")
    }
    warnings = []
    if scores["corrected"] >= scores["bias_only"]:
        warnings.append("验证集终点倾角误差未优于只扣除零偏。")
    if scores["corrected"] >= scores["raw"]:
        warnings.append("验证集终点倾角误差未优于原始角速度。")
    return {
        **scores,
        "bias": [engine._finite(axes["g" + k]["bias"]) for k in "xyz"],
        "scale": [engine._finite(axes["g" + k]["k" + k]) for k in "xyz"],
        "accel_method": accel,
        "test_rests": int(held["rests"]),
        "warnings": warnings,
    }


def _compare(tools, train, test, work, methods):
    training = _rests(tools, train, work / "train_means.csv", "训练")
    validation = _rests(tools, test, work / "test_means.csv", "验证")
    _check_validation(validation)
    groups = _faces(training)
    errors = {}
    result = {
        "train_rests": len(training),
        "test_rests": len(validation),
        "faces": {face: len(values) for face, values in groups.items()},
        "errors": errors,
    }
    exports = ["train_means.csv", "test_means.csv"]
    residuals = {"raw": list(_residuals(validation))}
    gyro_reference = None
    for key in ("ellipsoid", "six"):
        needed = "gyro" in methods and gyro_reference is None
        if key not in methods and not needed:
            continue
        profile = work / f"{key}_profile.csv"
        corrected = work / f"{key}_corrected.csv"
        try:
            model = (
                _fit_six(groups, profile)
                if key == "six"
                else _fit_ellipsoid(tools, work, profile)
            )
            # Commit to the first fit (ellipsoid preferred) before applying
            # it to validation samples, including when held-out checks fail.
            if needed:
                gyro_reference = key
            engine._run(tools, "imu_ellipsoid", "apply", profile, test, corrected)
        except (engine.AnalysisError, ValueError) as exc:
            if key in methods:
                errors[key] = str(exc)
            continue
        residuals[key] = list(_residuals(validation, model))
        if key in methods:
            raw, fixed = _rmse(residuals["raw"]), _rmse(residuals[key])
            result[key] = {
                **model,
                "raw": raw,
                "corrected": fixed,
                "warnings": ["验证集重力模长误差未下降。"] if fixed >= raw else [],
            }
            exports.extend([profile.name, corrected.name])
    if "gyro" in methods:
        if gyro_reference is None:
            errors["gyro"] = "需要可用的加速度模型。请覆盖六面，另加多组不同斜向。"
        elif gyro_reference not in residuals:
            errors["gyro"] = "无法在验证集上应用已拟合的加速度模型。"
        else:
            try:
                result["gyro"] = _fit_gyro(tools, train, work, gyro_reference)
                exports.extend(
                    ["gyro_metrics.csv", "gyro_profile.csv", "gyro_corrected.csv"]
                )
                if gyro_reference not in methods:
                    exports.append(f"{gyro_reference}_profile.csv")
            except engine.AnalysisError as exc:
                errors["gyro"] = str(exc)

    models = [k for k in _ACCELS if k in result]
    if models:
        cols = ["raw", *models]
        with (work / "accel_validation.csv").open("x", newline="") as stream:
            writer = csv.writer(stream, lineterminator="\n")
            writer.writerow(["time", *(f"{k}_norm_error_m_s2" for k in cols)])
            for i, row in enumerate(validation):
                writer.writerow([row[0], *(residuals[k][i] for k in cols)])
        exports.append("accel_validation.csv")
    return result, exports


def analyze(
    cache: Path, train: Path, test: Path, out: Path, methods: list[str]
) -> dict:
    """Return per-method results or errors. Only publish completed model files."""
    if not methods or set(methods) - {*_ACCELS, "gyro"}:
        raise ValueError("请选择六面法、椭球法或陀螺仪自标定。")
    if train.samefile(test) or fingerprint(train) == fingerprint(test):
        raise ValueError("两段六轴数据相同，请另录一段独立验证记录。")
    out.mkdir(parents=True, exist_ok=True)
    try:
        engine.build(cache)
        with tempfile.TemporaryDirectory(dir=out) as folder:
            work = Path(folder)
            result, exports = _compare(
                engine._cache_dir(cache), train, test, work, methods
            )
            engine._reserve(out, tuple(exports))
            for name in exports:
                (work / name).rename(out / name)
            return result
    except engine.AnalysisError as exc:
        raise ValueError(str(exc)) from exc
