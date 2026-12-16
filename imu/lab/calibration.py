"""Offline, held-out measurements for the WT931C calibration workbench."""

import csv
import tempfile
from pathlib import Path

import acquisition
from storage import Recording, entries

NAMES = {
    "six": "六面法",
    "ellipsoid": "加速度计椭球拟合",
    "gyro": "陀螺仪自标定",
    "mag": "磁力计标定",
}
FIXTURE = "nine-axis-v1"


def examples(root):
    """Run two different, time-coherent motion sequences through the capture pipeline."""
    ready = {
        m["role"]: m["id"]
        for m in entries(root)
        if m.get("fixture") == FIXTURE and m["status"] == "ready"
    }
    for role, n, mode in (("train", 24, "demo"), ("test", 10, "demo_test")):
        if role in ready:
            continue
        label = "九轴样例 · " + ("训练" if role == "train" else "验证")
        rec = Recording(root, role, "example", 0, label)
        rec.meta["fixture"] = FIXTURE
        try:
            # End in a stable pose, before the next 80-frame transition.
            for i in range(n * 240 - 80):
                rec.add(acquisition.demo_frame(i, mode))
        except Exception:
            rec.finish("样例生成中断")
            raise
        ready[role] = rec.finish()["id"]
    return ready


def _mag(train, test, out):
    import magnetic

    return magnetic.analyze(train, test, out)


def _inertial(cache, train, test, out, methods):
    import inertial

    return inertial.analyze(cache, train, test, out, methods)


def compare(cache, train, test, out, methods):
    if (
        not isinstance(methods, list)
        or not methods
        or any(not isinstance(m, str) or m not in NAMES for m in methods)
        or len(set(methods)) != len(methods)
    ):
        raise ValueError("请选择一种或多种标定算法，每种只选一次。")
    chosen = [m for m in NAMES if m in methods]
    result = {"methods": chosen, "errors": {}}
    # A poor magnetic environment must not prevent the inertial comparison
    # (and vice versa). Only publish files from completed computations.
    for batch in (
        [k for k in chosen if k != "mag"],
        ["mag"] if "mag" in chosen else [],
    ):
        if not batch:
            continue
        with tempfile.TemporaryDirectory(dir=out) as work:
            dest = Path(work)
            try:
                if batch == ["mag"]:
                    data = {"mag": _mag(train.parent, test.parent, dest)}
                else:
                    data = _inertial(cache, train, test, dest, batch)
                result["errors"].update(data.pop("errors", {}))
                result.update(data)
                if any(m in data for m in batch):
                    for f in dest.iterdir():
                        if f.is_file():
                            f.replace(out / f.name)
            except (ValueError, RuntimeError, ImportError, ArithmeticError) as exc:
                why = (
                    "缺少依赖，请用 uv 启动实验台。"
                    if isinstance(exc, ImportError)
                    else str(exc)
                )
                result["errors"].update({k: why for k in batch})
    if not any(k in result for k in chosen):
        raise ValueError(
            " ".join(dict.fromkeys(result["errors"].values())) or "本次数据不足以标定。"
        )
    with (out / "comparison.csv").open("x", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(
            [
                "method",
                "unit",
                "raw_rmse",
                "intermediate",
                "intermediate_rmse",
                "corrected_rmse",
                "improved_over_raw_and_intermediate",
            ]
        )
        for key, unit, mid in metrics(result):
            d = result[key]
            writer.writerow(
                [
                    key,
                    unit,
                    d["raw"],
                    mid,
                    d.get(mid, ""),
                    d["corrected"],
                    d["corrected"] < min(d["raw"], d.get(mid, d["raw"])),
                ]
            )
    return result


def metrics(data):
    for key, unit, mid in (
        ("six", "m/s²", ""),
        ("ellipsoid", "m/s²", ""),
        ("gyro", "°", "bias_only"),
        ("mag", "%", "sphere"),
    ):
        if key in data:
            yield key, unit, mid


def summary(data):
    lines = [
        "",
        "两段记录依次用于训练、独立验证。下表只列验证集 RMSE，数值越小越好。",
        "",
        "| 方法 | 单位 | 原始 | 仅扣零偏或硬铁 | 修正后 | 相比所有基线 |",
        "| --- | --- | ---: | ---: | ---: | --- |",
    ]
    for k, unit, mid in metrics(data):
        d = data[k]
        before = f"{d[mid]:.7g}" if mid else "—"
        better = d["corrected"] < min(d["raw"], d.get(mid, d["raw"]))
        lines.append(
            f"| {NAMES[k]} | {unit} | {d['raw']:.7g} | {before} | {d['corrected']:.7g} | {'降低' if better else '需复核'} |"
        )
    if "train_rests" in data:
        lines.extend(
            [
                "",
                f"训练静止段 {data['train_rests']} 个，验证静止段 {data['test_rests']} 个。",
            ]
        )
    if "faces" in data:
        lines.append(
            "六面训练段数　" + "　".join(f"{k} {v}" for k, v in data["faces"].items())
        )
    if "gyro" in data:
        ref = NAMES[data["gyro"]["accel_method"]]
        lines.extend(["", f"陀螺仪使用{ref}修正后的加速度作为倾角参考。"])
    lines += [
        "",
        "加速度比较重力模长误差，陀螺仪比较终点倾角误差，磁场比较相对于训练参考值的模长误差。不同单位不能横向排序。倾角和磁场模长均不能证明绝对航向精度。",
    ]
    for k in data["methods"]:
        if k in data["errors"]:
            lines += ["", f"- {NAMES[k]}未完成。{data['errors'][k]}"]
        for warning in data.get(k, {}).get("warnings", []):
            lines += ["", f"- {NAMES[k]}　{warning}"]
    return lines
