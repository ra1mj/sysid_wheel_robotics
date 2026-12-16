"""Thread-safe sensor lifecycle and file-only analysis for a single local user."""

import csv
import shutil
import tempfile
import threading
import time
from collections import deque
from contextlib import closing
from pathlib import Path

import acquisition
import analysis_engine as engine
import calibration
import drift
from fixture_tracking import ROUTES, Orientation
from storage import (
    ROLES,
    Recording,
    create_folder,
    entries,
    fingerprint,
    ingest,
    lookup,
    now,
    report,
)


def simulated(record):
    return record["source"] in {"demo", "example"}


class Bench:
    def __init__(self, root):
        self.root = Path(root).expanduser().resolve()
        self.data = self.root / "sessions"
        self.reports = self.root / "reports"
        self.cache = self.root / "cache"
        for p in (self.data, self.reports, self.cache):
            p.mkdir(mode=0o700, exist_ok=True, parents=True)
        self.guard = threading.RLock()
        self.switch = threading.RLock()
        self.job = threading.Lock()
        self.pending = None
        self.thread = None
        self.stop = threading.Event()
        self.frames = deque(maxlen=800)
        self.orientation = Orientation()
        self.epoch = 0
        self.index = 0
        self.source = "off"
        self.error = ""
        self.saved = None
        self.heartbeat = time.monotonic()

    def _end(self, reason=""):
        if self.pending:
            r, self.pending = self.pending, None
            self.saved = r.finish(reason)

    def _read(self, mode, stop):
        try:
            if mode == "demo_preview":
                with self.guard:
                    for i in range(525):
                        data = acquisition.demo_frame(i, mode)
                        data["t"] -= 10.5
                        self.frames.append(dict(data, id=i - 524))
            with closing(acquisition.stream(mode, stop)) as frames:
                for data in frames:
                    if stop.is_set():
                        break
                    with self.guard:
                        if (
                            self.source == "device"
                            and not self.pending
                            and time.monotonic() - self.heartbeat > 30
                        ):
                            self.error = "页面已离线，串口已自动释放"
                            break
                        self.index += 1
                        frame = dict(data, id=self.index)
                        self.frames.append(frame)
                        if self.pending:
                            if self.pending.add(data):
                                self._end()
                        else:
                            self.orientation.add(data)
        except (OSError, RuntimeError, ValueError, ArithmeticError, csv.Error) as exc:
            with self.guard:
                self.error = str(exc) or "采集失败"
        finally:
            with self.guard:
                self.source = "off"
                self._end(self.error or "连接中断")
                self.orientation.reset()

    def connect(self, mode, internal=False):
        with self.switch:
            if mode not in (
                (
                    "demo_static",
                    "demo_test",
                    "demo",
                    "demo_guide_train",
                    "demo_guide_test",
                )
                if internal
                else ("device", "demo", "off")
            ):
                raise ValueError("未知数据源")
            with self.guard:
                if self.pending:
                    raise ValueError("请先结束记录，再切换数据源")
                self.stop.set()
            if self.thread:
                self.thread.join(1.5)
                if self.thread.is_alive():
                    raise RuntimeError("串口仍在关闭，请稍后重试")
            with self.guard:
                self.stop = threading.Event()
                self.source = "demo" if mode.startswith("demo") else mode
                self.epoch += 1
                self.index = 0
                self.frames.clear()
                self.orientation.reset()
                self.heartbeat = time.monotonic()
                self.error = ""
                if mode != "off":
                    self.thread = threading.Thread(
                        target=self._read,
                        args=(
                            (
                                "demo_preview"
                                if mode == "demo" and not internal
                                else mode
                            ),
                            self.stop,
                        ),
                        daemon=True,
                    )
                    self.thread.start()

    def close(self):
        with self.switch:
            with self.guard:
                self.stop.set()
                self._end("服务已关闭")
            if self.thread:
                self.thread.join(1.5)

    def start(self, role, limit, label="", guided=False):
        if type(guided) is not bool or (guided and role not in ROUTES):
            raise ValueError("夹具引导仅支持训练和验证，guided 必须为布尔值")
        if role not in ROLES or type(limit) is not int or not 0 <= limit <= 86400:
            raise ValueError("类型或时长无效")
        with self.switch:
            with self.guard:
                if self.pending:
                    raise ValueError("已有采集任务")
                source = self.source
                if source == "off" or (source == "device" and not self.frames):
                    raise ValueError("请先连接设备或启动演示")
            if source == "demo" and role != "live":
                self.connect(
                    f"demo_guide_{role}"
                    if guided
                    else {"static": "demo_static", "test": "demo_test"}.get(
                        role, "demo"
                    ),
                    internal=True,
                )
            with self.guard:
                if self.source != source:
                    raise RuntimeError("连接已中断")
                self.pending = Recording(
                    self.data, role, source, limit, label, guided, self.orientation
                )
                return self.pending.info()

    def finish(self):
        with self.guard:
            if not self.pending:
                raise ValueError("当前没有在录制的任务")
            self._end()
            return self.saved

    def state(self, epoch=-1, after=0):
        with self.guard:
            self.heartbeat = time.monotonic()
            frames = []
            for f in reversed(self.frames):
                if epoch == self.epoch and f["id"] <= after:
                    break
                frames.append({k: v for k, v in f.items() if k not in ("host", "raw")})
            frames.reverse()
            return {
                "source": self.source,
                "epoch": self.epoch,
                "frames": frames,
                "orientation": self.orientation.info(),
                "error": self.error,
                "recording": self.pending.info() if self.pending else None,
                "saved": self.saved["id"] if self.saved else None,
            }

    def library(self):
        with self.guard:
            active = self.pending.meta["id"] if self.pending else None
        sessions = [x for x in entries(self.data) if x["id"] != active]
        return {"sessions": sessions, "reports": entries(self.reports)}

    def examples(self, nine_axis=False):
        with self.job:
            if nine_axis:
                return calibration.examples(self.data)
            done = {
                m["role"]: m
                for m in entries(self.data)
                if m["source"] == "example"
                and not m.get("fixture")
                and m["status"] == "ready"
            }
            if len(done) < 3:
                with tempfile.TemporaryDirectory(dir=self.root) as d:
                    engine.examples(Path(d))
                    for role in ("train", "test", "static"):
                        if role not in done:
                            done[role] = ingest(
                                self.data,
                                (Path(d) / (role + ".csv")).read_text(),
                                role,
                                "合成样例 · " + ROLES[role],
                                "example",
                            )
            return {role: m["id"] for role, m in done.items()}

    def analyze(self, params):
        kind = params["kind"]
        if kind not in ("fit", "noise", "drift", "calibration"):
            raise ValueError("未知分析类型")
        if not self.job.acquire(blocking=False):
            raise ValueError("正在分析其他记录，请稍后重试")
        try:
            files = []
            records = []
            paired = kind in ("fit", "calibration")
            for key in ("train", "test") if paired else ("static",):
                folder, meta = lookup(self.data, params[key])
                if meta["status"] != "ready":
                    raise ValueError("采集中断的记录不能参与计算")
                files.append(folder / "samples.csv")
                records.append(meta)
            if paired:
                if simulated(records[0]) != simulated(records[1]):
                    raise ValueError("演示和实测数据不能混用")
                if files[0].samefile(files[1]) or (
                    (kind == "fit" or params.get("methods") != ["mag"])
                    and fingerprint(files[0]) == fingerprint(files[1])
                ):
                    raise ValueError("两段六轴数据相同，请另录一段独立的验证数据")
            out = create_folder(self.reports)
            try:
                if kind == "calibration":
                    result = calibration.compare(
                        self.cache, *files, out, params.get("methods")
                    )
                elif kind == "fit":
                    result = engine.fit(self.cache, *files, out)
                elif kind == "drift":
                    result = drift.inspect(files[0])
                    with (out / "trend.csv").open("x", newline="") as dest:
                        writer = csv.writer(dest)
                        writer.writerow(
                            [
                                "time",
                                "temperature",
                                "ax",
                                "ay",
                                "az",
                                "gx",
                                "gy",
                                "gz",
                                "stable",
                            ]
                        )
                        for point in result["points"]:
                            writer.writerow(
                                [
                                    point["t"],
                                    point["temp"],
                                    *point["a"],
                                    *point["w"],
                                    point["stable"],
                                ]
                            )
                else:
                    crop = params.get("crop") is True
                    path = files[0]
                    if crop:
                        first, end = records[0]["best"]
                        if end - first < 64:
                            raise ValueError("最长等间隔片段不足 64 帧")
                        path = out / "selected.csv"
                        with files[0].open() as src, path.open("x") as dest:
                            dest.write(next(src))
                            for i, line in enumerate(src):
                                if first <= i < end:
                                    dest.write(line)
                    result = engine.noise(self.cache, path, out)
                    if crop:
                        result["warnings"].insert(
                            0,
                            f"仅使用第 {first + 1}–{end} 帧，共 {end - first} 帧。保留原时间戳，未插值。",
                        )
                value = {
                    "id": out.name,
                    "created": now(),
                    "kind": kind,
                    "sim": simulated(records[0]),
                    "inputs": records,
                    "result": result,
                }
                report(out, value)
                return value
            except Exception:
                shutil.rmtree(out, ignore_errors=True)
                raise
        finally:
            self.job.release()
