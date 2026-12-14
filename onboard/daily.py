"""Learn from successive closed onboard CSVs. Only an offline model registry is updated."""

import argparse
import csv
import hashlib
import json
import math
import re
import sqlite3
import subprocess
import sys
import time
import zlib
from pathlib import Path
from tempfile import TemporaryDirectory

from daily_models import LOADS, compare, samples
from run import SOURCES, read

SCHEMA = """
CREATE TABLE IF NOT EXISTS registry(robot TEXT NOT NULL);
CREATE TABLE IF NOT EXISTS runs(
    sha TEXT PRIMARY KEY, name TEXT, source TEXT, version INTEGER, decisions TEXT,
    created TEXT DEFAULT CURRENT_TIMESTAMP);
CREATE TABLE IF NOT EXISTS seen(channel TEXT, digest TEXT, PRIMARY KEY(channel,digest));
CREATE TABLE IF NOT EXISTS pending(channel TEXT PRIMARY KEY, info TEXT, clip BLOB);
CREATE TABLE IF NOT EXISTS versions(
    id INTEGER PRIMARY KEY, reason TEXT, models TEXT, created TEXT DEFAULT CURRENT_TIMESTAMP);
"""


def dump(obj):
    return json.dumps(obj, ensure_ascii=False, allow_nan=False)


def connect(root, robot):
    if not re.fullmatch(r"[A-Za-z0-9_-]{1,80}", robot):
        raise ValueError("use a robot ID of 1–80 letters, digits, _ or -")
    root.mkdir(parents=True, exist_ok=True)
    db = sqlite3.connect(root / (robot + ".sqlite3"), timeout=180)
    db.executescript(SCHEMA)
    with db:
        db.execute("BEGIN IMMEDIATE")
        row = db.execute("SELECT robot FROM registry").fetchone()
        if not row:
            db.execute("INSERT INTO registry VALUES(?)", (robot,))
            db.execute("INSERT INTO versions(id,reason,models) VALUES(0,'empty','{}')")
        elif row[0] != robot:
            raise ValueError("registry belongs to another robot")
    return db


def version(db, number=None):
    row = db.execute(
        "SELECT id,models FROM versions WHERE ? IS NULL OR id=? ORDER BY id DESC LIMIT 1", (number, number)
    ).fetchone()
    if not row:
        raise ValueError("unknown version")
    return row[0], json.loads(row[1])


def snapshot(db, reason, models):
    return db.execute("INSERT INTO versions(reason,models) VALUES(?,?)", (reason, dump(models))).lastrowid


def rollback(db, target):
    with db:
        db.execute("BEGIN IMMEDIATE")
        _, models = version(db, target)
        number = snapshot(db, "rollback to v" + str(target), models)
        # Do not immediately refit the motion that prompted the rollback.
        db.execute("DELETE FROM pending")
        return number


def compatible(key, a, b):
    if a["source"] != b["source"]:
        return False
    if "dt" in a and "dt" in b and abs(a["dt"] / b["dt"] - 1) > 0.05:
        return False
    if key.partition(":")[0] in LOADS:
        return a["fields"][:2] == b["fields"][:2]
    return a["fields"] == b["fields"]


def update(db, key, data, info, models, args):
    digest = info.pop("digest")
    if not db.execute("INSERT OR IGNORE INTO seen VALUES(?,?)", (key, digest)).rowcount:
        return {"action": "duplicate"}
    previous = db.execute("SELECT info,clip FROM pending WHERE channel=?", (key,)).fetchone()
    # A completed validation may become training data only for a FUTURE run.
    db.execute(
        "INSERT OR REPLACE INTO pending VALUES(?,?,?)", (key, dump(info), zlib.compress(data.encode(), 1))
    )
    if not previous:
        return {"action": "waiting", "segment": info}
    training = json.loads(previous[0])
    active = models.get(key)
    if not compatible(key, training, info) or (active and not compatible(key, active["training"], info)):
        return {"action": "held", "reason": "来源、信号或采样周期不一致"}
    if training["fields"] != info["fields"]:
        return {"action": "held", "reason": "温度通道可用性发生变化"}
    result = {"action": "held", "training": training, "validation": info, "min_gain": args.min_gain}
    try:
        profile, score, baseline, incumbent, unit = compare(
            key,
            zlib.decompress(previous[1]).decode(),
            data,
            active["profile"] if active else None,
            args.bin,
        )
    except ValueError as e:
        return dict(result, reason=str(e))
    refs = [baseline] if incumbent is None else [baseline, incumbent]
    if not all(math.isfinite(v) and v >= 0 for v in [score, *refs]):
        return dict(result, reason="评分无效")
    result.update(rmse=score, baseline=baseline, incumbent=incumbent, unit=unit)
    if score >= (1 - args.min_gain) * min(refs) or min(refs) - score <= 1e-12:
        return dict(result, reason="验证误差降幅不足")
    result["action"] = "accepted"
    models[key] = dict(result, profile=profile)
    return result


def stamp(path):
    st = path.stat()
    return st.st_ino, st.st_mtime_ns, st.st_size


def ingest(db, path, args):
    before = stamp(path)
    sha = hashlib.sha256(path.read_bytes()).hexdigest()
    with db:
        db.execute("BEGIN IMMEDIATE")
        number, models = version(db)
        if db.execute("SELECT 1 FROM runs WHERE sha=?", (sha,)).fetchone():
            return {"file": path.name, "version": number, "duplicate": True}
        log = read(path, args.source)
        if not any(k.startswith(("q:", "iq_cmd:")) for k in log):
            raise ValueError("no q: or iq_cmd: channels, check --source")
        if stamp(path) != before:
            raise ValueError("input changed while reading")
        decisions = {}
        for key, data, info in samples(log):
            info.update(sha=sha, source=args.source)
            decisions[key] = update(db, key, data, info, models, args)
        if not decisions:
            decisions["log"] = {"action": "skipped", "reason": "没有合格运动段或重复静止段"}
        if any(r["action"] == "accepted" for r in decisions.values()):
            number = snapshot(db, sha, models)
        db.execute(
            "INSERT INTO runs(sha,name,source,version,decisions) VALUES(?,?,?,?,?)",
            (sha, path.name, args.source, number, dump(decisions)),
        )
    return {"file": path.name, "version": number, "decisions": decisions}


def export(db, args):
    number, models = version(db, args.version)
    if not models:
        raise ValueError("no accepted parameters for this version")
    # Write a fresh directory so consumers never pick up stale channels.
    if args.out.exists():
        raise ValueError("choose a new export directory")
    args.out.parent.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=args.out.parent) as tmp:
        used = set()
        for index, (key, model) in enumerate(models.items()):
            file = key.replace(":", "-") + ".csv"
            if file.casefold() in used:
                file = f"{index}-" + file
            used.add(file.casefold())
            with (Path(tmp) / file).open("x", encoding="utf-8") as output:
                output.write(model.pop("profile"))
            model["file"] = file
            model["sha256"] = hashlib.sha256((Path(tmp) / file).read_bytes()).hexdigest()
        manifest = dict(robot=args.robot, version=number, models=models)
        (Path(tmp) / "manifest.json").write_text(
            json.dumps(manifest, indent=2, ensure_ascii=False) + "\n", encoding="utf-8"
        )
        Path(tmp).rename(args.out)
    return {"directory": str(args.out), "version": number, "models": len(models)}


def report(db, robot):
    v, models = version(db)
    print(f"# {robot} 持续辨识 · v{v}\n")
    print(
        f"当前有 {len(models)} 个离线模型。以下为最近十次导入的留出误差，基线、旧模型与候选模型在同一段日志上评分。\n"
    )
    print("| 日志 | 导入后版本 | 通道 | 对照 RMSE | 旧模型 | 候选 | 单位 | 结果 |")
    print("|---|---|---|---:|---:|---:|---|---|")
    rows = db.execute("SELECT name,version,decisions FROM runs ORDER BY rowid DESC LIMIT 10").fetchall()
    labels = dict(waiting="等待下一段", held="保留旧值", accepted="采用", skipped="跳过", duplicate="重复")
    for name, n, decisions in reversed(rows):
        for key, r in json.loads(decisions).items():
            scores = ["—" if r.get(k) is None else f"{r[k]:.5g}" for k in ("baseline", "incumbent", "rmse")]
            action = labels[r["action"]]
            if "reason" in r:
                action += " · " + r["reason"]
            cells = [name, f"v{n}", key, *scores, r.get("unit", ""), action]
            print("| " + " | ".join(c.replace("|", "/").replace("\n", " ") for c in cells) + " |")


def watch(db, args):
    """The producer publishes completed CSVs by atomic rename, never by appending."""
    if not args.directory.is_dir():
        raise ValueError("missing input directory")
    seen = {}
    while True:
        failed = False
        for path in sorted(args.directory.glob("*.csv")):
            if path.name.startswith(".") or not path.is_file():
                continue
            try:
                stat = stamp(path)
                if seen.get(path) == stat:
                    continue
                report = ingest(db, path, args)
                if not report.get("duplicate"):
                    print(dump(report), flush=True)
                seen[path] = stat
            except FileNotFoundError:
                if path.exists():
                    raise  # missing executable
                continue
            except (ValueError, csv.Error) as exc:
                failed = True
                seen[path] = stat
                print(f"{path}: {exc}", file=sys.stderr, flush=True)
        if args.once:
            return int(failed)
        time.sleep(args.interval)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--robot", required=True)
    p.add_argument("--store", type=Path, default=Path("data/fleet"))
    p.add_argument("--bin", type=Path, default=Path("build"))
    p.add_argument("--source", choices=SOURCES, default="native")
    p.add_argument("--min-gain", type=float, default=0.05)
    commands = p.add_subparsers(dest="command", required=True)
    commands.add_parser("ingest", help="process closed CSVs in capture order").add_argument(
        "files", type=Path, nargs="+"
    )
    worker = commands.add_parser("watch", help="monitor an inbox of completed CSVs in filename order")
    worker.add_argument("directory", type=Path)
    worker.add_argument("--once", action="store_true")
    worker.add_argument("--interval", type=float, default=10.0)
    commands.add_parser("status", help="show active profiles and pending channels as JSON")
    commands.add_parser("history", help="list revisions and decisions as JSON lines")
    commands.add_parser("report", help="show the last ten imports as Markdown")
    commands.add_parser("rollback", help="restore an earlier snapshot as a new revision").add_argument(
        "target", type=int
    )
    output = commands.add_parser("export", help="write frozen profiles to a new directory")
    output.add_argument("out", type=Path)
    output.add_argument("--version", type=int)
    args = p.parse_args()
    if not 0 <= args.min_gain < 1:
        p.error("min-gain must be in [0,1)")
    if args.command == "watch" and not 0 < args.interval < math.inf:
        p.error("interval must be positive")
    db = connect(args.store, args.robot)
    try:
        if args.command == "watch":
            return watch(db, args)
        if args.command == "ingest":
            for path in args.files:
                print(dump(ingest(db, path, args)), flush=True)
        elif args.command == "status":
            v, models = version(db)
            print(
                dump(
                    dict(
                        robot=args.robot,
                        version=v,
                        models=models,
                        pending=[k for (k,) in db.execute("SELECT channel FROM pending ORDER BY channel")],
                    )
                )
            )
        elif args.command == "report":
            report(db, args.robot)
        elif args.command == "history":
            for v, reason, created in db.execute("SELECT id,reason,created FROM versions ORDER BY id"):
                print(dump({"version": v, "reason": reason, "utc": created}))
            for name, sha, v, created, decisions in db.execute(
                "SELECT name,sha,version,created,decisions FROM runs ORDER BY rowid"
            ):
                print(
                    dump(dict(file=name, sha=sha, version=v, utc=created, decisions=json.loads(decisions)))
                )
        elif args.command == "rollback":
            print(dump(dict(version=rollback(db, args.target), restored=args.target)))
        else:
            print(dump(export(db, args)))
    finally:
        db.close()


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (OSError, ValueError, csv.Error, sqlite3.Error, subprocess.SubprocessError) as exc:
        sys.exit(str(exc))
    except KeyboardInterrupt:
        sys.exit(130)
