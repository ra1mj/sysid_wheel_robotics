"""Reproduce calibration and out-of-segment checks on the imucal example."""
import base64
import csv
import hashlib
import http.client
import json
import math
from pathlib import Path
import subprocess
import sys
import urllib.request

commit = "8716e4c50bbb7044918b747f38b26cb0a6420910"
root = Path("data/imu")
root.mkdir(parents=True, exist_ok=True)
exe = Path(sys.argv[1] if len(sys.argv) > 1 else "build/imu_id").resolve()


def get(name, sha):
    def valid(data):
        return hashlib.sha1(b"blob %d\0" % len(data) + data).hexdigest() == sha

    cache = root / name
    if cache.exists() and valid(cache.read_bytes()):
        return cache
    for url in [f"https://raw.githubusercontent.com/mad-lab-fau/imucal/{commit}/example_data/{name}",
                f"https://api.github.com/repos/mad-lab-fau/imucal/git/blobs/{sha}"]:
        try:
            with urllib.request.urlopen(url, timeout=90) as stream:
                raw = stream.read()
            if "api.github.com" in url:
                raw = base64.b64decode(json.loads(raw)["content"])
            if valid(raw):
                cache.write_bytes(raw)
                return cache
        except (OSError, ValueError, http.client.HTTPException) as error:
            print(error, file=sys.stderr)
    raise RuntimeError(f"Unable to verify {name}")


def write(name, head, rows):
    with (root / name).open("w", newline="") as f:
        w = csv.writer(f, lineterminator="\n")
        w.writerow(head.split(","))
        w.writerows(rows)


source = get("example_ferraris_session.csv", "ddc365c6df8c07cd8d989ed65b43a6bd6c146208")
labels = get("example_ferraris_session_list.json", "28cd2dc5a20209f502cdbeec10c9a2ad54007f0a")
rows = []
with source.open() as f:
    for row in csv.DictReader(f):
        rows.append([int(row["n_samples"]) / 102.4] +
                    [float(row[f"acc_{k}"]) for k in "xyz"] +
                    [math.radians(float(row[f"gyr_{k}"])) for k in "xyz"])
write("session.csv", "time,ax,ay,az,gx,gy,gz", rows)
train, held, poses = [], [], []
for label, limits in json.loads(labels.read_text()).items():
    axis, kind = label.split("_")
    first, end = limits["start"], limits["end"]
    mid = (first + end) // 2
    target = [0, 0, 0]
    target["xyz".index(axis)] = {"p": 1, "a": -1, "rot": -math.tau}[kind]
    if kind == "rot":
        train.append(["turn", first, end, *target])
    else:
        train.append(["pose", first, mid, *target])
        held.append(["pose", mid, end, *target])
        poses.append(["pose", first, end, *target])
for name, subset in [("train", train), ("held", held), ("poses", poses)]:
    write(name + ".csv", "kind,first,end,x,y,z", subset)
for cmd in ["fit session.csv train.csv profile.csv", "evaluate profile.csv session.csv held.csv",
            "transitions profile.csv session.csv poses.csv", "apply profile.csv session.csv corrected.csv"]:
    print(cmd, flush=True)
    report = subprocess.check_output([exe, *cmd.split()], cwd=root, text=True)
    if report:
        (root / (cmd.split()[0] + ".csv")).write_text(report)
        print(report)
        if cmd.startswith("evaluate"):
            for row in csv.DictReader(report.splitlines()):
                if float(row["corrected_vector_rmse"]) >= float(row["raw_vector_rmse"]):
                    raise RuntimeError("Held-out pose did not improve")

with (root / "transitions.csv").open() as f:
    transitions = list(csv.DictReader(f))
if len(transitions) != 5:
    raise RuntimeError("Expected five pose changes")
for key in ("raw_deg", "corrected_deg"):
    print(key, math.sqrt(sum(float(r[key]) ** 2 for r in transitions) / len(transitions)))
if any(float(r["corrected_deg"]) >= float(r["raw_deg"]) for r in transitions):
    raise RuntimeError("At least one tilt endpoint failed to improve")

# Small standalone plot for the public benchmark. No plotting dependency.
svg = ['<svg xmlns="http://www.w3.org/2000/svg" width="820" height="385" viewBox="0 0 820 385">',
       '<title>IMU 翻转测试 · 终点倾角误差</title>',
       '<rect width="820" height="385" fill="#f7f9fb" rx="16"/>',
       '<g font-family="Helvetica Neue, PingFang SC, sans-serif" fill="#153349" font-size="16">',
       '<text x="32" y="43" font-weight="bold" font-size="22">五次翻转的终点倾角误差</text>',
       '<text x="32" y="74">陀螺仪独立积分 · 角度越小越好</text>',
       '<circle cx="564" cy="41" r="6" fill="#9c5639"/><text x="580" y="47">校准前</text>',
       '<circle cx="676" cy="41" r="6" fill="#007e73"/><text x="692" y="47">校准后</text>']
for i, (label, row) in enumerate(zip(["+X → −X", "−X → +Y", "+Y → −Y", "−Y → +Z", "+Z → −Z"], transitions)):
    y = 108 + i * 57
    svg.append(f'<text x="32" y="{y+12}">{label}</text>')
    for key, color, pos in [("raw_deg", "#9c5639", y), ("corrected_deg", "#007e73", y + 18)]:
        val = float(row[key])
        width = 218 * val
        svg.append(f'<rect x="140" y="{pos-7}" width="{width:.2f}" height="11" rx="3" fill="{color}"/>')
        svg.append(f'<text x="{150+width:.2f}" y="{pos+4}" fill="{color}">{val:.2f}°</text>')
(root / "tilt.svg").write_text("\n".join(svg + ["</g></svg>\n"]), encoding="utf-8")
