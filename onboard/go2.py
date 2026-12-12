"""Ablation on the four pinned Go2 recordings. Run prepare.py first."""

import csv
from pathlib import Path
import subprocess
import sys
from xml.etree import ElementTree as ET

exe = Path(sys.argv[1] if len(sys.argv) > 1 else "build/sysid").resolve()
out = Path("data/onboard_go2")
out.mkdir(parents=True, exist_ok=True)
xml = Path("data/uniform.xml")
names = [joint.get("name") for joint in ET.parse(xml).findall(".//worldbody//joint")]
full, reduced = [], []
for i in range(1, 5):
    src = Path(f"data/excitation_{i}.csv")
    dst = out / src.name
    with src.open() as f, dst.open("w", newline="") as g:
        write = csv.writer(g, lineterminator="\n").writerow
        write(["time", *("q:" + n for n in names), *("u:" + n for n in names)])
        for row in csv.reader(f):
            assert len(row) == 37
            write(row[:13] + row[25:])
    full.append(src)
    reduced.append(dst)

with (out / "results.csv").open("w", newline="") as report:
    writer = csv.writer(report, lineterminator="\n")
    writer.writerow(
        ["inputs", "trace", "split", "initial_rad", "fitted_rad", "improvement_percent"]
    )
    for label, logs, options in [
        ("full", full, []),
        ("encoder_command", reduced, ["--onboard", "--from-rest"]),
    ]:
        output = subprocess.check_output(
            [exe, *options, "--out", out / label, xml, *logs], text=True
        )
        for row in csv.DictReader(output.splitlines()):
            values = [
                label,
                Path(row["trace"]).stem,
                row["split"],
                row["initial_rad"],
                row["fitted_rad"],
                row["improvement_percent"],
            ]
            writer.writerow(values)
            print(*values)
            if row["split"] == "test" and float(row["fitted_rad"]) >= float(
                row["initial_rad"]
            ):
                raise RuntimeError("no improvement vs uniform parameters")
