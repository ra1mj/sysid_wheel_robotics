# /// script
# requires-python = ">=3.10"
# dependencies = ["numpy>=2.1,<3"]
# ///
"""Replay the two WT931C recordings offline and check the published results."""

import csv
import hashlib
import json
import math
import statistics
import sys
import tempfile
from itertools import pairwise
from pathlib import Path

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT.parents[1]))
import calibration
from fixture_tracking import Orientation, Progress
from storage import G


def check_recording(role):
    orientation, guide = Orientation(), Progress(role)
    times = []
    with (
        (ROOT / role / "samples.csv").open() as si,
        (ROOT / role / "frames.csv").open() as mag,
    ):
        for row, field in zip(csv.DictReader(si), csv.DictReader(mag), strict=True):
            if row["time"] != field["time"]:
                raise ValueError(f"{role}: different inertial and magnetic timestamps")
            t = float(row["time"])
            times.append(round(t * 1000))
            orientation.add(
                {
                    "t": t,
                    "a": [float(row[k]) / G for k in ("ax", "ay", "az")],
                    "w": [math.degrees(float(row[k])) for k in ("gx", "gy", "gz")],
                }
            )
            guide.add(orientation, t)
    if guide.done != len(guide.route):
        raise ValueError(f"{role}: incomplete fixture route")
    steps = [b - a for a, b in pairwise(times)]
    median = statistics.median(steps)
    gaps = [
        (a, b) for a, b in pairwise(times) if not 0.5 * median <= b - a <= 1.5 * median
    ]
    print(
        f"{role}: {len(times)} samples, {guide.done} poses, median {median} ms, gaps (ms) {gaps}"
    )
    if gaps != ([(183260, 183295)] if role == "train" else []):
        raise ValueError(f"{role}: unexpected timing")


def compare_value(expected, actual, location):
    if isinstance(expected, dict):
        if expected.keys() != actual.keys():
            raise ValueError(f"{location}: different fields")
        for key in expected:
            compare_value(expected[key], actual[key], f"{location}.{key}")
    elif isinstance(expected, list):
        for i, (a, b) in enumerate(zip(expected, actual, strict=True)):
            compare_value(a, b, f"{location}[{i}]")
    elif expected != actual:
        try:
            if math.isclose(float(expected), float(actual), rel_tol=1e-7, abs_tol=1e-9):
                return
        except (ValueError, TypeError):
            pass
        raise ValueError(f"{location}: expected {expected}, got {actual}")


def main():
    for line in (ROOT / "SHA256SUMS").read_text().splitlines():
        digest, name = line.split()
        if hashlib.sha256((ROOT / name).read_bytes()).hexdigest() != digest:
            raise ValueError(f"{name}: checksum mismatch")
    for role in ("train", "test"):
        check_recording(role)

    results = ROOT / "results"
    with tempfile.TemporaryDirectory() as directory:
        out = Path(directory) / "results"
        out.mkdir()
        actual = calibration.compare(
            Path(directory) / "cache",
            ROOT / "train/samples.csv",
            ROOT / "test/samples.csv",
            out,
            list(calibration.NAMES),
        )
        print("\n".join(calibration.summary(actual)))
        # The UI point cloud is a subsample of mag_corrected.csv.
        actual["mag"].pop("points")
        compare_value(
            json.loads((results / "metrics.json").read_text()), actual, "metrics"
        )
        if {f.name for f in out.glob("*.csv")} != {
            f.name for f in results.glob("*.csv")
        }:
            raise ValueError("Different result files")
        for path in results.glob("*.csv"):
            with path.open() as ref, (out / path.name).open() as got:
                rows = zip(csv.reader(ref), csv.reader(got), strict=True)
                for number, (a, b) in enumerate(rows, 1):
                    compare_value(a, b, f"{path.name}:{number}")
        print("Reproduced the published metrics, CSVs and gyro timing rejection.")


if __name__ == "__main__":
    main()
