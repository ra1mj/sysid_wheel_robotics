"""Compare four battery models on five hash-verified LG HG2 single-cell logs.

Kollmeyer, Vidal, Naguib & Skells, Mendeley Data V3 (CC BY 4.0).
https://doi.org/10.17632/cp3473x7xv.3
Uses active drive segments, approximate SOC and discharge-positive SI currents.
Only the Python standard library is needed in addition to the C++ executable.
"""
import argparse
import base64
import csv
import hashlib
import http.client
import io
import json
from pathlib import Path
import subprocess
import sys
import urllib.request

# Original download ID, author-supplied SHA-256, and byte-identical mirror blob.
FILES = {
    "567_US06": (10, "37d7fe05-474e-47cf-92f2-493484b2ec3c",
                 "5f7000176770e529d1dce909b74b83a8be32c86ae5c79fe95f00c3a2aebec940",
                 "e665c7210141cee3eebb4370033424d9242694cf"),
    "556_US06": (40, "61107324-ea15-47b3-a15c-6f1d40822e8f",
                 "c80068d34aacec1e79888aa0b1196914e4de032322156bcc26d69cfb2ea881ac",
                 "47026262636723052421b0e18255398e292177c2"),
    "551_US06": (25, "54f471c3-86a7-4234-b4f6-e61a24980348",
                 "4e43498d29ee21da6d6dcd7ef47bbedcd2cd3ed92100a0e8094976dbd0fa2d96",
                 "0d6c7c1b48613ba28aca40e1fd44af9ed1947095"),
    "576_HWFET": (10, "8d5611f9-dea9-4c9a-96d8-9e6f9abe63f3",
                  "2f445c8f315e22fb0f8b5cffe5e01263eaae402b20a476e2732cba6fc73275d3",
                  "bb5938d1fae04838f0b22dd113d42a35ab748c03"),
    "556_HWFET": (40, "3d253890-509b-43af-8695-82e02b034bc1",
                  "86c45744ba133fed513b653359f3fdd9295255af2454965f9cb651e9a4fc01e0",
                  "ca5e1c99107ce6c4025d94bea5334ec4509c16e5"),
}
REPO = "ArpanBiswas99/Battery-State-of-Charge-Estimation"
REV = "486d31407fff83f831ac65dc01cba1949a94172c"


def fetch(name, folder):
    temp, file_id, digest, blob = FILES[name]
    filename = name + ".csv"
    path = folder / filename
    if path.exists():
        data = path.read_bytes()
        if hashlib.sha256(data).hexdigest() != digest:
            raise ValueError(f"Unexpected SHA-256, check {path}")
        return data
    urls = [
        f"https://data.mendeley.com/public-files/datasets/cp3473x7xv/files/{file_id}/file_downloaded",
        f"https://raw.githubusercontent.com/{REPO}/{REV}/dataset/LG_HG2_data/{temp}degC/{filename}",
        f"https://api.github.com/repos/{REPO}/git/blobs/{blob}",
    ]
    for url in urls:
        try:
            with urllib.request.urlopen(url, timeout=90) as response:
                data = response.read()
            if "api.github.com" in url:
                data = base64.b64decode(json.loads(data)["content"])
            if hashlib.sha256(data).hexdigest() == digest:
                path.write_bytes(data)
                return data
        except (OSError, ValueError, KeyError, http.client.HTTPException) as error:
            print(name, error, file=sys.stderr)
    raise RuntimeError(f"Cannot retrieve verified {path}. Use --raw for local source files.")


def convert(source, destination):
    # Prog Time, unlike the wall clock, has millisecond resolution.
    previous = -1
    with destination.open("w", newline="") as f:
        out = csv.writer(f, lineterminator="\n")
        out.writerow(["time", "soc", "temperature", "current", "voltage"])
        for row in csv.reader(io.StringIO(source.decode("latin1").replace("\0", ""))):
            if len(row) < 14 or row[2] != "TABLE":
                continue
            voltage, current, temperature, capacity = map(float, row[8:12])
            soc = 1.0 + capacity / 3.0
            if soc < .2:
                break
            h, m, s = map(float, row[3].split(":"))
            t = round(3600*h + 60*m + s, 3)
            if t > previous:
                out.writerow([t, soc, temperature, -current, voltage])
                previous = t


def benchmark(exe, raw, output):
    raw.mkdir(parents=True, exist_ok=True)
    output.mkdir(parents=True, exist_ok=True)
    logs = {}
    for name in FILES:
        logs[name] = output / (name + "_converted.csv")
        convert(fetch(name, raw), logs[name])
    rows = []
    for mode, flags in [("R0", ["--isothermal"]), ("thermal_R0", []),
                        ("RC", ["--isothermal", "--rc"]), ("thermal_RC", ["--rc"])]:
        profile = output / (mode + ".csv")
        fixed = None
        for test in ["551_US06", "576_HWFET", "556_HWFET"]:
            cmd = [exe, "fit", logs["567_US06"], logs[test], profile,
                   "--train", logs["556_US06"], *flags]
            report = subprocess.check_output(cmd, text=True)
            row = list(csv.DictReader(report.splitlines()))[-1]
            if fixed is not None and fixed != profile.read_bytes():
                raise RuntimeError("Held-out selection altered fitted model")
            fixed = profile.read_bytes()
            rows.append({"model": mode, "test_trace": test, "chamber_C": FILES[test][0], **row})
            print(mode, test, "voltage RMSE (V)", row["voltage_rmse_V"])
    with (output / "results.csv").open("w", newline="") as f:
        writer = csv.DictWriter(f, rows[0].keys(), lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("exe", nargs="?", default="build/battery_id", type=Path)
    parser.add_argument("--raw", type=Path, default=Path("data/battery/raw"))
    parser.add_argument("--output", type=Path, default=Path("data/battery"))
    args = parser.parse_args()
    benchmark(args.exe.resolve(), args.raw, args.output)
