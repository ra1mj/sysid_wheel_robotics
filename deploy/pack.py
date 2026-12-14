"""Compile a frozen daily.py export into a policy and separate ONNX observers."""

import argparse
import csv
import hashlib
import json
import math
import re
import sys
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
import onnx
import onnxruntime as ort
from energy import make_energy
from onnx import TensorProto as T
from onnx import helper as h
from onnx import numpy_helper

from response import make_response


def digest(data):
    return hashlib.sha256(data).hexdigest()


def selected(root, robot, version):
    payload = (root / "manifest.json").read_bytes()
    manifest = json.loads(payload)
    if (
        not re.fullmatch(r"[a-zA-Z0-9_-]{1,80}", robot)
        or manifest["robot"] != robot
        or type(manifest["version"]) is not int
        or manifest["version"] != version
        or version < 1
    ):
        raise ValueError("snapshot robot or version mismatch")
    if not manifest["models"]:
        raise ValueError("empty snapshot")
    for key, m in manifest["models"].items():
        if not re.fullmatch(r"[a-zA-Z_]+:[a-zA-Z0-9_.-]{1,100}", key):
            raise ValueError("invalid model ID")
        if not re.fullmatch(r"(?:[0-9]+-)?" + re.escape(key.replace(":", "-")) + r"\.csv", m["file"]):
            raise ValueError("channel and profile filename do not agree")
        path = root / m["file"]
        if path.parent != root or path.is_symlink() or path.suffix != ".csv":
            raise ValueError("profile must be a local CSV")
        raw = path.read_bytes()
        if m.get("sha256") != digest(raw):
            raise ValueError(f"{key}: checksum missing or incorrect, re-export with onboard/daily.py")
        refs = [m["baseline"]] + ([] if m["incumbent"] is None else [m["incumbent"]])
        if (
            m["action"] != "accepted"
            or m["training"]["sha"] == m["validation"]["sha"]
            or not all(math.isfinite(x) and x >= 0 for x in [*refs, m["rmse"]])
            or not 0 <= m["min_gain"] < 1
            or m["rmse"] >= min(refs) * (1 - m["min_gain"])
        ):
            raise ValueError(f"{key}: validation gate failed")
        m["profile"] = raw.decode("utf-8")
    return manifest["models"], digest(payload)


def one_row(text):
    rows = list(csv.DictReader(text.splitlines()))
    if len(rows) != 1 or None in rows[0]:
        raise ValueError("expected one axis profile")
    return rows[0]


def references(graph, name, dest):
    # Exploy's decimation If branches can capture an outer input by name.
    count = 0
    if any(x.name == name for x in graph.output):
        raise ValueError("gyro exposed as a direct graph output")
    for node in graph.node:
        for i, source in enumerate(node.input):
            if source == name:
                node.input[i] = dest
                count += 1
        for attr in node.attribute:
            for child in [attr.g] if attr.HasField("g") else attr.graphs:
                local = {x.name for x in [*child.input, *child.initializer]}
                local.update(y for op in child.node for y in op.output)
                if name not in local:
                    count += references(child, name, dest)
    return count


def calibrated_policy(source, gyro, xyz, biases, hz):
    model = onnx.load_from_string(source)
    meta = {p.key: p.value for p in model.metadata_props}
    if any(k.startswith("sysid.") for k in meta):
        raise ValueError("already calibrated; rebuild from the original policy")
    if any(t.data_location == T.EXTERNAL for t in model.graph.initializer):
        raise ValueError("supply a self-contained ONNX file")
    onnx.checker.check_model(model)
    rate = float(meta.get("update_rate", hz or 0))
    if not math.isfinite(rate) or rate <= 0 or (hz is not None and not math.isclose(rate, hz)):
        raise ValueError("provide --hz consistent with the policy update_rate")
    if "exploy_version" in meta and not (
        gyro.startswith("sensor.imu.") and gyro.endswith(".ang_vel_b_rt_w_in_b")
    ):
        raise ValueError("Exploy calibration requires the named raw IMU angular velocity port")
    port = next((v for v in model.graph.input if v.name == gyro), None)
    if port is None or gyro.startswith(("memory.", "ctx.")):
        raise ValueError("select the actual raw gyro input by name")
    spec = port.type.tensor_type
    dims = [d.dim_value for d in spec.shape.dim]
    if spec.elem_type != T.FLOAT or len(dims) != 2 or dims[0] != 1 or not 3 <= dims[1] <= 65536:
        raise ValueError("expected a static float32[1,width] observation")
    if xyz is None:
        if dims[1] != 3:
            raise ValueError("flat input needs explicit --xyz indices for raw rad/s")
        xyz = [0, 1, 2]
    if len(xyz) != 3 or len(set(xyz)) != 3 or min(xyz) < 0 or max(xyz) >= dims[1] or not biases:
        raise ValueError("missing gyro profile or invalid xyz mapping")
    offsets = np.zeros((1, dims[1]), np.float32)
    for i, axis in zip(xyz, ("gx", "gy", "gz")):
        offsets[0, i] = biases.get(axis, 0.0)
    corrected, constant = "__sysid_corrected", "__sysid_bias"
    if any(n.encode() in source for n in (corrected, constant)) or any(
        x.name == gyro for x in model.graph.initializer
    ):
        raise ValueError("conflicting policy tensor")
    if not references(model.graph, gyro, corrected):
        raise ValueError("selected input has no consumers")
    model.graph.initializer.append(numpy_helper.from_array(offsets, constant))
    model.graph.node.insert(0, h.make_node("Sub", [gyro, constant], [corrected], name="sysid.gyro"))
    metadata = {
        "policy_sha256": digest(source),
        "gyro_input": gyro,
        "xyz": list(xyz),
        "bias_rad_s": biases,
    }
    return model, 1 / rate, metadata


def compile_bundle(args):
    models, snapshot_sha = selected(args.snapshot, args.robot, args.version)
    artifacts = {}
    shared = {"robot": args.robot, "version": args.version, "snapshot_sha256": snapshot_sha}
    if args.out.exists():
        raise ValueError("use a fresh deployment directory")
    args.out.parent.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=args.out.parent) as folder:
        dest = Path(folder)

        def save(name, model, role, dt, details):
            if not math.isfinite(dt) or dt <= 0:
                raise ValueError("invalid update period")
            info = dict(role=role, dt=dt, **details)
            for k, v in {**shared, **info}.items():
                model.metadata_props.add(
                    key="sysid." + k, value=v if isinstance(v, str) else json.dumps(v, allow_nan=False)
                )
            onnx.checker.check_model(model, full_check=True)
            blob = model.SerializeToString()
            session = ort.InferenceSession(blob, providers=["CPUExecutionProvider"])

            def ports(values):
                return [{"name": p.name, "type": p.type, "shape": p.shape} for p in values]

            # Reject unsupported graph signatures before publishing the bundle.
            memories = {}
            for direction, ports_in_graph in [
                ("in", session.get_inputs()),
                ("out", session.get_outputs()),
            ]:
                memories[direction] = {}
                for port in ports_in_graph:
                    if port.name == ("ctx.step_count" if direction == "in" else "ctx.step_mode"):
                        if port.type != "tensor(int32)" or port.shape not in ([], [1]):
                            raise ValueError(f"{port.name} must be int32 scalar")
                        continue
                    if (
                        port.type != "tensor(float)"
                        or not port.shape
                        or port.shape[0] != 1
                        or any(type(n) != int or n <= 0 for n in port.shape)
                    ):
                        raise ValueError(f"{port.name} requires a static batch-one float32 tensor")
                    if port.name.startswith("memory."):
                        prefix, _, suffix = port.name.rpartition(".")
                        if suffix != direction:
                            raise ValueError(f"unexpected memory port {port.name}")
                        memories[direction][prefix] = port.shape
            if memories["in"] != memories["out"]:
                raise ValueError("unpaired memory state")
            artifacts[name] = dict(
                info,
                sha256=digest(blob),
                inputs=ports(session.get_inputs()),
                outputs=ports(session.get_outputs()),
            )
            (dest / name).write_bytes(blob)

        biases = {}
        for key, record in models.items():
            kind, axis = key.split(":")
            profile, training = record["profile"], record["training"]
            detail = dict(channel=key, profile_sha256=record["sha256"], unit=record["unit"])
            if kind == "energy" and axis == "pack":
                if "dt" not in training:
                    raise ValueError(
                        "energy model predates timing metadata, re-identify before deployment"
                    )
                monitor = make_energy(profile, training["fields"])
                detail["windows"] = list(csv.DictReader(profile.splitlines()[2:]))
                dt = training["dt"]
            else:
                row = one_row(profile)
                if row.get("joint", row.get("axis")) != axis:
                    raise ValueError(f"{key}: wrong axis")
                if kind == "gyro":
                    bias = float(row["bias_rad_s"])
                    if (
                        axis not in ("gx", "gy", "gz")
                        or record["unit"] != "rad/s"
                        or not abs(bias) <= 0.05
                    ):
                        raise ValueError("unexpected gyro units or bias")
                    biases[axis] = bias
                    continue
                dt = training["dt"]
                if kind in ("speed", "current") and row["target"] == kind:
                    monitor = make_response(row, dt)
                elif kind in ("iq", "motor_A", "tau_est") and row["signal"] == kind:
                    from load import make_load

                    monitor = make_load(row, dt)
                    detail["sample_dt"] = dt
                    dt *= int(row["window"])
                else:
                    raise ValueError(f"unsupported channel {key}")
            save(Path(record["file"]).stem + ".onnx", monitor, "observer", dt, detail)

        if args.policy:
            if not args.gyro:
                raise ValueError("--policy needs --gyro specifying a raw rad/s input")
            graph, dt, detail = calibrated_policy(
                args.policy.read_bytes(), args.gyro, args.xyz, biases, args.hz
            )
            save("policy.onnx", graph, "policy", dt, detail)
        elif args.gyro or args.xyz or args.hz is not None:
            raise ValueError("gyro mapping needs --policy")
        elif biases:
            if not args.gyro_hz or not args.gyro_hz > 0:
                raise ValueError("specify --gyro-hz for the standalone gyro graph")
            x = h.make_tensor_value_info("gyro", T.FLOAT, [1, 3])
            y = h.make_tensor_value_info("corrected", T.FLOAT, [1, 3])
            offset = np.array([[biases.get(k, 0.0) for k in ("gx", "gy", "gz")]], np.float32)
            graph = h.make_graph(
                [h.make_node("Sub", ["gyro", "bias"], ["corrected"])],
                "gyro",
                [x],
                [y],
                [numpy_helper.from_array(offset, "bias")],
            )
            model = h.make_model(graph, opset_imports=[h.make_opsetid("", 17)], ir_version=9)
            save("gyro.onnx", model, "preprocessor", 1 / args.gyro_hz, {"bias_rad_s": biases})
        manifest = dict(shared, artifacts=artifacts)
        (dest / "deployment.json").write_text(json.dumps(manifest, indent=2, allow_nan=False) + "\n")
        dest.rename(args.out)
    return manifest


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--snapshot", required=True, type=Path)
    p.add_argument("--robot", required=True)
    p.add_argument("--version", required=True, type=int)
    p.add_argument("--out", required=True, type=Path)
    p.add_argument("--policy", type=Path)
    p.add_argument("--gyro", help="explicit same-frame, uncorrected rad/s input")
    p.add_argument("--xyz", type=int, nargs=3, help="gyro columns of a flat observation")
    p.add_argument("--hz", type=float, help="policy rate if absent from metadata")
    p.add_argument("--gyro-hz", type=float, help="rate for standalone gyro.onnx")
    args = p.parse_args()
    try:
        result = compile_bundle(args)
    except (ValueError, KeyError, OSError, onnx.checker.ValidationError) as err:
        sys.exit(str(err))
    print(args.out, *result["artifacts"])


if __name__ == "__main__":
    main()
