"""End-to-end snapshot, nested-graph calibration and native stateful replay."""

import json
import subprocess
import sys
from argparse import Namespace
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
import onnx
from onnx import TensorProto as T
from onnx import helper as h
from pack import calibrated_policy, compile_bundle

from verify import verify

ONBOARD = Path(__file__).resolve().parents[1] / "onboard"
sys.path.insert(0, str(ONBOARD))
from test_daily import shift

GYRO = "sensor.imu.trunk.ang_vel_b_rt_w_in_b"


def build(path):
    def vec(x):
        return h.make_tensor_value_info(x, T.FLOAT, [1, 3])

    def scalar(x):
        return h.make_tensor_value_info(x, T.INT32, [])

    def branch(name, op):
        # No top-level node directly consumes the raw IMU.
        return h.make_graph([h.make_node(op, [GYRO, "memory.state.in"], [name])], name, [], [vec(name)])

    graph = h.make_graph(
        [
            h.make_node("Equal", ["ctx.step_count", "zero"], ["first"]),
            h.make_node(
                "If",
                ["first"],
                ["actions"],
                then_branch=branch("init", "Add"),
                else_branch=branch("next", "Sub"),
            ),
            h.make_node("Identity", ["actions"], ["memory.state.out"]),
            h.make_node("Where", ["first", "one", "two"], ["ctx.step_mode"]),
        ],
        "nested",
        [vec(GYRO), vec("memory.state.in"), scalar("ctx.step_count")],
        [vec("actions"), vec("memory.state.out"), scalar("ctx.step_mode")],
        [h.make_tensor(n, T.INT32, [], [i]) for i, n in enumerate(("zero", "one", "two"))],
    )
    model = h.make_model(graph, opset_imports=[h.make_opsetid("", 18)], ir_version=9)
    h.set_model_props(model, {"update_rate": "50.0", "exploy_version": '"test"', "decimation": "4"})
    onnx.save(model, path)


def refuse(fn, *args):
    try:
        fn(*args)
    except ValueError:
        return
    raise AssertionError("expected rejection")


def check(exe, root):
    cli = [
        sys.executable,
        ONBOARD / "daily.py",
        "--robot",
        "sample",
        "--store",
        root / "store",
        "--bin",
        exe.parent,
    ]
    logs = [root / f"log-{j}.csv" for j in range(2)]
    for i, file in enumerate(logs):
        shift(file, i, 11, 0.009)
    subprocess.run([*cli, "ingest", *logs], check=True, capture_output=True)
    snapshot = root / "snapshot"
    subprocess.run([*cli, "export", snapshot], check=True, capture_output=True)
    source = root / "raw.onnx"
    build(source)
    original = source.read_bytes()
    args = Namespace(
        robot="sample",
        version=1,
        snapshot=snapshot,
        out=root / "pack",
        policy=source,
        gyro=GYRO,
        hz=None,
        xyz=None,
        gyro_hz=None,
    )
    bundle = compile_bundle(args)
    assert set(bundle["artifacts"]) == {"policy.onnx", "speed-left.onnx"}
    assert source.read_bytes() == original
    patched = (args.out / "policy.onnx").read_bytes()
    model = onnx.load_from_string(patched)
    assert (
        model.graph.input == onnx.load(source).graph.input
        and model.graph.output == onnx.load(source).graph.output
    )
    assert {p.key: p.value for p in model.metadata_props}["decimation"] == "4"
    refuse(calibrated_policy, patched, GYRO, None, {"gz": 0.009}, 50)
    refuse(calibrated_policy, original, GYRO, [0, 0, 2], {"gz": 0.009}, 50)
    refuse(calibrated_policy, original, GYRO, None, {"gz": 0.009}, 100)
    refuse(calibrated_policy, original, "obj.robot.joints.vel", None, {"gz": 0.009}, 50)
    refuse(compile_bundle, args)
    # Packed observations require an explicit mapping. Unrelated features must not move.
    graph = h.make_graph(
        [h.make_node("Identity", ["obs"], ["y"])],
        "flat",
        [h.make_tensor_value_info("obs", T.FLOAT, [1, 6])],
        [h.make_tensor_value_info("y", T.FLOAT, [1, 6])],
    )
    raw = h.make_model(graph, opset_imports=[h.make_opsetid("", 18)], ir_version=9).SerializeToString()
    refuse(calibrated_policy, raw, "obs", None, {"gx": 0.02}, 50)
    flat, _, _ = calibrated_policy(raw, "obs", [3, 4, 1], {"gx": 0.02}, 50)
    np.testing.assert_allclose(
        onnx.numpy_helper.to_array(flat.graph.initializer[-1]), [[0, 0, 0, 0.02, 0, 0]]
    )
    state = np.zeros((8, 1, 3), np.float32)
    state[[0, 4]] = 0.3
    trace = root / "trace.npz"
    np.savez(
        trace,
        **{
            GYRO: np.linspace(-1, 1, 24, dtype=np.float32).reshape(8, 1, 3),
            "ctx.step_count": np.arange(8, dtype=np.int32) % 4,
            "memory.state.in": state,
            "episode_start": np.arange(8) % 4 == 0,
        },
    )
    result = root / "verified"
    verify(source, args.out, trace, [0, 0, 0.009], exe, result)
    metrics = json.loads((result / "metrics.json").read_text())
    assert metrics["cpp_max_abs"] < 1e-6
    assert metrics["outputs"]["actions"]["corrected_rmse"] < 0.001
    f = root / "commands.csv"
    f.write_text("time,command[0]\n0,1\n.01,-1\n")
    cmd = [exe, args.out / "speed-left.onnx", "sample", "1", f]
    output = subprocess.check_output(cmd, text=True)
    assert "speed[0],relative_q[0]" in output
    for robot, version in (("other", "1"), ("sample", "2")):
        p = subprocess.run(cmd[:2] + [robot, version, f], capture_output=True, check=False)
        assert p.returncode != 0
    for invalid in (
        "time,command[0]\n0,1\n0.1,2\n",
        "time,other[0]\n0,1\n",
        "time,command[0]\n0,nan\n",
    ):
        f.write_text(invalid)
        assert subprocess.run(cmd, capture_output=True, check=False).returncode != 0
    args.out = root / "invalid"
    args.robot = "other"
    refuse(compile_bundle, args)
    args.robot = "sample"
    profile = snapshot / "gyro-gz.csv"
    profile.write_text(profile.read_text() + "\n")
    refuse(compile_bundle, args)
    assert not args.out.exists()


if __name__ == "__main__":
    with TemporaryDirectory() as tmp:
        check(Path(sys.argv[1]).resolve(), Path(tmp))
