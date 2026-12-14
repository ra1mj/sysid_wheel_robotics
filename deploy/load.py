"""Frozen current_id load diagnostics on one uniform, unwrapped encoder window."""

import numpy as np
import onnx
from onnx import TensorProto as T
from onnx import helper as h
from onnx import numpy_helper


def make_load(row: dict, dt: float) -> onnx.ModelProto:
    """The next window starts at this one's last sample. Ignore invalid windows."""
    signal = row.get("signal")
    selection = row.get("selection")
    thermal = selection == "thermal"
    if signal not in ("iq", "motor_A", "tau_est") or row.get("physical") != "1":
        raise ValueError("need a physical current_id profile and its original signal")
    if selection not in (
        "thermal",
        "no_temp",
        "limited_span",
        "no_cv_gain",
        "nonphysical",
        "insufficient_excitation",
    ):
        raise ValueError("invalid load model selection")
    names = (
        "J_proxy,b_proxy,Fc_proxy,bias_Nm,dJ_dT,db_dT,dFc_dT,dbias_dT"
        if signal == "tau_est"
        else "J_over_K,b_over_K,Fc_over_K,bias_A,dJ_over_K_dT,db_over_K_dT,dFc_over_K_dT,dbias_dT"
    )
    try:
        n, speed, dt = int(row["window"]), float(row["min_speed"]), float(dt)
        beta = np.asarray([float(row[k]) for k in names.split(",")]).reshape(2, 4)
        temps = [row[k] for k in ("min_temp_C", "ref_C", "max_temp_C")]
        if selection == "no_temp" and temps == ["", "", ""]:
            lo = ref = hi = 0.0
        else:
            lo, ref, hi = map(float, temps)
    except (KeyError, TypeError, ValueError, OverflowError) as exc:
        raise ValueError("invalid current_id coefficients or temperature range") from exc
    if not (8 <= n <= 4096 and n == float(row["window"]) and dt > 0 and speed > 0):
        raise ValueError("invalid window, period or minimum speed")
    if selection == "no_temp" and temps != ["", "", ""]:
        raise ValueError("unexpected temperature range")
    if not lo <= ref <= hi or (thermal and hi - lo < 3) or (not thermal and beta[1].any()):
        raise ValueError("invalid temperature dependence")
    bounds = np.finfo(np.float32)
    values = [*beta.flat, lo, ref, hi, dt, speed, dt * speed, dt * dt, n * speed * dt]
    if any(x != 0 and not float(bounds.tiny) <= abs(x) <= float(bounds.max) for x in values):
        raise ValueError("load coefficients must be finite float32 values")
    for t in (lo, hi):
        p = beta[0] + beta[1] * (t - ref)
        if p[0] <= 0 or min(p[1:3]) < 0 or max(abs(p)) > float(bounds.max):
            raise ValueError("nonphysical load model")

    inputs = ["q", "feedback"] + (["temp"] if thermal else [])
    nodes, constants = [], []

    def constant(x, dtype=np.float32):
        name = "c" + str(len(constants))
        constants.append(numpy_helper.from_array(np.asarray(x, dtype=dtype), name))
        return name

    def op(kind, *args, **attrs):
        name = "v" + str(len(nodes))
        nodes.append(h.make_node(kind, args, [name], **attrs))
        return name

    def at(x, indices):
        return op("Gather", x, constant(indices, np.int64), axis=1)

    # Same four subintervals and direction test as onboard/current.cpp::blocks.
    cuts = np.arange(5) * n // 4
    direction = op("Sign", op("Sub", at("q", [n]), at("q", [0])))
    travel = op("Sub", at("q", cuts[1:]), at("q", cuts[:-1]))
    checks = [op("GreaterOrEqual", op("Mul", direction, travel), constant(np.diff(cuts) * speed * dt))]
    # Uniform dt cancels from the normalized tapered weights. Difference angles
    # before scaling to reduce cancellation when the encoder has accumulated turns.
    idx = np.arange(1, n)
    phase = idx / n
    w = (phase * (1 - phase)) ** 2
    weights = constant((w / w.sum())[:, None])
    q0, q1, q2 = (at("q", idx + i) for i in (-1, 0, 1))
    dv = op("Sub", op("Sub", q2, q1), op("Sub", q1, q0))
    acc = op("Div", dv, constant(dt * dt))
    vel = op("Div", op("Sub", q2, q0), constant(2 * dt))
    coef = [constant(x) for x in beta[0]]
    if thermal:
        checks.extend(
            [op("GreaterOrEqual", "temp", constant(lo)), op("LessOrEqual", "temp", constant(hi))]
        )
        delta = op("Sub", at("temp", idx), constant(ref))
        coef = [op("Add", c, op("Mul", delta, constant(k))) for c, k in zip(coef, beta[1])]
    predicted = op(
        "MatMul",
        op(
            "Sum",
            op("Mul", coef[0], acc),
            op("Mul", coef[1], vel),
            op("Mul", coef[2], direction),
            coef[3],
        ),
        weights,
    )
    measured = op("MatMul", at("feedback", idx), weights)
    limit = constant(bounds.max)
    for value in ("q", "feedback", predicted, measured):
        checks.append(op("LessOrEqual", op("Abs", value), limit))
    flags = op("Cast", op("Concat", *checks, axis=1), to=T.FLOAT)
    nodes.append(h.make_node("ReduceMin", [flags], ["valid"], axes=[1], keepdims=1))
    usable = op("Cast", "valid", to=T.BOOL)
    zero = constant(0.0)
    for value, name in ((predicted, "prediction"), (measured, "measured")):
        nodes.append(h.make_node("Where", [usable, value, zero], [name]))
    graph = h.make_graph(
        nodes,
        "sysid.load",
        [h.make_tensor_value_info(x, T.FLOAT, [1, n + 1]) for x in inputs],
        [h.make_tensor_value_info(y, T.FLOAT, [1, 1]) for y in ("prediction", "measured", "valid")],
        constants,
    )
    model = h.make_model(graph, opset_imports=[h.make_opsetid("", 17)], ir_version=9)
    onnx.checker.check_model(model, full_check=True)
    return model
