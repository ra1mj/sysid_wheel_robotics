"""One tick of the frozen response_id model for shadow inference."""

import math

import numpy as np
import onnx
from onnx import TensorProto, helper, numpy_helper


def make_response(row: dict, dt: float) -> onnx.ModelProto:
    """Advance by dt seconds. Memory holds y, optional q, then oldest-first targets."""
    kind = row.get("target")
    if kind not in ("speed", "current") or row.get("input") != "command":
        raise ValueError("expected a speed/current command profile")
    try:
        delay, tau, dead, gain = (float(row[k]) for k in ("delay_s", "tau_s", "deadzone", "gain"))
        dt = float(dt)
    except (KeyError, TypeError, ValueError, OverflowError) as exc:
        raise ValueError("invalid response parameters") from exc
    bounds = np.finfo(np.float32)
    if any(
        v != 0 and not float(bounds.tiny) <= abs(v) <= float(bounds.max)
        for v in (delay, tau, dead, gain, dt)
    ):
        raise ValueError("parameters must be finite and representable as normal float32 values")
    if delay < 0 or tau <= 0 or dead < 0 or gain == 0 or dt <= 0:
        raise ValueError("invalid delay, time constant, dead zone, gain or period")
    ticks = delay / dt
    if ticks > 4096:
        raise ValueError("delay requires over 4096 ticks of history")
    if abs(ticks - round(ticks)) < 1e-10:
        ticks = round(ticks)
    history = math.ceil(ticks)
    speed = kind == "speed"
    states = 2 if speed else 1
    width = states + history

    def tensor(name, size=1):
        return helper.make_tensor_value_info(name, TensorProto.FLOAT, [1, size])

    inputs = [tensor("command")]
    outputs = [tensor(kind)]
    if speed:
        outputs.append(tensor("relative_q"))
    else:
        inputs.append(tensor("measured_current"))
    inputs.extend(
        [
            helper.make_tensor_value_info("ctx.step_count", TensorProto.INT32, []),
            tensor("memory.response.in", width),
        ]
    )
    outputs.append(tensor("memory.response.out", width))

    nodes, constants = [], []

    def constant(name, value, dtype=np.float32):
        constants.append(numpy_helper.from_array(np.asarray(value, dtype=dtype), name))
        return name

    def op(name, operator, *args, **attrs):
        nodes.append(helper.make_node(operator, args, [name], **attrs))
        return name

    reset = op("reset", "Equal", "ctx.step_count", constant("first", 0, np.int32))
    initial = "measured_current"
    if speed:
        initial = constant("rest", [[0.0]])
    elif history:
        initial = op("seed", "Concat", initial, constant("empty", np.zeros((1, history))), axis=1)
    state = op("state", "Where", reset, initial, "memory.response.in")
    magnitude = op("magnitude", "Abs", "command")
    active = op("active", "Relu", op("excess", "Sub", magnitude, constant("deadzone", dead)))
    signed = op("signed", "Mul", active, op("sign", "Sign", "command"))
    target = op("target", "Mul", signed, constant("gain", gain))
    stack = op("stack", "Concat", state, target, axis=1)

    # For delay (n+f)dt the first f*dt uses target[k-n-1], the rest target[k-n].
    # Integrate the exact zero-order hold as in response/main.cpp. Each column
    # below maps [y, (q), delayed targets..., new target] to a next state.
    transition = np.zeros((width + 1, states), dtype=np.float64)
    transition[0, 0] = 1
    if speed:
        transition[1, 1] = 1
    fraction = ticks - math.floor(ticks)
    durations = [fraction * dt, (1 - fraction) * dt] if fraction else [dt]
    for index, duration in enumerate(durations, states):
        change = -math.expm1(-duration / tau)
        if speed:
            transition[:, 1] += (tau * change) * transition[:, 0]
            transition[index, 1] += duration - tau * change
        transition[:, 0] *= math.exp(-duration / tau)
        transition[index, 0] += change
    next_state = op("next_state", "MatMul", stack, constant("transition", transition))
    if speed:
        nodes.append(helper.make_node("Split", [next_state], ["speed", "relative_q"], axis=1))
    else:
        op("current", "Identity", next_state)
    if history:
        indices = constant("indices", range(states + 1, width + 1), np.int64)
        tail = op("history", "Gather", stack, indices, axis=1)
        op("memory.response.out", "Concat", next_state, tail, axis=1)
    else:
        op("memory.response.out", "Identity", next_state)

    graph = helper.make_graph(nodes, "sysid.response", inputs, outputs, constants)
    model = helper.make_model(graph, opset_imports=[helper.make_opsetid("", 17)], ir_version=9)
    onnx.checker.check_model(model, full_check=True)
    return model
