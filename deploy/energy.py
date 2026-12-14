"""Forward pass of the five-term onboard_energy_v1 pack-power model."""

import csv
import math
import re

import numpy as np
from onnx import TensorProto as T
from onnx import helper as h
from onnx import numpy_helper


def make_energy(payload, fields):
    header, columns, labels, *rows = list(csv.reader(payload.splitlines()))
    axes, log_columns, _ = fields
    if (
        len(header) != 2
        or header[0] != "onboard_energy_v1"
        or int(header[1]) not in (7, 15, 23, 31)
        or labels != ["feature", "coefficient", "window_min", "window_max"]
        or len(rows) != 5
        or not axes
        or len(set(axes)) != len(axes)
        or any(not re.fullmatch(r"[A-Za-z0-9_.-]{1,100}", a) for a in axes)
    ):
        raise ValueError("invalid energy profile")
    iq, temp = "iq0" in columns, "temp0" in columns
    if iq and not temp and int(header[1]) & 16:
        raise ValueError("model requires recorded temperature")
    names = ["time"]
    for i in range(len(axes)):
        names.extend([f"w{i}", f"iq{i}"] if iq else [f"u{i}", f"w{i}"])
        if temp and iq:
            names.append(f"temp{i}")
    if names != columns or names != log_columns[: len(names)]:
        raise ValueError("energy inputs do not match fitted channels")
    betas = []
    for i, (j, coef, lo, hi) in enumerate(rows):
        b, l, u = map(float, (coef, lo, hi))
        if (
            int(j) != i
            or abs(b) > float(np.finfo(np.float32).max)
            or not all(map(math.isfinite, (b, l, u)))
            or l > u
            or (b and not (int(header[1]) & (1 << i)))
        ):
            raise ValueError("invalid energy coefficient")
        betas.append(b)
    inputs, nodes, constants = [], [], []

    def port(name):
        return h.make_tensor_value_info(name, T.FLOAT, [1, 1])

    def const(name, x):
        constants.append(numpy_helper.from_array(np.array([[x]], dtype=np.float32), name))
        return name

    def op(kind, *args):
        name = f"term_{len(nodes)}"
        nodes.append(h.make_node(kind, args, [name]))
        return name

    terms = [[const("one", 1)], [], [], [], []]
    zero = const("zero", 0)
    ref = const("ref", 25) if temp else None
    for axis in axes:
        w, s = "v:" + axis, ("iq:" if iq else "u:") + axis
        inputs.extend([port(w), port(s)])
        sq = op("Mul", s, s)
        product = op("Mul", s, w)
        regen = op("Min", product, zero)
        terms[1].append(sq)
        terms[2].append(product if iq else op("Abs", w))
        terms[3].append(regen if iq else product)
        if temp:
            t = "temp:" + axis
            inputs.append(port(t))
            terms[4].append(op("Mul", sq, op("Sub", t, ref)))
        elif not iq:
            terms[4].append(regen)
    if not terms[4] and betas[4]:
        raise ValueError("missing temperature channel")
    parts = [
        op("Mul", const(f"coef{i}", b), op("Sum", *terms[i])) for i, b in enumerate(betas) if terms[i]
    ]
    nodes.append(h.make_node("Sum", parts, ["model_W"]))
    graph = h.make_graph(nodes, "onboard_energy_v1", inputs, [port("model_W")], constants)
    return h.make_model(graph, opset_imports=[h.make_opsetid("", 18)], ir_version=9)
