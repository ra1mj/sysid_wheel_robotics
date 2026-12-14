"""Reproduce the untrained upstream Exploy G1 example and capture its validation inputs."""

import argparse
import os
import subprocess
import sys
from pathlib import Path

import numpy as np

REVISION = "a02905cf173077023e849267115efab8c9b1e620"


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("checkout", type=Path)
    p.add_argument("out", type=Path)
    args = p.parse_args()
    rev = subprocess.check_output(["git", "-C", args.checkout, "rev-parse", "HEAD"], text=True).strip()
    if rev != REVISION:
        sys.exit("This compatibility adapter targets Exploy " + REVISION)
    args.out.mkdir(parents=True)
    os.environ.setdefault("MJLAB_WARP_QUIET", "1")
    sys.path[:0] = [
        str(args.checkout / "python"),
        str(args.checkout / "examples/exporter_scripts/mjlab"),
    ]
    import export_mjlab
    import torch
    from exploy.exporter.core.session_wrapper import SessionWrapper
    from exploy.exporter.frameworks.mjlab.entity_data import EntityDataSource

    # mjlab 1.6.1 derives the biased joint position. Keep the traced position
    # in the expression instead of capturing the simulator's initial tensor.
    EntityDataSource.joint_pos_biased = property(lambda self: self.joint_pos + self.encoder_bias)
    call = SessionWrapper.__call__
    steps = []

    def record(self, **inputs):
        frame = {name: np.array(inputs[name], copy=True) for name in self.input_names}
        frame["episode_start"] = np.array(self._results is None)
        result = call(self, **inputs)
        frame.update({name: value.copy() for name, value in zip(self.output_names, result)})
        steps.append(frame)
        return result

    SessionWrapper.__call__ = record
    # Upstream chooses its output folder relative to the script.
    export_mjlab.__file__ = str(args.out.resolve() / "export_g1.py")
    torch.manual_seed(42)
    export_mjlab.export_mjlab()
    arrays = {k: np.stack([f[k] for f in steps]) for k in steps[0]}
    np.savez_compressed(args.out / "g1.npz", **arrays)
    print("Captured", len(steps), "frames in", args.out)


if __name__ == "__main__":
    main()
