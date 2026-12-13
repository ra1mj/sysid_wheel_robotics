"""Plot the results of the full five-robot run. No model files are needed."""

import argparse
import csv
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


def plot(root):
    names = {
        "piper": "PiPER",
        "openarm": "OpenArm V1",
        "g1": "Unitree G1",
        "luna": "Gento Luna",
        "galbot": "Galbot One Golf",
    }
    with (root / "identification.csv").open() as f:
        err = {
            (r["robot"], int(r["train_runs"]), r["solver"], r["loss"]): 100
            * float(r["max_relative_error"])
            for r in csv.DictReader(f)
            if r["bits"] == "12"
        }
    ink, blue, orange, green = "#152d43", "#3967b4", "#b55529", "#007967"
    plt.rcParams.update(
        {
            "font.size": 11,
            "font.family": "DejaVu Sans",
            "text.color": ink,
            "axes.labelcolor": ink,
            "xtick.color": ink,
            "ytick.color": ink,
            "axes.spines.top": False,
            "axes.spines.right": False,
            "axes.edgecolor": "#bdcbd7",
        }
    )
    fig, (left, right) = plt.subplots(1, 2, figsize=(13.5, 5.3), gridspec_kw={"width_ratios": [1.1, 1]})
    fig.subplots_adjust(left=0.13, right=0.967, bottom=0.17, top=0.73, wspace=0.27)
    left.set_title("12-bit encoder  /  worst joint error", loc="left", fontweight="bold", pad=57)
    y = np.arange(len(names))
    for n, solver, loss, label, style, color, dy in [
        (1, "lm", "l2", "1 sweep · LM", "o", orange, -0.16),
        (3, "lm", "l2", "3 sweeps · LM", "s", blue, 0),
        (3, "hybrid", "interval", "3 · Hybrid + interval", "D", green, 0.16),
    ]:
        x = [err[key, n, solver, loss] for key in names]
        left.scatter(x, y + dy, s=38, marker=style, color=color, label=label, zorder=3)
        if loss == "interval":
            for a, b in zip(x, y + dy):
                left.annotate(
                    f"{a:.2g}%",
                    (a, b),
                    xytext=(7, -4),
                    textcoords="offset points",
                    color=green,
                    fontsize=10,
                )
    left.set_xscale("log")
    left.set_xlim(0.018, 78)
    left.set_xticks([0.03, 0.1, 0.3, 1, 3, 10, 30], ["0.03", "0.1", "0.3", "1", "3", "10", "30"])
    left.set_yticks(y, names.values())
    left.set_ylim(4.55, -0.55)
    left.grid(axis="x", color="#d7e0e9")
    left.set_xlabel("Max. relative error in armature (%)  ·  log scale", labelpad=9)
    right.set_title("Ground contact  /  base travel", loc="left", fontweight="bold", pad=57)
    for robot, color in [("luna", blue), ("galbot", green)]:
        r = np.genfromtxt(root / robot / "ground.csv", names=True, delimiter=",")
        r = r[r["time"] >= 2.0]
        d = r["active_x"] - r["idle_x"]
        travel = 1000 * (d - d[0])
        right.plot(r["time"] - 2, travel, color=color, lw=2.6, label=names[robot])
        right.text(2.03, travel[-1], f"{travel[-1]:.1f} mm", va="center", color=color)
    right.grid(color="#e0e7ed")
    right.set_xlim(0, 2.46)
    right.set_ylim(-5, 160)
    right.set_yticks([0, 30, 60, 90, 120, 150])
    right.set_xticks([0, 0.5, 1, 1.5, 2])
    right.set_ylabel("Forward displacement (mm)")
    right.set_xlabel("Time after settling (s)", labelpad=9)
    for ax in (left, right):
        ax.tick_params(length=0, pad=8)
        ax.legend(
            loc="lower left",
            bbox_to_anchor=(-0.04, 1.04),
            ncol=3,
            frameon=False,
            fontsize=9,
            columnspacing=1,
            handletextpad=0.3,
        )
    fig.text(0.025, 0.94, "MJLAB     /     SIMULATION TESTS", weight="bold", color=green, fontsize=10)
    fig.savefig(root / "summary.png", dpi=155, facecolor="white")
    plt.close(fig)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("results", type=Path)
    plot(parser.parse_args().results)
