"""Render figures from the archived ROS 2 logs without robot hardware."""
from argparse import ArgumentParser
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


def render(log, columns, labels, units, destination):
    data = np.genfromtxt(log, names=True, delimiter=",")
    figure, axes = plt.subplots(figsize=(9, 4.4), layout="constrained")
    for column, label, color in zip(columns, labels, ("#315d4a", "#965825", "#405e85")):
        style = "--" if column == "reference_position" else "-"
        axes.plot(data["t_seconds"], data[column], label=label, color=color, linestyle=style)
    axes.set_xlabel("Recording time (s)")
    axes.set_ylabel(units)
    axes.grid(alpha=0.2)
    axes.legend(frameon=False)
    figure.savefig(destination, dpi=170)
    plt.close(figure)


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", type=Path, default=Path("plots"))
    args = parser.parse_args()
    args.output_dir.mkdir(parents=True, exist_ok=True)
    root = Path(__file__).resolve().parent
    render(root / "ee_pose_log.csv", ("x", "y", "z"), ("X", "Y", "Z"),
           "Position (mm)", args.output_dir / "end-effector.png")
    render(root / "joint4_log.csv", ("joint4_position", "reference_position"),
           ("Measured", "Reference"), "Joint position (degrees)", args.output_dir / "joint-4.png")


if __name__ == "__main__":
    main()
