"""Plot the raw camera path against the moving-average and Kalman smoothed paths.

Usage:
    python scripts/plot_comparison.py avg_traj.csv kalman_traj.csv -o docs/trajectory.png

Both CSVs come from:  ./build/stabilize <clip> -o out.mp4 --trajectory-csv <file>
(one run with --smoother avg, one with --smoother kalman, same clip).
Gray = raw camera path (includes the shake). Blue/orange = what the output follows.
"""

import argparse
import math

import matplotlib.pyplot as plt
import pandas as pd


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("avg_csv")
    parser.add_argument("kalman_csv")
    parser.add_argument("-o", "--output", help="save the plot here instead of showing it")
    parser.add_argument("--title", default="")
    args = parser.parse_args()

    avg = pd.read_csv(args.avg_csv)
    kal = pd.read_csv(args.kalman_csv)

    panels = [
        ("Horizontal position (px)", "raw_x", "smooth_x", 1.0),
        ("Vertical position (px)", "raw_y", "smooth_y", 1.0),
        ("Rotation (degrees)", "raw_a", "smooth_a", 180.0 / math.pi),
    ]
    fig, axes = plt.subplots(len(panels), 1, figsize=(8, 6.5), sharex=True)
    for ax, (label, raw_col, smooth_col, factor) in zip(axes, panels):
        ax.plot(avg["frame"], avg[raw_col] * factor, color="#9aa0a6", lw=1.2, label="raw (shaky)")
        ax.plot(avg["frame"], avg[smooth_col] * factor, color="#1a73e8", lw=2,
                label="moving average (offline)")
        ax.plot(kal["frame"], kal[smooth_col] * factor, color="#e8710a", lw=2,
                label="Kalman (real-time)")
        ax.set_ylabel(label)
        ax.grid(alpha=0.25)
    axes[0].legend(loc="best", frameon=False)
    axes[-1].set_xlabel("frame")
    if args.title:
        fig.suptitle(args.title)
    fig.tight_layout()
    if args.output:
        fig.savefig(args.output, dpi=130)
        print("Wrote", args.output)
    else:
        plt.show()


if __name__ == "__main__":
    main()
