"""Show how the Kalman settings Q and R change the smoothed camera path.

Usage:
    python scripts/plot_kalman_tuning.py -o results/kalman_tuning.png \
        results/walk_q0.1.csv:"q=0.1, r=100" results/walk_q0.001.csv:"q=0.001, r=1000"

Each argument is <trajectory csv>:<label>, made with
    ./build/stabilize <clip> -o out.mp4 --smoother kalman --q Q --r R --trajectory-csv <csv>
The raw path (gray) is taken from the first CSV. Bigger Q or smaller R follows the
raw path more closely; smaller Q or bigger R is smoother but lags behind it.
"""

import argparse

import matplotlib.pyplot as plt
import pandas as pd


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("runs", nargs="+", help="csv:label pairs")
    parser.add_argument("-o", "--output", help="save the plot here instead of showing it")
    args = parser.parse_args()

    runs = []
    for item in args.runs:
        path, _, label = item.partition(":")
        runs.append((pd.read_csv(path), label or path))

    fig, axes = plt.subplots(2, 1, figsize=(10, 6), sharex=True)
    for ax, axis in zip(axes, ["x", "y"]):
        first = runs[0][0]
        ax.plot(first["frame"], first[f"raw_{axis}"], color="gray", alpha=0.7,
                linewidth=1, label="raw")
        for df, label in runs:
            ax.plot(df["frame"], df[f"smooth_{axis}"], linewidth=1.5, label=label)
        ax.set_ylabel(f"{axis} position (pixels)")
        ax.grid(alpha=0.3)
        ax.legend(loc="best")

    axes[-1].set_xlabel("frame")
    fig.tight_layout()

    if args.output:
        fig.savefig(args.output, dpi=150)
        print(f"Saved {args.output}")
    else:
        plt.show()


if __name__ == "__main__":
    main()
