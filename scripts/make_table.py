"""Turn results/results.csv into a Markdown table (printed to stdout).

Usage: python3 scripts/make_table.py results/results.csv > results/results.md
Uses only the standard library.
"""

import csv
import sys

METHOD_ORDER = ["original", "moving average", "kalman", "vidstab"]


def main():
    with open(sys.argv[1], newline="") as f:
        rows = list(csv.DictReader(f))

    clips = []
    for row in rows:
        if row["clip"] not in clips:
            clips.append(row["clip"])

    print("| clip | method | ITF (dB) | stability | cropping ratio |")
    print("|---|---|---|---|---|")
    for clip in clips:
        by_method = {r["method"]: r for r in rows if r["clip"] == clip}
        for method in METHOD_ORDER:
            r = by_method.get(method)
            if r:
                print(f"| {clip} | {method} | {float(r['itf_db']):.2f} | "
                      f"{float(r['stability']):.3f} | {float(r['cropping_ratio']):.2f} |")

    print()
    print("ITF: average PSNR between consecutive frames (higher = steadier).")
    print("Stability: share of camera-path energy in the lowest frequencies (higher = steadier).")
    print("Cropping ratio: share of the original view kept (higher = less cropped).")


if __name__ == "__main__":
    main()
