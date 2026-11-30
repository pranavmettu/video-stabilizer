#!/usr/bin/env bash
# Score every clip with: no stabilization, our moving average, our Kalman filter,
# and ffmpeg vidstab. Writes results/results.csv and results/results.md.
#
# Usage: scripts/run_benchmarks.sh [clip ...]
#   Clips are names in data/ without the extension (default: walk pan zoom people).
#   Needs ./build/stabilize built, and ffmpeg-full for vidstab (see compare_vidstab.sh).
#
# Each stabilized video is written losslessly, scored, then deleted (they are big).
set -euo pipefail

cd "$(dirname "$0")/.."
clips=("$@")
if [ ${#clips[@]} -eq 0 ]; then
    clips=(walk pan zoom people)
fi

work="$(mktemp -d -t stabilizer_bench)"
trap 'rm -rf "$work"' EXIT
csv=results/results.csv
echo "clip,method,itf_db,stability,cropping_ratio" > "$csv"

# Prints "itf,stability,cropping" for a video scored against its original.
score() {
    ./build/stabilize "$1" --evaluate --reference "$2" | tail -1
}

for clip in "${clips[@]}"; do
    # Accept any extension (.MOV for our clips, .avi/.mp4 for downloaded ones).
    original="$(ls data/"$clip".* 2>/dev/null | head -1)"
    if [ -z "$original" ]; then
        echo "No file data/$clip.* found, skipping" >&2
        continue
    fi
    echo "== $clip"

    echo "$clip,original,$(score "$original" "$original")" >> "$csv"

    ./build/stabilize "$original" -o "$work/avg.mkv" --smoother avg --radius 30 --crop 0.1 > /dev/null
    echo "$clip,moving average,$(score "$work/avg.mkv" "$original")" >> "$csv"

    ./build/stabilize "$original" -o "$work/kalman.mkv" --smoother kalman --crop 0.1 > /dev/null
    echo "$clip,kalman,$(score "$work/kalman.mkv" "$original")" >> "$csv"

    scripts/compare_vidstab.sh "$original" "$work/vidstab.mkv" > /dev/null
    echo "$clip,vidstab,$(score "$work/vidstab.mkv" "$original")" >> "$csv"

    rm -f "$work"/*.mkv
done

python3 scripts/make_table.py "$csv" > results/results.md
cat results/results.md
