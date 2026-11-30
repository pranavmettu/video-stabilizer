#!/usr/bin/env bash
# Stabilize a clip with ffmpeg's vidstab filters, as the comparison baseline.
#
# Usage: scripts/compare_vidstab.sh <input video> <output.mkv>
#
# The output is lossless (FFV1) so our evaluator measures the stabilization itself,
# not compression noise. Needs an ffmpeg built with libvidstab. Your regular ffmpeg
# may not have it; the Homebrew "ffmpeg-full" package does:
#     brew install ffmpeg-full
# Override the binary with:  FFMPEG=/path/to/ffmpeg scripts/compare_vidstab.sh ...
set -euo pipefail

if [ $# -ne 2 ]; then
    echo "Usage: $0 <input video> <output.mkv>" >&2
    exit 1
fi
input="$1"
output="$2"
ffmpeg_bin="${FFMPEG:-/opt/homebrew/opt/ffmpeg-full/bin/ffmpeg}"

filters="$("$ffmpeg_bin" -hide_banner -filters 2>/dev/null || true)"
if ! grep -q vidstabdetect <<< "$filters"; then
    echo "$ffmpeg_bin has no vidstab filter. Try: brew install ffmpeg-full" >&2
    exit 1
fi

transforms="$(mktemp -t vidstab_XXXXXX).trf"
trap 'rm -f "$transforms"' EXIT

# Pass 1: measure the camera shake and save it to a file.
"$ffmpeg_bin" -hide_banner -loglevel error -y -i "$input" \
    -vf "vidstabdetect=shakiness=5:accuracy=15:result=$transforms" -f null -

# Pass 2: smooth it and warp. Settings match ours so the comparison is fair:
#   smoothing=30  average over +-30 frames (our --radius 30)
#   zoom=11       zoom in 11% (our --crop 0.1 zooms by 1/0.9 = 11%)
#   optzoom=0     no automatic zoom; crop=black leaves uncovered edges black
"$ffmpeg_bin" -hide_banner -loglevel error -y -i "$input" \
    -vf "vidstabtransform=input=$transforms:smoothing=30:zoom=11:optzoom=0:crop=black" \
    -c:v ffv1 "$output"

echo "Wrote $output"
