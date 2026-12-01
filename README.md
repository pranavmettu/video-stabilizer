# Video Stabilizer (C++ / OpenCV)

Built a from-scratch video stabilizer: it tracks features, estimates the camera's motion, smooths the camera path, and warps every frame to cancel the shake. It runs offline on video files and **live on a webcam** (about 29 FPS at 1280x720, limited by the camera).

![Before and after: original on the left, stabilized on the right](docs/demo.gif)

*Handheld clip, original (left) vs stabilized (right). The thin black edge on the stabilized side is what a large correction costs; `--crop` zooms in to hide it.*

## Results at a glance

Scored on 10 clips (4 of my own phone clips, 6 from the NUS stabilization dataset) against ffmpeg's `vidstab` filter, with the zoom matched so every method crops about the same amount (about 80% of the view kept).

| | moving average (mine, offline) | Kalman (mine, real-time) | ffmpeg vidstab |
|---|---|---|---|
| Mean ITF gain over the raw clip | **+2.43 dB** | +0.90 dB | +2.07 dB |
| Clips where ITF improved | 9 of 10 | 7 of 10 | 10 of 10 |
| Mean stability-score gain | +0.092 | +0.057 | +0.085 |

- My moving average has a higher ITF than vidstab on 8 of 10 clips, but mostly by under 1 dB, and it is worse than the raw clip on one (a fast deliberate sweep that it mistakes for shake; see [Limitations](#limitations)).
- The real-time Kalman filter only sees past frames, so it smooths less than the offline methods. That trade-off is the point of the two modes.
- Everything here uses one fixed setting per method (no per-clip tuning), on 10 clips. Treat the numbers as an honest first benchmark. 

## How it works

```mermaid
flowchart LR
    A[Video frame] --> B[Shi-Tomasi corners]
    B --> C[Lucas-Kanade optical flow]
    C --> D[RANSAC similarity fit]
    D --> E[Camera path = running sum of motions]
    E --> F{Smoother}
    F -->|offline| G[Moving average]
    F -->|real-time| H[Kalman filter]
    G --> I[Warp each frame by smooth minus raw, then crop-zoom]
    H --> I
    I --> J[Stabilized frame]
```

1. **Track features.** Find good corners (`goodFeaturesToTrack`) and follow them to the next frame with pyramidal Lucas-Kanade optical flow. Tracking runs on a copy shrunk to 480 px wide, which is much faster than full resolution.
2. **Estimate motion.** Fit one similarity transform (slide, rotate, zoom) to the matched points with RANSAC, so points on moving people or other outliers are ignored.
3. **Build the camera path.** Add up the per-frame motions to get where the camera has been: `x`, `y`, `angle` and `log(scale)`.
4. **Smooth it.** The shake is the fast wiggle in that path; the intended motion is the slow part. Keep the slow part.
5. **Correct each frame.** Warp every frame by `smoothed path - raw path`, then zoom in slightly so the empty edges are out of view.

### The math, briefly

Between two frames a point moves as `p' = s R(a) p + t`, a similarity transform with four unknowns (`s`, `a`, `t_x`, `t_y`). OpenCV fits it about the image corner, so I re-express it about the frame center (`motion_about_point`); otherwise a rotation looks like a big slide and the correction makes the shake worse.

The camera path is the running sum of those motions. Two smoothers turn the raw path `C_t` into a smooth path `S_t`:

- **Moving average (offline).** `S_t` is the mean of `C` over frames `t-r ... t+r` (default `r = 30`). It uses future frames, so it is offline only. Zoom is smoothed the same way (as `log(scale)`).
- **Kalman filter (real-time).** One constant-velocity filter each for `x`, `y` and `angle`, with state `[position, velocity]`:
  - predict: `x <- F x`, `P <- F P F^T + Q`, with `F = [[1,1],[0,1]]` and `Q = q [[1/4,1/2],[1/2,1]]`
  - update: `K = P H^T (H P H^T + R)^-1`, `x <- x + K (z - H x)`, `P <- (I - K H) P`, with `H = [1 0]`

  Only the ratio of `Q` to `R` matters: a larger `R` (or smaller `Q`) gives smoother output that lags more. Defaults are `q = 0.01`, `r = 100`. It uses past frames only, which is what makes the webcam mode possible. It is my own implementation with the 2x2 matrix algebra written out in `src/kalman.cpp` (not OpenCV's `KalmanFilter`).

The correction for frame `t` is `S_t - C_t`, applied as a shift, a rotation and a zoom about the frame center.

### Metrics

- **ITF** (interframe transformation fidelity): average PSNR between consecutive frames, measured on the center 50% of the frame so black borders do not count. Higher means steadier. Measured in memory or on lossless output, so video compression does not bias it.
- **Stability score**: share of the camera path's energy in the lowest frequencies (a DFT, taking the worst of `x`, `y` and rotation). Closer to 1 means smoother camera motion.
- **Cropping ratio**: how much of the original view is kept, from the tracked zoom of the output against the original.

## Full results

ITF in dB, stability from 0 to 1, cropping ratio from 0 to 1 (higher is better for all three). Clips `walk`, `pan`, `zoom` and `people` are my own phone clips (1080p). `Simple`, `Quick_Rotation`, `Large_Parallax`, `Crowd`, `Running` and `Zooming` are from the NUS video stabilization dataset (Liu et al., 2013; 640x360), which is not included in this repo.

| clip | method | ITF (dB) | stability | cropping ratio |
|---|---|---|---|---|
| walk | original | 29.79 | 0.712 | 1.00 |
| walk | moving average | 31.12 | 0.856 | 0.82 |
| walk | kalman | 30.66 | 0.913 | 0.83 |
| walk | vidstab | 30.57 | 0.934 | 0.81 |
| pan | original | 25.17 | 0.929 | 1.00 |
| pan | moving average | 26.08 | 0.909 | 0.80 |
| pan | kalman | 25.12 | 0.928 | 0.81 |
| pan | vidstab | 25.23 | 0.933 | 0.79 |
| zoom | original | 26.55 | 0.837 | 1.00 |
| zoom | moving average | 27.60 | 0.961 | 0.81 |
| zoom | kalman | 26.36 | 0.916 | 0.81 |
| zoom | vidstab | 27.33 | 0.890 | 0.79 |
| people | original | 21.63 | 0.674 | 1.00 |
| people | moving average | 22.39 | 0.836 | 0.79 |
| people | kalman | 21.60 | 0.730 | 0.81 |
| people | vidstab | 22.23 | 0.781 | 0.79 |
| Simple | original | 24.40 | 0.796 | 1.00 |
| Simple | moving average | 26.15 | 0.918 | 0.81 |
| Simple | kalman | 25.75 | 0.846 | 0.81 |
| Simple | vidstab | 26.16 | 0.926 | 0.79 |
| Quick_Rotation | original | 20.36 | 0.842 | 1.00 |
| Quick_Rotation | moving average | 19.32 | 0.892 | 0.74 |
| Quick_Rotation | kalman | 20.70 | 0.857 | 0.78 |
| Quick_Rotation | vidstab | 20.75 | 0.906 | 0.79 |
| Large_Parallax | original | 20.75 | 0.853 | 1.00 |
| Large_Parallax | moving average | 24.96 | 0.932 | 0.81 |
| Large_Parallax | kalman | 22.47 | 0.875 | 0.81 |
| Large_Parallax | vidstab | 24.22 | 0.898 | 0.79 |
| Crowd | original | 17.59 | 0.902 | 1.00 |
| Crowd | moving average | 20.90 | 0.917 | 0.80 |
| Crowd | kalman | 18.65 | 0.910 | 0.81 |
| Crowd | vidstab | 20.03 | 0.912 | 0.80 |
| Running | original | 23.81 | 0.788 | 1.00 |
| Running | moving average | 30.18 | 0.940 | 0.78 |
| Running | kalman | 25.70 | 0.833 | 0.80 |
| Running | vidstab | 28.92 | 0.918 | 0.79 |
| Zooming | original | 17.71 | 0.801 | 1.00 |
| Zooming | moving average | 23.36 | 0.898 | 0.80 |
| Zooming | kalman | 19.78 | 0.893 | 0.80 |
| Zooming | vidstab | 23.03 | 0.883 | 0.79 |

![Raw vs smoothed camera path](docs/trajectory.png)

*The camera path for the `Running` clip. Gray is the raw shake. The offline moving average (blue) is the smoothest; the real-time Kalman filter (orange) follows the real motion sooner and keeps more of the wiggle.*

## Real-time webcam mode

```
./build/stabilize --webcam            # q or Esc to quit
./build/stabilize --webcam -o results/webcam.mp4   # also record the side-by-side view
```

Shows the original and stabilized views side by side with an FPS counter, and prints a per-stage timing breakdown on exit. On my MacBook it ran at about 29 FPS at 1280x720, which is the camera's own frame rate. Motion tracking, filtering and warping together take about 5 ms per frame, so there is plenty of headroom. The camera is read on its own thread so waiting for the next camera frame overlaps with the window update (on macOS `waitKey` alone costs about 15 ms per frame). The first run asks for camera permission for your terminal.

## Build and run

Developed and tested on macOS (Apple Silicon) with CMake 3.20+, a C++17 compiler and OpenCV 5 (`brew install opencv cmake`). The webcam mode uses the macOS camera backend.

```
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
cmake --build build -j

# Stabilize a clip (offline). Put your own video in data/ (it is gitignored).
./build/stabilize data/clip.mp4 -o results/clip_stable.mp4 --smoother avg --crop 0.1 --side-by-side
./build/stabilize data/clip.mp4 -o results/clip_stable.mp4 --smoother kalman --crop 0.1

# Score a stabilized video against its original
./build/stabilize results/clip_stable.mkv --evaluate --reference data/clip.mp4

# Unit tests
ctest --test-dir build --output-on-failure
```

| Flag | Meaning |
|---|---|
| `--smoother avg\|kalman` | moving average (default) or Kalman filter |
| `--radius N` | moving-average window radius in frames (default 30) |
| `--q Q`, `--r R` | Kalman process and measurement noise (defaults 0.01 and 100) |
| `--crop F` | zoom in to hide black borders: `0.1` keeps 90% of the width and height |
| `--side-by-side` | write `[original \| stabilized]` |
| `--no-scale-smoothing` | turn off zoom smoothing (for comparisons) |
| `-o file.mkv` | an `.mkv` output is lossless (FFV1), which is what the benchmark uses |
| `--trajectory-csv`, `--motion-csv` | dump the camera path or per-frame motion for plotting |

**Reproduce the benchmark** (needs `brew install ffmpeg-full` for the `vidstab` filter, and the clips in `data/`):

```
scripts/run_benchmarks.sh walk pan zoom people Simple Quick_Rotation Large_Parallax Crowd Running Zooming
```

It writes `results/results.csv` and `results/results.md`. Plot scripts in `scripts/` need Python with matplotlib and pandas (`python3 -m venv .venv && .venv/bin/pip install matplotlib pandas`).

## Code layout

| File | What it does |
|---|---|
| `src/feature_tracker.*` | corner detection and Lucas-Kanade tracking |
| `src/motion_estimator.*` | RANSAC similarity fit, rotation-about-center conversion |
| `src/video_motion.*` | per-frame motion tracker; motion for a whole video |
| `src/trajectory.*` | camera path and the moving-average smoother |
| `src/kalman.*` | Kalman filter (own implementation) and its per-path wrapper |
| `src/frame_warper.*` | applies shift, rotation and zoom to a frame |
| `src/metrics.*`, `src/evaluate.*` | ITF, stability score, cropping ratio |
| `src/live.*` | real-time loop with threaded camera reader and timing |
| `src/main.cpp` | command-line interface |
| `tests/test_stabilizer.cpp` | unit tests for the smoothers, metrics and warp |

## Limitations

- **A fixed smoothing window cannot tell shake from intended motion.** On `Quick_Rotation` (a fast deliberate sweep) the 61-frame moving average is worse than the raw clip (19.3 dB against 20.4 dB); radius 10 fixes it (21.1 dB). An adaptive window would be the real fix.
- **One 2D similarity transform per frame.** Scenes with strong depth (parallax) or a rolling-shutter camera are only partly corrected. Stabilizers that fit many local motions handle those better.
- **Real-time smoothing lags.** The causal Kalman filter cannot see ahead, so it always trails the offline result. Zoom is deliberately left unsmoothed in that mode because smoothing it made results worse.
- **Small benchmark.** 10 clips, one setting each, and ITF and the stability score are proxies for how steady a video looks.

## What I would do next

- Ignore features on moving people with a person-segmentation model, and compare on the crowd clips.
- Pick the smoothing window automatically from the motion, so deliberate pans are kept.
- Fit a grid of local motions instead of one global one, to handle parallax.
