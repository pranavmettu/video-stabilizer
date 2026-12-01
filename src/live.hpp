// live.hpp: real-time stabilization (webcam or a video file played as if it were live).

#pragma once

#include <string>

#include <opencv2/videoio.hpp>

struct LiveOptions {
    double kalman_q = 0.01;     // Kalman process noise (see kalman.hpp)
    double kalman_r = 100.0;    // Kalman measurement noise
    double crop = 0.1;          // fraction zoomed away to hide black borders
    bool is_camera = false;     // a camera warms up, so a failed read is retried for a while
    bool show_window = true;    // false = headless (no window), good for timing runs
    int max_frames = 0;         // stop after this many frames (0 = until quit / end)
    std::string record_path;    // if not empty, save the side-by-side view here
};

// Reads frames from `source` one at a time and stabilizes each as it arrives:
//   track features -> add to the camera path -> Kalman filter -> warp -> show.
// Only the Kalman filter is used, because it needs just the past frames.
// Shows [original | stabilized] with an FPS counter. Press q or Esc to quit.
// Prints the average FPS and a per-stage time breakdown at the end.
int run_live(cv::VideoCapture& source, const LiveOptions& options);
