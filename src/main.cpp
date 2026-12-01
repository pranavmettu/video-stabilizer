// main.cpp: command-line entry point.
//
//   ./stabilize <video> -o <out.mp4> [--smoother avg|kalman] [--radius 30] [--crop 0.1]
//               [--side-by-side] [--trajectory-csv <file.csv>]   stabilize
//   ./stabilize --webcam [--crop 0.1] [-o <recording.mp4>]       live, from the camera
//   ./stabilize <video> --live [--no-display] [--max-frames N]   live mode on a file
//   ./stabilize <video> --motion-csv <file.csv>                  per-frame motion
//   ./stabilize <video> -o <out.mp4> --debug-tracks              draw tracked points
//   ./stabilize <video> --evaluate [--reference <orig>]          score a video

#include <cmath>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/videoio.hpp>

#include "evaluate.hpp"
#include "feature_tracker.hpp"
#include "frame_warper.hpp"
#include "kalman.hpp"
#include "live.hpp"
#include "metrics.hpp"
#include "motion_estimator.hpp"
#include "trajectory.hpp"
#include "video_motion.hpp"

struct Options {
    std::string input_path;
    std::string output_path = "results/stable.mp4";
    bool output_given = false;        // did the user pass -o?
    std::string motion_csv_path;      // empty = not requested
    std::string trajectory_csv_path;  // empty = not requested
    std::string smoother = "avg";
    int radius = 30;                  // moving-average window radius, in frames
    double kalman_q = 0.01;           // Kalman process noise (see kalman.hpp)
    double kalman_r = 100.0;          // Kalman measurement noise
    bool crop_given = false;          // did the user pass --crop?
    double crop = 0.0;                // fraction of width/height zoomed away (0 = off)
    bool side_by_side = false;
    bool smooth_scale = true;  // --no-scale-smoothing turns it off (for comparisons)
    bool debug_tracks = false;
    bool webcam = false;              // live mode from the camera
    bool live = false;                // live mode from the input video file (for testing)
    int camera_index = 0;             // which camera, for --webcam
    bool no_display = false;          // live mode without a window (timing runs)
    int max_frames = 0;               // live mode: stop after N frames (0 = no limit)
    bool evaluate = false;            // score the input video instead of stabilizing it
    std::string reference_path;       // original video for --evaluate (default: the input)
};

// MP4 output is lossy. For benchmarking we want exact pixels, so .mkv output is
// written with the lossless FFV1 codec.
int fourcc_for(const std::string& path) {
    const bool lossless = path.size() >= 4 && path.substr(path.size() - 4) == ".mkv";
    return lossless ? cv::VideoWriter::fourcc('F', 'F', 'V', '1')
                    : cv::VideoWriter::fourcc('m', 'p', '4', 'v');
}

// Returns false if the arguments are unusable.
bool parse_args(int argc, char** argv, Options& options) {
    if (argc < 2) {
        return false;
    }
    // The first argument is the input video, unless it is a flag (e.g. --webcam).
    int first_flag = 1;
    if (argv[1][0] != '-') {
        options.input_path = argv[1];
        first_flag = 2;
    }
    for (int i = first_flag; i < argc; ++i) {
        const std::string arg = argv[i];
        const bool has_value = i + 1 < argc;
        if (arg == "-o" && has_value) {
            options.output_path = argv[++i];
            options.output_given = true;
        } else if (arg == "--motion-csv" && has_value) {
            options.motion_csv_path = argv[++i];
        } else if (arg == "--trajectory-csv" && has_value) {
            options.trajectory_csv_path = argv[++i];
        } else if (arg == "--smoother" && has_value) {
            options.smoother = argv[++i];
        } else if (arg == "--radius" && has_value) {
            options.radius = std::stoi(argv[++i]);
        } else if (arg == "--q" && has_value) {
            options.kalman_q = std::stod(argv[++i]);
        } else if (arg == "--r" && has_value) {
            options.kalman_r = std::stod(argv[++i]);
        } else if (arg == "--crop" && has_value) {
            options.crop = std::stod(argv[++i]);
            options.crop_given = true;
        } else if (arg == "--side-by-side") {
            options.side_by_side = true;
        } else if (arg == "--no-scale-smoothing") {
            options.smooth_scale = false;
        } else if (arg == "--webcam") {
            options.webcam = true;
        } else if (arg == "--camera" && has_value) {
            options.camera_index = std::stoi(argv[++i]);
        } else if (arg == "--live") {
            options.live = true;
        } else if (arg == "--no-display") {
            options.no_display = true;
        } else if (arg == "--max-frames" && has_value) {
            options.max_frames = std::stoi(argv[++i]);
        } else if (arg == "--debug-tracks") {
            options.debug_tracks = true;
        } else if (arg == "--evaluate") {
            options.evaluate = true;
        } else if (arg == "--reference" && has_value) {
            options.reference_path = argv[++i];
        } else {
            std::cerr << "Unknown or incomplete argument: " << arg << "\n";
            return false;
        }
    }
    if (options.input_path.empty() && !options.webcam) {
        return false;  // nothing to read from
    }
    return true;
}

// Live mode: stabilize the camera (or a file, with --live) frame by frame.
int run_live_mode(const Options& options) {
    cv::VideoCapture source;
    if (options.webcam) {
        // On a Mac the first run asks for camera permission (see README / PLAN Week 6).
        source.open(options.camera_index, cv::CAP_AVFOUNDATION);
        if (!source.isOpened()) {
            std::cerr << "Could not open camera " << options.camera_index << ".\n"
                      << "On macOS: System Settings > Privacy & Security > Camera, allow\n"
                      << "your terminal (or VS Code), then run this again.\n";
            return 1;
        }
        source.set(cv::CAP_PROP_FRAME_WIDTH, 1280);   // ask for 720p; the camera may differ
        source.set(cv::CAP_PROP_FRAME_HEIGHT, 720);
    } else if (!source.open(options.input_path)) {
        std::cerr << "Could not open " << options.input_path << "\n";
        return 1;
    }
    std::cout << "Live mode (Kalman smoother). Camera/video size: "
              << source.get(cv::CAP_PROP_FRAME_WIDTH) << "x"
              << source.get(cv::CAP_PROP_FRAME_HEIGHT) << "\n";

    LiveOptions live;
    live.kalman_q = options.kalman_q;
    live.kalman_r = options.kalman_r;
    live.crop = options.crop_given ? options.crop : 0.1;  // hide borders by default
    live.is_camera = options.webcam;
    live.show_window = !options.no_display;
    live.max_frames = options.max_frames;
    if (options.output_given) {
        live.record_path = options.output_path;
    }
    return run_live(source, live);
}

// Tracks features between consecutive frames and draws them.
// Green dot = where a feature is now. Orange trail = where it has been.
int draw_tracks(cv::VideoCapture& cap, cv::VideoWriter& writer, int out_width,
                int out_height) {
    FeatureTracker tracker;
    cv::Mat frame, gray, previous_gray;
    cv::Mat trails = cv::Mat::zeros(out_height, out_width, CV_8UC3);
    int written = 0;

    while (cap.read(frame)) {
        cv::Mat small_frame = shrink_to_tracking_size(frame);
        cv::cvtColor(small_frame, gray, cv::COLOR_BGR2GRAY);

        if (!previous_gray.empty()) {
            TrackedPoints points = tracker.track(previous_gray, gray);

            trails *= 0.9;  // fade old trails a little each frame
            for (size_t i = 0; i < points.current.size(); ++i) {
                cv::line(trails, points.previous[i], points.current[i],
                         cv::Scalar(0, 200, 255), 2);  // BGR: orange
            }
            cv::add(small_frame, trails, small_frame);  // overlay trails
            for (const cv::Point2f& p : points.current) {
                cv::circle(small_frame, p, 3, cv::Scalar(0, 255, 0), -1);
            }
        }

        writer.write(small_frame);
        ++written;
        gray.copyTo(previous_gray);  // copy, because `gray` is overwritten next loop
    }
    return written;
}

bool write_motion_csv(const std::vector<Motion>& motions, const std::string& path) {
    std::ofstream csv(path);  // like open(path, "w") in Python
    if (!csv.is_open()) {
        std::cerr << "Could not open " << path << " for writing\n";
        return false;
    }
    csv << "frame,dx,dy,da,scale,inliers,valid\n";
    for (size_t i = 1; i < motions.size(); ++i) {  // skip frame 0 (no motion)
        const Motion& m = motions[i];
        csv << i << ',' << m.dx << ',' << m.dy << ',' << m.da << ',' << m.scale << ','
            << m.inliers << ',' << (m.valid ? 1 : 0) << '\n';
    }
    return true;
}

bool write_trajectory_csv(const std::vector<TrajectoryPoint>& raw,
                          const std::vector<TrajectoryPoint>& smooth,
                          const std::string& path) {
    std::ofstream csv(path);
    if (!csv.is_open()) {
        std::cerr << "Could not open " << path << " for writing\n";
        return false;
    }
    csv << "frame,raw_x,raw_y,raw_a,smooth_x,smooth_y,smooth_a,raw_logs,smooth_logs\n";
    for (size_t i = 0; i < raw.size(); ++i) {
        csv << i << ',' << raw[i].x << ',' << raw[i].y << ',' << raw[i].angle << ','
            << smooth[i].x << ',' << smooth[i].y << ',' << smooth[i].angle << ','
            << raw[i].log_scale << ',' << smooth[i].log_scale << '\n';
    }
    return true;
}

// Pass 2: re-read the video, shift/rotate each frame by (smooth - raw), write it.
// With side_by_side, each output frame is [original | stabilized], both at half size.
int write_stabilized_video(cv::VideoCapture& cap, cv::VideoWriter& writer,
                          const std::vector<TrajectoryPoint>& raw,
                          const std::vector<TrajectoryPoint>& smooth,
                          bool side_by_side, double zoom, bool smooth_scale) {
    cv::Mat frame;
    size_t i = 0;
    InterframeFidelity itf_before, itf_after;  // measured in memory, before encoding
    while (i < raw.size() && cap.read(frame)) {
        // Correction = where the camera SHOULD have been minus where it was.
        const double dx = smooth[i].x - raw[i].x;
        const double dy = smooth[i].y - raw[i].y;
        const double da = smooth[i].angle - raw[i].angle;
        // Zoom correction: undo the shaky zoom, keep the smooth zoom. Logs subtract
        // to a ratio once we undo the log with exp(). Multiplied into the crop zoom.
        const double zoom_fix =
            smooth_scale ? std::exp(smooth[i].log_scale - raw[i].log_scale) : 1.0;
        cv::Mat stable = warp_frame(frame, dx, dy, da, zoom * zoom_fix);
        itf_before.add(frame);
        itf_after.add(stable);

        if (side_by_side) {
            const cv::Size half(frame.cols / 2, frame.rows / 2);
            cv::Mat left, right, both;
            cv::resize(frame, left, half);
            cv::resize(stable, right, half);
            cv::hconcat(left, right, both);
            writer.write(both);
        } else {
            writer.write(stable);
        }
        ++i;
    }
    std::cout << "ITF (higher = steadier): original " << itf_before.average()
              << " dB, stabilized " << itf_after.average() << " dB\n";
    return static_cast<int>(i);
}

int run_stabilize(const Options& options, cv::VideoCapture& cap, int width, int height,
                  double fps) {
    if (options.smoother != "avg" && options.smoother != "kalman") {
        std::cerr << "Unknown smoother '" << options.smoother << "' (use avg or kalman)\n";
        return 1;
    }
    if (options.crop < 0.0 || options.crop >= 0.5) {
        std::cerr << "--crop must be between 0 and 0.5\n";
        return 1;
    }

    std::cout << "Pass 1: estimating motion...\n";
    const std::vector<Motion> motions = estimate_all_motions(cap);
    if (!options.motion_csv_path.empty() &&
        !write_motion_csv(motions, options.motion_csv_path)) {
        return 1;
    }

    const std::vector<TrajectoryPoint> raw = accumulate_trajectory(motions);
    const std::vector<TrajectoryPoint> smooth =
        options.smoother == "kalman"
            ? smooth_kalman(raw, options.kalman_q, options.kalman_r)
            : smooth_moving_average(raw, options.radius);
    if (!options.trajectory_csv_path.empty() &&
        !write_trajectory_csv(raw, smooth, options.trajectory_csv_path)) {
        return 1;
    }

    const int out_width = options.side_by_side ? (width / 2) * 2 : width;
    const int out_height = options.side_by_side ? height / 2 : height;
    cv::VideoWriter writer(options.output_path,
                           fourcc_for(options.output_path), fps,
                           cv::Size(out_width, out_height));
    if (!writer.isOpened()) {
        std::cerr << "Could not open " << options.output_path << " for writing\n";
        return 1;
    }

    std::cout << "Pass 2: warping frames...\n";
    cv::VideoCapture cap_again(options.input_path);  // start over from frame 0
    // --crop 0.1 keeps 90% of the width and height (5% trimmed per side),
    // so zoom in by 1 / (1 - 0.1).
    const double zoom = 1.0 / (1.0 - options.crop);
    const int written = write_stabilized_video(cap_again, writer, raw, smooth,
                                               options.side_by_side, zoom,
                                               options.smooth_scale);
    std::cout << "Wrote " << written << " frames to " << options.output_path << "\n";
    return 0;
}

int main(int argc, char** argv) {
    Options options;
    if (!parse_args(argc, argv, options)) {
        std::cerr << "Usage: " << argv[0] << " <input video> [-o <out.mp4>]"
                  << " [--smoother avg|kalman] [--radius N] [--q Q] [--r R]"
                  << " [--crop 0.1] [--side-by-side] [--no-scale-smoothing]"
                  << " [--trajectory-csv <file>] [--motion-csv <file>]"
                  << " [--debug-tracks]\n"
                  << "       " << argv[0]
                  << " --webcam [--camera N] [--q Q] [--r R] [--crop 0.1] [-o <recording.mp4>]\n"
                  << "       " << argv[0]
                  << " <video> --live [--no-display] [--max-frames N]  (live mode on a file)\n"
                  << "       " << argv[0]
                  << " <stabilized video> --evaluate [--reference <original video>]\n";
        return 1;
    }

    // Score a video: prints "itf_db,stability,cropping_ratio" on one line.
    if (options.evaluate) {
        const std::string reference =
            options.reference_path.empty() ? options.input_path : options.reference_path;
        const EvaluationResult result = evaluate_video(options.input_path, reference);
        if (!result.ok) {
            return 1;
        }
        std::cout << "itf_db,stability,cropping_ratio\n"
                  << result.itf << ',' << result.stability << ',' << result.cropping_ratio
                  << "\n";
        return 0;
    }

    if (options.webcam || options.live) {
        return run_live_mode(options);
    }

    cv::VideoCapture cap(options.input_path);
    if (!cap.isOpened()) {
        std::cerr << "Could not open " << options.input_path << "\n";
        return 1;
    }
    const int width = static_cast<int>(cap.get(cv::CAP_PROP_FRAME_WIDTH));
    const int height = static_cast<int>(cap.get(cv::CAP_PROP_FRAME_HEIGHT));
    const double fps = cap.get(cv::CAP_PROP_FPS);
    std::cout << "Resolution: " << width << "x" << height << "  FPS: " << fps
              << "  Frames: " << static_cast<int>(cap.get(cv::CAP_PROP_FRAME_COUNT))
              << "\n";

    if (options.debug_tracks) {
        const int out_height = height * kTrackingWidth / width;
        cv::VideoWriter writer(options.output_path,
                               cv::VideoWriter::fourcc('m', 'p', '4', 'v'), fps,
                               cv::Size(kTrackingWidth, out_height));
        if (!writer.isOpened()) {
            std::cerr << "Could not open " << options.output_path << " for writing\n";
            return 1;
        }
        const int written = draw_tracks(cap, writer, kTrackingWidth, out_height);
        std::cout << "Wrote " << written << " frames to " << options.output_path << "\n";
        return 0;
    }

    // Motion CSV only (no -o video): handy for plotting.
    if (!options.motion_csv_path.empty() && !options.output_given) {
        const std::vector<Motion> motions = estimate_all_motions(cap);
        if (!write_motion_csv(motions, options.motion_csv_path)) {
            return 1;
        }
        std::cout << "Wrote " << motions.size() - 1 << " motion rows to "
                  << options.motion_csv_path << "\n";
        return 0;
    }

    return run_stabilize(options, cap, width, height, fps);
}
