// live.cpp: real-time stabilization loop.

#include "live.hpp"

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <iomanip>
#include <iostream>
#include <memory>
#include <mutex>
#include <sstream>
#include <thread>

#include <opencv2/core.hpp>
#include <opencv2/highgui.hpp>
#include <opencv2/imgproc.hpp>

#include "frame_warper.hpp"
#include "kalman.hpp"
#include "trajectory.hpp"
#include "video_motion.hpp"

namespace {

using Clock = std::chrono::steady_clock;

double seconds_since(const Clock::time_point& start) {
    return std::chrono::duration<double>(Clock::now() - start).count();
}

// Reads a camera on its own thread so waiting for the next camera frame overlaps with
// our processing and the window update (cv::waitKey alone takes ~17 ms on macOS).
// The main loop always gets the NEWEST frame; if it is ever too slow, older frames are
// skipped instead of piling up (a live view should show "now", not the past).
class FrameGrabber {
public:
    FrameGrabber(cv::VideoCapture& source, double give_up_seconds)
        : source_(source), give_up_seconds_(give_up_seconds), thread_(&FrameGrabber::run, this) {}

    ~FrameGrabber() {
        stop_ = true;
        thread_.join();
    }

    // Waits for a frame newer than the last one returned. Returns false when the
    // camera has stopped giving frames.
    bool next(cv::Mat& frame) {
        std::unique_lock<std::mutex> lock(mutex_);
        ready_.wait(lock, [this] { return has_new_frame_ || finished_; });
        if (!has_new_frame_) {
            return false;
        }
        frame = latest_;  // the grabber replaces latest_ with a new Mat, never edits it
        has_new_frame_ = false;
        return true;
    }

    int frames_captured() const { return captured_; }

private:
    void run() {
        cv::Mat frame;
        Clock::time_point last_good_read = Clock::now();
        while (!stop_) {
            if (source_.read(frame) && !frame.empty()) {
                last_good_read = Clock::now();
                {
                    std::lock_guard<std::mutex> lock(mutex_);
                    latest_ = frame.clone();  // `frame` is reused by the next read()
                    has_new_frame_ = true;
                    ++captured_;
                }
                ready_.notify_one();
            } else if (seconds_since(last_good_read) > give_up_seconds_) {
                break;  // a camera often returns nothing while warming up; this is too long
            } else {
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
            }
        }
        {
            std::lock_guard<std::mutex> lock(mutex_);
            finished_ = true;
        }
        ready_.notify_all();
    }

    cv::VideoCapture& source_;
    double give_up_seconds_;
    std::mutex mutex_;
    std::condition_variable ready_;
    cv::Mat latest_;
    bool has_new_frame_ = false;
    bool finished_ = false;
    std::atomic<bool> stop_{false};
    std::atomic<int> captured_{0};
    std::thread thread_;  // last, so everything above exists before the thread starts
};

// Total time spent in each stage of the loop, to see what is slow.
struct StageTimes {
    double read = 0.0;
    double motion = 0.0;  // feature tracking + RANSAC (the expensive part)
    double kalman = 0.0;
    double warp = 0.0;
    double compose = 0.0;  // building the side-by-side image + labels
    double window = 0.0;   // cv::imshow
    double key = 0.0;      // cv::waitKey (keyboard check; also runs the window system)
    double record = 0.0;   // writing the recording, if any
};

void print_summary(int frames, double total_seconds, const StageTimes& t) {
    if (frames == 0) {
        std::cout << "No frames processed.\n";
        return;
    }
    const double ms = 1000.0 / frames;  // seconds in total -> ms per frame
    std::cout << std::fixed << std::setprecision(1);
    std::cout << "Processed " << frames << " frames in " << total_seconds << " s: "
              << frames / total_seconds << " FPS average\n"
              << "Per-frame time (ms): read " << t.read * ms << ", motion " << t.motion * ms
              << ", kalman " << t.kalman * ms << ", warp " << t.warp * ms << ", compose "
              << t.compose * ms << ", imshow " << t.window * ms << ", waitKey " << t.key * ms
              << ", record " << t.record * ms << "\n";
}

// Builds [original | stabilized] at half size each, with the FPS written on it.
cv::Mat make_side_by_side(const cv::Mat& original, const cv::Mat& stable, double fps) {
    const cv::Size half(original.cols / 2, original.rows / 2);
    cv::Mat left, right, both;
    cv::resize(original, left, half);
    cv::resize(stable, right, half);
    cv::hconcat(left, right, both);
    cv::putText(both, "original", cv::Point(10, 25), cv::FONT_HERSHEY_SIMPLEX, 0.7,
                cv::Scalar(255, 255, 255), 2);
    cv::putText(both, "stabilized", cv::Point(half.width + 10, 25),
                cv::FONT_HERSHEY_SIMPLEX, 0.7, cv::Scalar(255, 255, 255), 2);
    std::ostringstream label;
    label << std::fixed << std::setprecision(1) << fps << " FPS";
    cv::putText(both, label.str(), cv::Point(10, both.rows - 15), cv::FONT_HERSHEY_SIMPLEX,
                0.7, cv::Scalar(0, 255, 0), 2);
    return both;
}

}  // namespace

int run_live(cv::VideoCapture& source, const LiveOptions& options) {
    if (options.crop < 0.0 || options.crop >= 0.5) {
        std::cerr << "--crop must be between 0 and 0.5\n";
        return 1;
    }
    const double zoom = 1.0 / (1.0 - options.crop);

    FrameMotionTracker tracker;
    TrajectoryKalman kalman(options.kalman_q, options.kalman_r);
    TrajectoryPoint raw_path;  // where the camera has gone so far (running sum)

    cv::VideoWriter recorder;
    StageTimes times;
    int frames = 0;
    double recent_fps = 0.0;  // FPS over the last few frames, for the on-screen label
    const Clock::time_point run_start = Clock::now();
    // When the last frame finished. We time the run up to here, so waiting at the end
    // for a camera that stopped (up to 5 s) does not make the FPS look lower.
    Clock::time_point last_frame_done = run_start;
    Clock::time_point window_start = run_start;
    int window_frames = 0;

    // A camera gets its own reader thread; a file is read in order, frame by frame.
    std::unique_ptr<FrameGrabber> grabber;
    if (options.is_camera) {
        grabber = std::make_unique<FrameGrabber>(source, 5.0);
    }
    cv::Mat frame;
    while (options.max_frames == 0 || frames < options.max_frames) {
        Clock::time_point t0 = Clock::now();
        const bool got_frame = grabber ? grabber->next(frame)
                                       : (source.read(frame) && !frame.empty());
        if (!got_frame) {
            std::cerr << (options.is_camera ? "The camera stopped giving frames.\n"
                                            : "End of video.\n");
            break;
        }
        times.read += seconds_since(t0);

        // 1. Motion since the previous frame, added to the running camera path.
        t0 = Clock::now();
        const Motion motion = tracker.next(frame);
        raw_path = add_motion(raw_path, motion);
        times.motion += seconds_since(t0);

        // 2. Smooth the path using only the past (causal), then work out the correction.
        t0 = Clock::now();
        const TrajectoryPoint smooth_path = kalman.update(raw_path);
        times.kalman += seconds_since(t0);

        // 3. Apply correction = where the camera SHOULD be minus where it is.
        t0 = Clock::now();
        const cv::Mat stable =
            warp_frame(frame, smooth_path.x - raw_path.x, smooth_path.y - raw_path.y,
                       smooth_path.angle - raw_path.angle, zoom);
        times.warp += seconds_since(t0);

        // 4. Show it (and optionally record it).
        t0 = Clock::now();
        const cv::Mat both = make_side_by_side(frame, stable, recent_fps);
        times.compose += seconds_since(t0);
        t0 = Clock::now();
        if (!options.record_path.empty()) {
            if (!recorder.isOpened()) {
                // .mkv = lossless FFV1 (exact pixels, for testing); anything else = mp4v.
                const std::string& p = options.record_path;
                const bool lossless = p.size() >= 4 && p.substr(p.size() - 4) == ".mkv";
                const int codec = lossless ? cv::VideoWriter::fourcc('F', 'F', 'V', '1')
                                           : cv::VideoWriter::fourcc('m', 'p', '4', 'v');
                recorder.open(p, codec, 30.0, both.size());
                if (!recorder.isOpened()) {
                    std::cerr << "Could not open " << options.record_path << " for writing\n";
                    return 1;
                }
            }
            recorder.write(both);
        }
        times.record += seconds_since(t0);
        bool quit = false;
        if (options.show_window) {
            t0 = Clock::now();
            cv::imshow("Video stabilizer (q to quit)", both);
            times.window += seconds_since(t0);
            t0 = Clock::now();
            const int key = cv::waitKey(1);
            quit = (key == 'q' || key == 27);  // 27 = Esc
            times.key += seconds_since(t0);
        }

        ++frames;
        ++window_frames;
        last_frame_done = Clock::now();
        if (window_frames == 15) {  // refresh the FPS label every 15 frames
            recent_fps = window_frames / seconds_since(window_start);
            window_start = Clock::now();
            window_frames = 0;
        }
        if (quit) {
            break;
        }
    }

    print_summary(frames, std::chrono::duration<double>(last_frame_done - run_start).count(),
                  times);
    if (grabber) {
        std::cout << "Camera frames captured: " << grabber->frames_captured()
                  << ", skipped because we were busy: " << grabber->frames_captured() - frames
                  << "\n";
    }
    return 0;
}
