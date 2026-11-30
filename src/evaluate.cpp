// evaluate.cpp

#include "evaluate.hpp"

#include <algorithm>
#include <iostream>
#include <vector>

#include <opencv2/imgproc.hpp>
#include <opencv2/videoio.hpp>

#include "feature_tracker.hpp"
#include "metrics.hpp"
#include "motion_estimator.hpp"
#include "trajectory.hpp"
#include "video_motion.hpp"

namespace {

// Check the cropping ratio on every Nth frame only: it is slow and changes little.
const int kCroppingEveryNthFrame = 10;

// Fraction of pixels that are not pure black (black = created by warping).
double non_black_fraction(const cv::Mat& gray) {
    return static_cast<double>(cv::countNonZero(gray > 2)) / gray.total();
}

// How much of the original view is still visible in `output`, for one frame pair.
//   cropping = (share of output that is not black border) / (zoom factor)^2
// The zoom factor is found by tracking points from the original into the output
// and fitting a similarity transform: its scale is the zoom. (Zoom in = lose edges.)
double cropping_for_frame(const cv::Mat& original, const cv::Mat& output,
                          const FeatureTracker& tracker, const MotionEstimator& estimator) {
    cv::Mat original_gray, output_gray;
    cv::cvtColor(shrink_to_tracking_size(original), original_gray, cv::COLOR_BGR2GRAY);
    cv::cvtColor(shrink_to_tracking_size(output), output_gray, cv::COLOR_BGR2GRAY);

    const Motion m = estimator.estimate(tracker.track(original_gray, output_gray));
    const double scale = m.valid ? m.scale : 1.0;

    const double valid_share =
        non_black_fraction(output_gray) / std::max(non_black_fraction(original_gray), 1e-6);
    return std::min(1.0, valid_share / (scale * scale));
}

}  // namespace

EvaluationResult evaluate_video(const std::string& video_path,
                                const std::string& reference_path) {
    EvaluationResult result;
    cv::VideoCapture video(video_path);
    cv::VideoCapture reference(reference_path);
    if (!video.isOpened() || !reference.isOpened()) {
        std::cerr << "Could not open " << video_path << " or " << reference_path << "\n";
        return result;
    }

    // Pass 1: ITF and cropping ratio, frame by frame against the original.
    FeatureTracker tracker;
    MotionEstimator estimator;
    InterframeFidelity itf;
    double cropping_total = 0.0;
    int cropping_samples = 0;
    cv::Mat frame, original;
    for (int i = 0; video.read(frame) && reference.read(original); ++i) {
        itf.add(frame);
        if (i % kCroppingEveryNthFrame == 0) {
            cropping_total += cropping_for_frame(original, frame, tracker, estimator);
            ++cropping_samples;
        }
    }
    result.itf = itf.average();
    result.cropping_ratio = cropping_samples > 0 ? cropping_total / cropping_samples : 0.0;

    // Pass 2: stability score from the camera path of the video itself.
    // Use only the middle of each frame so black borders don't mislead the tracker.
    cv::VideoCapture again(video_path);
    const std::vector<Motion> motions = estimate_all_motions(again, 0.5);
    result.stability = stability_score(accumulate_trajectory(motions));

    result.ok = true;
    return result;
}
