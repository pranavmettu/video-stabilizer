// video_motion.cpp

#include "video_motion.hpp"

#include <opencv2/imgproc.hpp>

#include "feature_tracker.hpp"

cv::Mat shrink_to_tracking_size(const cv::Mat& frame) {
    cv::Mat small_frame;
    const int small_height = frame.rows * kTrackingWidth / frame.cols;
    cv::resize(frame, small_frame, cv::Size(kTrackingWidth, small_height));
    return small_frame;
}

std::vector<Motion> estimate_all_motions(cv::VideoCapture& cap, double center_fraction) {
    FeatureTracker tracker;
    MotionEstimator estimator;
    std::vector<Motion> motions;
    cv::Mat frame, gray, previous_gray;

    while (cap.read(frame)) {
        // Optionally look at only the middle of the frame.
        cv::Mat view = frame;
        if (center_fraction < 1.0) {
            const int w = static_cast<int>(frame.cols * center_fraction);
            const int h = static_cast<int>(frame.rows * center_fraction);
            view = frame(cv::Rect((frame.cols - w) / 2, (frame.rows - h) / 2, w, h));
        }
        cv::cvtColor(shrink_to_tracking_size(view), gray, cv::COLOR_BGR2GRAY);

        Motion m;  // frame 0 stays "no motion"
        if (!previous_gray.empty()) {
            const double to_full_res = static_cast<double>(view.cols) / kTrackingWidth;
            m = estimator.estimate(tracker.track(previous_gray, gray));
            m.dx *= to_full_res;
            m.dy *= to_full_res;
            m = motion_about_point(m, view.cols / 2.0, view.rows / 2.0);
        }
        motions.push_back(m);
        gray.copyTo(previous_gray);  // copy, because `gray` is overwritten next loop
    }
    return motions;
}
