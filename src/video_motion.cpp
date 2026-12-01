// video_motion.cpp

#include "video_motion.hpp"

#include <opencv2/imgproc.hpp>


cv::Mat shrink_to_tracking_size(const cv::Mat& frame) {
    cv::Mat small_frame;
    const int small_height = frame.rows * kTrackingWidth / frame.cols;
    cv::resize(frame, small_frame, cv::Size(kTrackingWidth, small_height));
    return small_frame;
}

Motion FrameMotionTracker::next(const cv::Mat& frame, double center_fraction) {
    // Optionally look at only the middle of the frame.
    cv::Mat view = frame;
    if (center_fraction < 1.0) {
        const int w = static_cast<int>(frame.cols * center_fraction);
        const int h = static_cast<int>(frame.rows * center_fraction);
        view = frame(cv::Rect((frame.cols - w) / 2, (frame.rows - h) / 2, w, h));
    }
    cv::Mat gray;
    cv::cvtColor(shrink_to_tracking_size(view), gray, cv::COLOR_BGR2GRAY);

    Motion m;  // the first frame stays "no motion"
    if (!previous_gray_.empty()) {
        const double to_full_res = static_cast<double>(view.cols) / kTrackingWidth;
        m = estimator_.estimate(tracker_.track(previous_gray_, gray));
        m.dx *= to_full_res;
        m.dy *= to_full_res;
        m = motion_about_point(m, view.cols / 2.0, view.rows / 2.0);
    }
    previous_gray_ = gray;  // `gray` is a fresh Mat each call, so sharing is safe
    return m;
}

std::vector<Motion> estimate_all_motions(cv::VideoCapture& cap, double center_fraction) {
    FrameMotionTracker tracker;
    std::vector<Motion> motions;
    cv::Mat frame;
    while (cap.read(frame)) {
        motions.push_back(tracker.next(frame, center_fraction));
    }
    return motions;
}
