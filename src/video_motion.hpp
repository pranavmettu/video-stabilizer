// video_motion.hpp: estimate the camera motion of a whole video.

#pragma once

#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/videoio.hpp>

#include "feature_tracker.hpp"
#include "motion_estimator.hpp"

// Tracking runs on a shrunken frame because 1080x1920 is slow and not needed.
const int kTrackingWidth = 480;

// Shrinks a frame to kTrackingWidth pixels wide (same aspect ratio).
cv::Mat shrink_to_tracking_size(const cv::Mat& frame);

// Estimates camera motion one frame at a time (what a live camera needs).
// Call next() with each frame in order; it remembers the previous frame itself.
class FrameMotionTracker {
public:
    // Returns the motion from the previous frame to this one (about the frame center,
    // in pixels of the frame as given). The first frame returns "no motion".
    // center_fraction < 1 looks at only the middle of the frame (see below).
    Motion next(const cv::Mat& frame, double center_fraction = 1.0);

private:
    FeatureTracker tracker_;
    MotionEstimator estimator_;
    cv::Mat previous_gray_;
};

// Estimates the camera motion between every pair of consecutive frames.
// Result has one Motion per frame: motions[i] is the motion from frame i-1 to
// frame i, and motions[0] is all zeros (the first frame has no previous frame).
// dx and dy are in pixels of the frame as read (we track on a shrunken copy and
// scale back up), expressed as rotation about the frame center.
//
// center_fraction < 1 uses only the middle part of each frame (e.g. 0.5 = the
// middle half of the width and height). Use it on stabilized videos so black
// borders don't confuse the tracker.
std::vector<Motion> estimate_all_motions(cv::VideoCapture& cap,
                                         double center_fraction = 1.0);
