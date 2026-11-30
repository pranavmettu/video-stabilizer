// frame_warper.hpp: shifts and rotates a frame to cancel camera shake.

#pragma once

#include <opencv2/core.hpp>

// Moves the frame by (dx, dy) pixels and rotates it by `angle` radians about the
// frame's center, then zooms in by `zoom` about the center (1.0 = no zoom).
// Zooming in pushes the black edges created by the move out of view.
// The output has the same size as the input.
cv::Mat warp_frame(const cv::Mat& frame, double dx, double dy, double angle,
                   double zoom = 1.0);
