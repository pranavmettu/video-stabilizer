// kalman.hpp: Kalman-filter smoothing of the camera path.

#pragma once

#include <vector>

#include "trajectory.hpp"  // for TrajectoryPoint

// A 1D Kalman filter with a constant-velocity model.
//   State:        [position, velocity]
//   Predict:      position moves by velocity each frame; velocity stays the same,
//                 but we admit it can change a little (process noise Q).
//   Update:       blend the prediction with the measured position, trusting the
//                 measurement less when measurement noise R is large.
// It is CAUSAL: each output uses only the current and past measurements, so it
// could run live on a webcam. (A moving average needs future frames.)
class KalmanFilter1D {
public:
    // process_noise (Q):     how much the camera velocity may change per frame.
    //                        Bigger = follows the measurements more closely.
    // measurement_noise (R): variance of the error in each measured position.
    //                        Bigger = smoother output that lags more.
    KalmanFilter1D(double process_noise, double measurement_noise);

    // Feed in the next measured position; returns the filtered position.
    // The first call sets the starting state.
    double update(double measured_position);

private:
    double q_;
    double r_;
    bool started_ = false;
    double position_ = 0.0;
    double velocity_ = 0.0;
    // 2x2 covariance matrix of the state (how unsure we are), stored as 4 numbers:
    //   [ p00 p01 ]
    //   [ p10 p11 ]
    double p00_ = 1.0, p01_ = 0.0, p10_ = 0.0, p11_ = 1.0;
};

// Filters a camera path one point at a time: three KalmanFilter1D (x, y, angle).
// Because the filter is causal, feeding points as they arrive gives exactly the
// same answers as smooth_kalman below. This is what the webcam mode uses.
class TrajectoryKalman {
public:
    TrajectoryKalman(double process_noise, double measurement_noise);

    // Feed the newest camera position; returns the smoothed position.
    // log_scale is passed through unchanged (see smooth_kalman).
    TrajectoryPoint update(const TrajectoryPoint& measured);

private:
    KalmanFilter1D filter_x_, filter_y_, filter_angle_;
};

// Runs one KalmanFilter1D each for x, y and angle over the whole path.
// Same length as the input. The log scale is passed through unchanged. The angle (radians) is rescaled internally so the
// same Q and R values mean about the same thing for angle as for pixels.
std::vector<TrajectoryPoint> smooth_kalman(const std::vector<TrajectoryPoint>& trajectory,
                                           double process_noise,
                                           double measurement_noise);
