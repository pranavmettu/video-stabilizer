// kalman.cpp

#include "kalman.hpp"

// One radian of rotation moves a point near the frame edge by roughly this many
// pixels. Used to give the angle filter noise values comparable to the pixel ones.
const double kPixelsPerRadian = 1000.0;

KalmanFilter1D::KalmanFilter1D(double process_noise, double measurement_noise)
    : q_(process_noise), r_(measurement_noise) {}

double KalmanFilter1D::update(double measured_position) {
    if (!started_) {
        // Start at the first measurement with zero velocity. We are fairly sure of
        // the position (as sure as one measurement) and unsure of the velocity.
        position_ = measured_position;
        velocity_ = 0.0;
        p00_ = r_;
        p01_ = p10_ = 0.0;
        p11_ = 1.0;
        started_ = true;
        return position_;
    }

    // ---- Predict: move forward one frame (time step dt = 1). ----
    // State transition F = [1 1; 0 1]:  position += velocity,  velocity unchanged.
    position_ += velocity_;

    // Covariance: P = F P F^T + Q, written out for the 2x2 case.
    // Q is the white-noise-acceleration model: q * [1/4 1/2; 1/2 1].
    const double new_p00 = p00_ + p01_ + p10_ + p11_ + 0.25 * q_;
    const double new_p01 = p01_ + p11_ + 0.5 * q_;
    const double new_p10 = p10_ + p11_ + 0.5 * q_;
    const double new_p11 = p11_ + q_;
    p00_ = new_p00;
    p01_ = new_p01;
    p10_ = new_p10;
    p11_ = new_p11;

    // ---- Update: correct the prediction using the measurement. ----
    // We only measure position, so H = [1 0].
    const double innovation = measured_position - position_;  // surprise
    const double s = p00_ + r_;                                // innovation variance
    const double gain_position = p00_ / s;                     // Kalman gain K = P H^T / S
    const double gain_velocity = p10_ / s;

    position_ += gain_position * innovation;
    velocity_ += gain_velocity * innovation;

    // Covariance: P = (I - K H) P.
    const double updated_p00 = (1.0 - gain_position) * p00_;
    const double updated_p01 = (1.0 - gain_position) * p01_;
    const double updated_p10 = p10_ - gain_velocity * p00_;
    const double updated_p11 = p11_ - gain_velocity * p01_;
    p00_ = updated_p00;
    p01_ = updated_p01;
    p10_ = updated_p10;
    p11_ = updated_p11;

    return position_;
}

TrajectoryKalman::TrajectoryKalman(double process_noise, double measurement_noise)
    : filter_x_(process_noise, measurement_noise),
      filter_y_(process_noise, measurement_noise),
      // The angle is in radians, so shrink its noise to match the pixel units.
      filter_angle_(process_noise / (kPixelsPerRadian * kPixelsPerRadian),
                    measurement_noise / (kPixelsPerRadian * kPixelsPerRadian)) {}

TrajectoryPoint TrajectoryKalman::update(const TrajectoryPoint& measured) {
    TrajectoryPoint out;
    out.x = filter_x_.update(measured.x);
    out.y = filter_y_.update(measured.y);
    out.angle = filter_angle_.update(measured.angle);
    // The zoom path is left as measured (no zoom correction). A causal filter
    // cannot tell a real zoom from jitter, and smoothing it made results worse
    // (it lags behind the zoom). The moving average does smooth the zoom.
    out.log_scale = measured.log_scale;
    return out;
}

std::vector<TrajectoryPoint> smooth_kalman(const std::vector<TrajectoryPoint>& trajectory,
                                           double process_noise,
                                           double measurement_noise) {
    TrajectoryKalman filter(process_noise, measurement_noise);
    std::vector<TrajectoryPoint> smoothed;
    smoothed.reserve(trajectory.size());
    for (const TrajectoryPoint& point : trajectory) {
        smoothed.push_back(filter.update(point));
    }
    return smoothed;
}
