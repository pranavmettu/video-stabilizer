// test_stabilizer.cpp: small unit tests for the math (no GoogleTest needed).
//
// Each test feeds in a path we know the answer for and checks the output.
// Run:  ctest --test-dir build --output-on-failure   (or ./build/test_stabilizer)

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <random>
#include <vector>

#include <opencv2/core.hpp>

#include "frame_warper.hpp"
#include "kalman.hpp"
#include "metrics.hpp"
#include "motion_estimator.hpp"
#include "trajectory.hpp"

namespace {

int failures = 0;

// Records a failure (and keeps going) so one run shows every problem.
void check(bool condition, const std::string& what) {
    if (!condition) {
        std::cout << "FAIL: " << what << "\n";
        ++failures;
    }
}

bool near(double a, double b, double tolerance) {
    return std::fabs(a - b) <= tolerance;
}

// A path that moves in x only: x[i] = value_at(i).
std::vector<TrajectoryPoint> path_from_x(const std::vector<double>& xs) {
    std::vector<TrajectoryPoint> path;
    for (double x : xs) {
        TrajectoryPoint p;
        p.x = x;
        path.push_back(p);
    }
    return path;
}

// A noisy straight line: x[i] = slope * i + noise, noise ~ N(0, sigma).
std::vector<TrajectoryPoint> noisy_ramp(int n, double slope, double sigma, unsigned seed) {
    std::mt19937 random(seed);
    std::normal_distribution<double> noise(0.0, sigma);
    std::vector<double> xs;
    for (int i = 0; i < n; ++i) {
        xs.push_back(slope * i + noise(random));
    }
    return path_from_x(xs);
}

// How far the path is from the true line x = slope * i, averaged (RMS) over the
// second half (after the filter has settled).
double rms_error_from_ramp(const std::vector<TrajectoryPoint>& path, double slope) {
    double sum = 0.0;
    int count = 0;
    for (size_t i = path.size() / 2; i < path.size(); ++i) {
        const double error = path[i].x - slope * static_cast<double>(i);
        sum += error * error;
        ++count;
    }
    return std::sqrt(sum / count);
}

// ---- trajectory ----

void test_accumulate_is_running_sum() {
    std::vector<Motion> motions(4);
    for (int i = 0; i < 4; ++i) {
        motions[i].dx = 1.0 + i;   // 1, 2, 3, 4
        motions[i].dy = -1.0;
        motions[i].da = 0.01;
        motions[i].scale = 1.0;
    }
    const std::vector<TrajectoryPoint> path = accumulate_trajectory(motions);
    check(path.size() == 4, "accumulate keeps the length");
    check(near(path[3].x, 10.0, 1e-9), "x is 1+2+3+4 = 10");
    check(near(path[3].y, -4.0, 1e-9), "y is the running sum of -1");
    check(near(path[3].angle, 0.04, 1e-9), "angle is the running sum");
    check(near(path[3].log_scale, 0.0, 1e-12), "scale 1 adds log(1) = 0");
}

void test_zoom_in_then_out_cancels() {
    std::vector<Motion> motions(2);
    motions[0].scale = 1.25;
    motions[1].scale = 1.0 / 1.25;
    const std::vector<TrajectoryPoint> path = accumulate_trajectory(motions);
    check(near(path[1].log_scale, 0.0, 1e-12), "zoom in then out returns to log scale 0");
}

void test_invalid_motion_adds_nothing() {
    std::vector<Motion> motions(3);
    motions[1].dx = 5.0;
    motions[1].valid = true;
    // motions[0] and [2] are default-constructed: valid == false, all zero, scale 1.
    const std::vector<TrajectoryPoint> path = accumulate_trajectory(motions);
    check(near(path[0].x, 0.0, 1e-12) && near(path[2].x, 5.0, 1e-12),
          "default (invalid) motions leave the path where it was");
}

// ---- moving average ----

void test_moving_average_keeps_constant_path() {
    const std::vector<TrajectoryPoint> path = path_from_x(std::vector<double>(20, 7.0));
    const std::vector<TrajectoryPoint> smooth = smooth_moving_average(path, 5);
    bool all_same = true;
    for (const TrajectoryPoint& p : smooth) {
        all_same = all_same && near(p.x, 7.0, 1e-12);
    }
    check(all_same, "average of a constant path is that constant (also at the ends)");
}

void test_moving_average_keeps_straight_line_in_the_middle() {
    std::vector<double> xs;
    for (int i = 0; i < 40; ++i) {
        xs.push_back(3.0 * i);
    }
    const std::vector<TrajectoryPoint> smooth = smooth_moving_average(path_from_x(xs), 5);
    // A symmetric window around a straight line averages back to the same point.
    check(near(smooth[20].x, 60.0, 1e-9), "a straight line is unchanged away from the ends");
    check(smooth.size() == 40, "moving average keeps the length");
}

void test_moving_average_known_values() {
    // x = 0, 0, 9, 0, 0 with radius 1: the spike is shared by 3 windows.
    const std::vector<TrajectoryPoint> smooth =
        smooth_moving_average(path_from_x({0, 0, 9, 0, 0}), 1);
    check(near(smooth[1].x, 3.0, 1e-12), "window [0,0,9] averages to 3");
    check(near(smooth[2].x, 3.0, 1e-12), "window [0,9,0] averages to 3");
    check(near(smooth[3].x, 3.0, 1e-12), "window [9,0,0] averages to 3");
    check(near(smooth[0].x, 0.0, 1e-12), "the first window is clipped to [0,0]");
}

void test_moving_average_reduces_noise() {
    const double slope = 1.0;
    const std::vector<TrajectoryPoint> noisy = noisy_ramp(400, slope, 5.0, 1);
    const std::vector<TrajectoryPoint> smooth = smooth_moving_average(noisy, 15);
    check(rms_error_from_ramp(smooth, slope) < 0.5 * rms_error_from_ramp(noisy, slope),
          "moving average at least halves the noise around a straight line");
}

// ---- Kalman ----

void test_kalman_keeps_constant_path() {
    const std::vector<TrajectoryPoint> smooth =
        smooth_kalman(path_from_x(std::vector<double>(50, 4.0)), 0.01, 100.0);
    check(near(smooth.back().x, 4.0, 1e-6), "Kalman on a constant path stays at that constant");
}

void test_kalman_reduces_noise() {
    const double slope = 1.0;
    const std::vector<TrajectoryPoint> noisy = noisy_ramp(600, slope, 5.0, 2);
    const std::vector<TrajectoryPoint> smooth = smooth_kalman(noisy, 0.01, 100.0);
    check(rms_error_from_ramp(smooth, slope) < 0.5 * rms_error_from_ramp(noisy, slope),
          "Kalman at least halves the noise around a straight line");
}

void test_kalman_follows_a_ramp_without_lag() {
    // Constant velocity is exactly what the model assumes, so with no noise the
    // filter should end up on the line (no steady lag).
    std::vector<double> xs;
    for (int i = 0; i < 300; ++i) {
        xs.push_back(2.0 * i);
    }
    const std::vector<TrajectoryPoint> smooth = smooth_kalman(path_from_x(xs), 0.01, 100.0);
    check(near(smooth.back().x, 2.0 * 299, 1.0), "Kalman tracks a noiseless ramp");
}

void test_kalman_is_causal() {
    // Changing a LATER measurement must not change EARLIER outputs.
    std::vector<TrajectoryPoint> a = noisy_ramp(100, 1.0, 3.0, 3);
    std::vector<TrajectoryPoint> b = a;
    b[80].x += 1000.0;
    const std::vector<TrajectoryPoint> smooth_a = smooth_kalman(a, 0.01, 100.0);
    const std::vector<TrajectoryPoint> smooth_b = smooth_kalman(b, 0.01, 100.0);
    bool same_before = true;
    for (int i = 0; i < 80; ++i) {
        same_before = same_before && smooth_a[i].x == smooth_b[i].x;
    }
    check(same_before, "Kalman output at frame i ignores frames after i");
    check(smooth_a[80].x != smooth_b[80].x, "...but does react at the changed frame");
}

void test_online_kalman_matches_batch() {
    const std::vector<TrajectoryPoint> path = noisy_ramp(200, 0.5, 4.0, 4);
    const std::vector<TrajectoryPoint> batch = smooth_kalman(path, 0.01, 100.0);
    TrajectoryKalman online(0.01, 100.0);
    bool same = true;
    for (size_t i = 0; i < path.size(); ++i) {
        same = same && online.update(path[i]).x == batch[i].x;
    }
    check(same, "feeding points one at a time (webcam) equals the whole-path result");
}

void test_kalman_second_step_matches_hand_calculation() {
    // Worked by hand with q = 0.01, r = 100, measurements 0 then 10:
    //   Start:   position 0, velocity 0, P = [r 0; 0 1] = [100 0; 0 1]
    //   Predict: position stays 0 (velocity 0);
    //            P00 = 100 + 0 + 0 + 1 + 0.25*q = 101.0025
    //   Update:  S = P00 + r = 201.0025,  gain K0 = P00 / S
    //            position = 0 + K0 * (10 - 0)
    const double q = 0.01, r = 100.0;
    const double p00 = r + 1.0 + 0.25 * q;
    const double gain = p00 / (p00 + r);
    KalmanFilter1D filter(q, r);
    check(near(filter.update(0.0), 0.0, 1e-12), "first output equals the first measurement");
    check(near(filter.update(10.0), gain * 10.0, 1e-9),
          "second output matches the hand-calculated Kalman update");
}

void test_kalman_more_r_is_smoother() {
    const std::vector<TrajectoryPoint> noisy = noisy_ramp(600, 1.0, 5.0, 5);
    const double low_r = rms_error_from_ramp(smooth_kalman(noisy, 0.01, 10.0), 1.0);
    const double high_r = rms_error_from_ramp(smooth_kalman(noisy, 0.01, 1000.0), 1.0);
    check(high_r < low_r, "raising R (trusting the measurement less) smooths more");
}

// ---- metrics ----

void test_stability_score_prefers_smooth_paths() {
    std::vector<double> smooth_xs, shaky_xs;
    std::mt19937 random(6);
    std::normal_distribution<double> noise(0.0, 3.0);
    for (int i = 0; i < 128; ++i) {
        smooth_xs.push_back(std::sin(2.0 * M_PI * i / 128.0) * 50.0);  // one slow wave
        shaky_xs.push_back(smooth_xs.back() + noise(random));          // plus jitter
    }
    const double smooth_score = stability_score(path_from_x(smooth_xs));
    const double shaky_score = stability_score(path_from_x(shaky_xs));
    check(smooth_score > 0.95, "a single slow wave scores near 1");
    check(shaky_score < smooth_score, "adding jitter lowers the stability score");
}

void test_psnr() {
    cv::Mat a(20, 20, CV_8UC3, cv::Scalar(100, 100, 100));
    cv::Mat b(20, 20, CV_8UC3, cv::Scalar(110, 110, 110));
    // Every pixel is off by 10, so MSE = 100 and PSNR = 10 * log10(255^2 / 100).
    const double expected = 10.0 * std::log10(255.0 * 255.0 / 100.0);
    check(near(psnr(a, b), expected, 1e-6), "PSNR of a constant error of 10 matches the formula");
    check(psnr(a, a) > 90.0, "identical images have a very high PSNR");
}

// ---- warping ----

void test_zero_correction_is_identity() {
    cv::Mat frame(60, 80, CV_8UC3);
    cv::randu(frame, 0, 255);
    const cv::Mat warped = warp_frame(frame, 0.0, 0.0, 0.0);
    check(cv::norm(frame, warped, cv::NORM_INF) == 0.0, "no shift/rotation/zoom leaves the frame as is");
}

void test_shift_moves_pixels() {
    cv::Mat frame = cv::Mat::zeros(40, 40, CV_8UC1);
    frame.at<uchar>(20, 10) = 255;                 // one bright pixel at x=10, y=20
    const cv::Mat warped = warp_frame(frame, 5.0, 0.0, 0.0);
    check(warped.at<uchar>(20, 15) == 255, "dx = 5 moves the pixel 5 to the right");
}

void test_motion_about_center_with_no_rotation_is_unchanged() {
    Motion m;
    m.dx = 3.0;
    m.dy = -2.0;
    m.da = 0.0;
    m.scale = 1.0;
    const Motion c = motion_about_point(m, 320.0, 180.0);
    check(near(c.dx, 3.0, 1e-9) && near(c.dy, -2.0, 1e-9),
          "with no rotation or zoom the rotation center does not matter");
}

void test_motion_about_center_removes_corner_rotation() {
    // A pure rotation about the frame CENTER, written as the fit would report it
    // (about the top-left corner): t = center - R*center. Converting back to
    // "about the center" must give zero slide.
    const double angle = 0.05, cx = 320.0, cy = 180.0;
    Motion m;
    m.da = angle;
    m.scale = 1.0;
    m.dx = cx - (std::cos(angle) * cx - std::sin(angle) * cy);
    m.dy = cy - (std::sin(angle) * cx + std::cos(angle) * cy);
    const Motion c = motion_about_point(m, cx, cy);
    check(near(c.dx, 0.0, 1e-9) && near(c.dy, 0.0, 1e-9),
          "a rotation about the center has no slide once expressed about the center");
}

}  // namespace

int main() {
    test_accumulate_is_running_sum();
    test_zoom_in_then_out_cancels();
    test_invalid_motion_adds_nothing();
    test_moving_average_keeps_constant_path();
    test_moving_average_keeps_straight_line_in_the_middle();
    test_moving_average_known_values();
    test_moving_average_reduces_noise();
    test_kalman_keeps_constant_path();
    test_kalman_reduces_noise();
    test_kalman_follows_a_ramp_without_lag();
    test_kalman_is_causal();
    test_online_kalman_matches_batch();
    test_kalman_second_step_matches_hand_calculation();
    test_kalman_more_r_is_smoother();
    test_stability_score_prefers_smooth_paths();
    test_psnr();
    test_zero_correction_is_identity();
    test_shift_moves_pixels();
    test_motion_about_center_with_no_rotation_is_unchanged();
    test_motion_about_center_removes_corner_rotation();

    if (failures == 0) {
        std::cout << "All tests passed\n";
        return EXIT_SUCCESS;
    }
    std::cout << failures << " check(s) failed\n";
    return EXIT_FAILURE;
}
