// metrics.cpp

#include "metrics.hpp"

#include <algorithm>
#include <cmath>

namespace {

// Share of spectral energy in frequencies 1..kLowFrequencies, out of 1..N/2.
// "Frequency k" = k full waves across the whole video.
const int kLowFrequencies = 6;

double low_frequency_share(const std::vector<double>& signal) {
    const int n = static_cast<int>(signal.size());
    if (n < 2 * kLowFrequencies + 2) {
        return 1.0;  // too short to say anything
    }

    double mean = 0.0;
    for (double v : signal) {
        mean += v;
    }
    mean /= n;

    // Plain discrete Fourier transform: X_k = sum_t (s_t - mean) * e^(-2*pi*i*k*t/n).
    // O(n^2) is fine for a few hundred frames, and needs no FFT library.
    const double two_pi = 2.0 * std::acos(-1.0);
    double low_energy = 0.0;
    double total_energy = 0.0;
    for (int k = 1; k <= n / 2; ++k) {
        double real = 0.0;
        double imag = 0.0;
        for (int t = 0; t < n; ++t) {
            const double angle = two_pi * k * t / n;
            real += (signal[t] - mean) * std::cos(angle);
            imag -= (signal[t] - mean) * std::sin(angle);
        }
        const double energy = real * real + imag * imag;
        total_energy += energy;
        if (k <= kLowFrequencies) {
            low_energy += energy;
        }
    }
    return total_energy > 0.0 ? low_energy / total_energy : 1.0;
}

}  // namespace

double stability_score(const std::vector<TrajectoryPoint>& trajectory) {
    std::vector<double> xs, ys, angles;
    for (const TrajectoryPoint& p : trajectory) {
        xs.push_back(p.x);
        ys.push_back(p.y);
        angles.push_back(p.angle);
    }
    return std::min({low_frequency_share(xs), low_frequency_share(ys),
                     low_frequency_share(angles)});
}

double psnr(const cv::Mat& a, const cv::Mat& b) {
    // Mean squared error over every pixel and channel.
    const double squared_error = cv::norm(a, b, cv::NORM_L2SQR);
    const double mse = squared_error / (static_cast<double>(a.total()) * a.channels());
    if (mse < 1e-10) {
        return 100.0;  // identical images: cap instead of dividing by zero
    }
    // PSNR = 10 * log10(255^2 / MSE) for 8-bit images.
    return 10.0 * std::log10(255.0 * 255.0 / mse);
}

void InterframeFidelity::add(const cv::Mat& frame) {
    // Keep the middle 50% of the frame (a view, then clone so we own the pixels).
    const cv::Rect middle(frame.cols / 4, frame.rows / 4, frame.cols / 2, frame.rows / 2);
    cv::Mat center = frame(middle).clone();

    if (!previous_.empty()) {
        total_psnr_ += psnr(previous_, center);
        ++pairs_;
    }
    previous_ = center;
}

double InterframeFidelity::average() const {
    return pairs_ > 0 ? total_psnr_ / pairs_ : 0.0;
}
