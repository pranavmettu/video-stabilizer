// evaluate.hpp: score any stabilized video, whoever made it (us or ffmpeg vidstab).

#pragma once

#include <string>

struct EvaluationResult {
    double itf = 0.0;             // average PSNR between consecutive frames, dB (higher = steadier)
    double stability = 0.0;       // low-frequency energy share of the camera path, 0..1 (higher = steadier)
    double cropping_ratio = 0.0;  // share of the original view still visible, 0..1 (higher = less lost)
    bool ok = false;              // false if a file could not be read
};

// Measures `video_path`. `reference_path` is the ORIGINAL video; frames must line
// up one-to-one. Passing the original as both gives the baseline row (cropping 1.0).
EvaluationResult evaluate_video(const std::string& video_path,
                                const std::string& reference_path);
