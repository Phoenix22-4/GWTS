#pragma once

#include <algorithm>
#include <cmath>

namespace gwts {

struct PostColorParams {
    float exposureEv = 0.08f;   // [-2.0 .. +2.0]
    float contrast = 1.06f;     // [0.6 .. 1.5]
    float saturation = 1.10f;   // [0.5 .. 1.6]
    float gamma = 2.20f;        // [1.8 .. 2.6]

    void clamp() {
        exposureEv = std::clamp(exposureEv, -2.0f, 2.0f);
        contrast   = std::clamp(contrast,    0.6f, 1.5f);
        saturation = std::clamp(saturation,  0.5f, 1.6f);
        gamma      = std::clamp(gamma,       1.8f, 2.6f);
    }
};

class AutoExposureController {
public:
    void reset(float initialScale = 1.0f) { adaptedExposure_ = initialScale; }

    // 1.2s smooth adaptation avoiding blinding tunnel-exit flashes
    float update(double dtSec, float sunElevDeg, bool inTunnel, float userExposureEv);
    float adaptedExposure() const { return adaptedExposure_; }

    static void evaluateAcesColorGrade(float inR, float inG, float inB,
                                       const PostColorParams& params, float totalExposure,
                                       float outRgb[3]);

private:
    float adaptedExposure_ = 1.0f;
};

} // namespace gwts
