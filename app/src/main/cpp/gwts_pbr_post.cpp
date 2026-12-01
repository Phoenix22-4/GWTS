#include "gwts_pbr_post.hpp"

namespace gwts {

float AutoExposureController::update(double dtSec, float sunElevDeg, bool inTunnel, float userExposureEv) {
    // Target scene compensation: brighter adaptation inside dim tunnel or twilight, steady outdoors
    float targetAuto = 1.0f;
    if (inTunnel) {
        targetAuto = 1.32f;
    } else if (sunElevDeg < 4.0f) {
        targetAuto = 1.18f;
    } else if (sunElevDeg > 30.0f) {
        targetAuto = 0.96f;
    }
    const float tauSec = 1.2f;
    const float alpha = 1.0f - std::exp(-static_cast<float>(std::max(0.0, dtSec)) / tauSec);
    adaptedExposure_ += (targetAuto - adaptedExposure_) * alpha;
    return adaptedExposure_ * std::exp2(std::clamp(userExposureEv, -2.0f, 2.0f));
}

void AutoExposureController::evaluateAcesColorGrade(float inR, float inG, float inB,
                                                    const PostColorParams& params, float totalExposure,
                                                    float outRgb[3]) {
    auto acesFilm = [](float x) {
        return std::clamp((x * (2.51f * x + 0.03f)) / (x * (2.43f * x + 0.59f) + 0.14f), 0.0f, 1.0f);
    };
    float r = acesFilm(std::max(0.0f, inR) * totalExposure);
    float g = acesFilm(std::max(0.0f, inG) * totalExposure);
    float b = acesFilm(std::max(0.0f, inB) * totalExposure);

    // Saturation in ACES space
    const float luma = r * 0.2126f + g * 0.7152f + b * 0.0722f;
    r = std::max(0.0f, luma + (r - luma) * params.saturation);
    g = std::max(0.0f, luma + (g - luma) * params.saturation);
    b = std::max(0.0f, luma + (b - luma) * params.saturation);

    // Contrast pivot around 0.5
    r = std::clamp((r - 0.5f) * params.contrast + 0.5f, 0.0f, 1.0f);
    g = std::clamp((g - 0.5f) * params.contrast + 0.5f, 0.0f, 1.0f);
    b = std::clamp((b - 0.5f) * params.contrast + 0.5f, 0.0f, 1.0f);

    // Live gamma exponent (relative to baseline 2.2)
    const float invGamma = 2.2f / std::clamp(params.gamma, 1.8f, 2.6f);
    outRgb[0] = std::pow(r, invGamma);
    outRgb[1] = std::pow(g, invGamma);
    outRgb[2] = std::pow(b, invGamma);
}

} // namespace gwts
