#include "gwts_wetness_fx.hpp"
#include "gwts_math.hpp"
#include <algorithm>
#include <cmath>
#include <vector>

namespace gwts {

WetnessAndWiperSystem::~WetnessAndWiperSystem() {
    release();
}

void WetnessAndWiperSystem::init() {
    release();
    // Pre-bake 128x128 tileable concentric rain-ripple ring normal & puddle mask
    std::vector<uint8_t> rgba(kTexSize * kTexSize * 4, 0);
    constexpr int kCenters = 12;
    const float cx[kCenters] = {0.14f, 0.42f, 0.78f, 0.25f, 0.61f, 0.90f, 0.08f, 0.52f, 0.34f, 0.73f, 0.86f, 0.19f};
    const float cy[kCenters] = {0.18f, 0.12f, 0.26f, 0.48f, 0.42f, 0.54f, 0.76f, 0.72f, 0.88f, 0.84f, 0.10f, 0.62f};

    for (int y = 0; y < kTexSize; ++y) {
        const float v = static_cast<float>(y) / static_cast<float>(kTexSize);
        for (int x = 0; x < kTexSize; ++x) {
            const float u = static_cast<float>(x) / static_cast<float>(kTexSize);
            float dxSum = 0.0f, dySum = 0.0f, ringVal = 0.0f;

            for (int c = 0; c < kCenters; ++c) {
                float du = u - cx[c];
                float dv = v - cy[c];
                if (du > 0.5f) du -= 1.0f; else if (du < -0.5f) du += 1.0f;
                if (dv > 0.5f) dv -= 1.0f; else if (dv < -0.5f) dv += 1.0f;
                const float r = std::sqrt(du * du + dv * dv);
                if (r > 0.01f && r < 0.22f) {
                    const float wave = std::sin(r * 75.0f) * std::exp(-r * 14.0f);
                    dxSum += (du / r) * wave;
                    dySum += (dv / r) * wave;
                    ringVal = std::max(ringVal, std::abs(wave));
                }
            }

            const float puddle = 0.5f + 0.5f * std::sin(u * 6.28318f * 2.0f) * std::cos(v * 6.28318f * 2.0f);
            const size_t idx = (static_cast<size_t>(y) * kTexSize + static_cast<size_t>(x)) * 4;
            rgba[idx + 0] = static_cast<uint8_t>(std::clamp((dxSum * 0.35f + 0.5f) * 255.0f, 0.0f, 255.0f));
            rgba[idx + 1] = static_cast<uint8_t>(std::clamp((dySum * 0.35f + 0.5f) * 255.0f, 0.0f, 255.0f));
            rgba[idx + 2] = static_cast<uint8_t>(std::clamp(puddle * 255.0f, 0.0f, 255.0f));
            rgba[idx + 3] = static_cast<uint8_t>(std::clamp(ringVal * 255.0f, 0.0f, 255.0f));
        }
    }

    glGenTextures(1, &rippleTexId_);
    glBindTexture(GL_TEXTURE_2D, rippleTexId_);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, kTexSize, kTexSize, 0, GL_RGBA, GL_UNSIGNED_BYTE, rgba.data());
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_REPEAT);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_REPEAT);
    glGenerateMipmap(GL_TEXTURE_2D);
    glBindTexture(GL_TEXTURE_2D, 0);
}

void WetnessAndWiperSystem::release() {
    if (rippleTexId_) {
        glDeleteTextures(1, &rippleTexId_);
        rippleTexId_ = 0;
    }
}

void WetnessAndWiperSystem::update(double dtSec, float rainIntensity, float wetness) {
    puddleStrength_ = std::clamp(wetness, 0.0f, 1.0f);
    ripplePhase_ = static_cast<float>(std::fmod(ripplePhase_ + dtSec * (0.4 + rainIntensity * 1.4), 100.0));

    if (wiperMode_ == WiperMode::OFF) {
        wiperAngleRad_ += (0.08f - wiperAngleRad_) * std::min(1.0f, static_cast<float>(dtSec) * 6.0f);
        wiperClearBand_ = std::max(0.0f, wiperClearBand_ - static_cast<float>(dtSec) * 0.5f);
        return;
    }

    if (wiperMode_ == WiperMode::INTERMITTENT) {
        // Periodic sweep every 2.8s (active sweep during first 38% of cycle, rests smoothly between sweeps)
        wiperClock_ += std::max(0.0, dtSec) * (1.0 / 2.8);
        const double frac = std::fmod(wiperClock_, 1.0);
        if (frac < 0.38) {
            const float sweep = static_cast<float>(0.5 - 0.5 * std::cos((frac / 0.38) * 2.0 * kPi));
            wiperAngleRad_ = 0.08f + sweep * 1.55f;
            wiperClearBand_ = 1.0f;
        } else {
            wiperAngleRad_ = 0.08f;
            wiperClearBand_ = std::max(0.0f, wiperClearBand_ - static_cast<float>(dtSec) * 0.35f);
        }
        return;
    }

    const double speedHz = (wiperMode_ == WiperMode::FAST) ? 1.35 : 0.65;
    wiperClock_ += std::max(0.0, dtSec) * speedHz;
    const double frac = std::fmod(wiperClock_, 1.0);
    // Smooth 0.08 .. 1.63 rad sweep
    const float sweep = static_cast<float>(0.5 - 0.5 * std::cos(frac * 2.0 * kPi));
    wiperAngleRad_ = 0.08f + sweep * 1.55f;
    wiperClearBand_ = 1.0f;
}

void WetnessAndWiperSystem::bindRippleTexture(GLuint textureUnit) const {
    if (!rippleTexId_) return;
    glActiveTexture(GL_TEXTURE0 + textureUnit);
    glBindTexture(GL_TEXTURE_2D, rippleTexId_);
}

float WetnessAndWiperSystem::windshieldDropletMask(float u, float v) const {
    // Pivot bottom-left (0.28, 0.0), sweep arc radius [0.15 .. 0.85]
    const float dx = u - 0.28f;
    const float dy = std::max(0.0f, v);
    const float dist = std::sqrt(dx * dx + dy * dy);
    if (dist < 0.14f || dist > 0.86f) return 1.0f;
    const float ang = std::atan2(dy, dx);
    const float angDiff = std::abs(ang - wiperAngleRad_);
    if (wiperClearBand_ > 0.5f && angDiff < 0.28f) return 0.05f;
    return 1.0f;
}

} // namespace gwts
