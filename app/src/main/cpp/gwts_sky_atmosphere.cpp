#include "gwts_sky_atmosphere.hpp"
#include "gwts_math.hpp"
#include <algorithm>
#include <cmath>

namespace gwts {

namespace {
constexpr float kBetaR[3] = {0.0058f, 0.0135f, 0.0331f};
constexpr float kBetaM    = 0.0039f;
constexpr float kBetaO3[3] = {0.00065f, 0.00188f, 0.000085f};
} // namespace

SkyAtmosphereLut::SkyAtmosphereLut() {
    cpuLut_.resize(kLutW * kLutH * 4, 0.0f);
}

SkyAtmosphereLut::~SkyAtmosphereLut() {
    release();
}

void SkyAtmosphereLut::init() {
    release();
    glGenTextures(1, &lutTexId_);
    glBindTexture(GL_TEXTURE_2D, lutTexId_);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA16F, kLutW, kLutH, 0, GL_RGBA, GL_FLOAT, nullptr);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_REPEAT);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glBindTexture(GL_TEXTURE_2D, 0);
    hasValidLut_ = false;
}

void SkyAtmosphereLut::release() {
    if (lutTexId_) {
        glDeleteTextures(1, &lutTexId_);
        lutTexId_ = 0;
    }
    hasValidLut_ = false;
}

void SkyAtmosphereLut::evaluateScattering(const float rayDir[3], const float sunDir[3],
                                          float turbidity, float outRgb[3]) {
    const float rx = rayDir[0], ry = rayDir[1], rz = rayDir[2];
    const float sx = sunDir[0], sy = sunDir[1], sz = sunDir[2];
    const float sunCos = std::clamp(rx * sx + ry * sy + rz * sz, -1.0f, 1.0f);

    // Elevation optical airmass (Kasten-Young smooth horizon clamp)
    const float viewElev = std::max(0.012f, ry);
    const float airmassV = 1.0f / (viewElev + 0.15f * std::pow(viewElev * 90.0f + 3.885f, -1.253f));
    const float sunElevClamped = std::max(-0.08f, sy);
    const float airmassS = 1.0f / (std::max(0.025f, sunElevClamped) + 0.12f);

    // Rayleigh phase P_R & Cornette-Shanks Mie phase (g=0.76)
    const float phaseR = 0.0596831f * (1.0f + sunCos * sunCos);
    const float g = 0.76f;
    const float g2 = g * g;
    const float denom = std::max(1e-3f, 1.0f + g2 - 2.0f * g * sunCos);
    const float phaseM = 0.119366f * ((1.0f - g2) * (1.0f + sunCos * sunCos)) /
                         ((2.0f + g2) * std::pow(denom, 1.5f));

    const float sunVis = std::clamp((sy + 0.08f) / 0.16f, 0.0f, 1.0f);
    const float turb = std::clamp(turbidity, 0.6f, 3.0f);

    for (int c = 0; c < 3; ++c) {
        const float tauView = (kBetaR[c] * 14.0f + kBetaO3[c] * 4.5f + kBetaM * 3.5f * turb) * airmassV;
        const float tauSun  = (kBetaR[c] * 11.0f + kBetaO3[c] * 5.0f + kBetaM * 2.5f * turb) * airmassS;
        const float transV = std::exp(-tauView * 0.18f);
        const float transS = std::exp(-tauSun * 0.24f);

        const float rayleighIn = kBetaR[c] * 78.0f * phaseR * transS * (1.0f - std::exp(-tauView * 0.55f));
        const float mieIn = kBetaM * turb * 28.0f * phaseM * transS * (1.0f - transV * 0.65f);

        // Deep blue twilight / starless base floor scaled smoothly by sun elevation
        const float twilightFloor = (c == 0 ? 0.015f : (c == 1 ? 0.028f : 0.075f)) * (0.25f + 0.75f * std::clamp(sy + 0.3f, 0.0f, 1.0f));
        float col = twilightFloor + (rayleighIn + mieIn) * sunVis * 3.2f;
        if (ry < 0.0f) {
            const float groundFade = std::clamp(1.0f + ry * 3.2f, 0.18f, 1.0f);
            col *= groundFade;
        }
        outRgb[c] = std::clamp(col, 0.0f, 8.0f);
    }
}

bool SkyAtmosphereLut::updateIfNeeded(const float sunDir[3], float turbidity) {
    const float dotS = sunDir[0] * lastSunDir_[0] + sunDir[1] * lastSunDir_[1] + sunDir[2] * lastSunDir_[2];
    const float cosThreshold = 0.999998f; // ~0.11 deg
    if (hasValidLut_ && dotS >= cosThreshold && std::abs(turbidity - lastTurbidity_) < 0.02f) {
        return false;
    }
    lastSunDir_[0] = sunDir[0];
    lastSunDir_[1] = sunDir[1];
    lastSunDir_[2] = sunDir[2];
    lastTurbidity_ = turbidity;

    // Non-linear elevation mapping concentrates texels tightly near the horizon (Hillaire 2020)
    for (int y = 0; y < kLutH; ++y) {
        const float v = (static_cast<float>(y) + 0.5f) / static_cast<float>(kLutH);
        float elev = 0.0f;
        if (v < 0.5f) {
            const float c = 1.0f - v * 2.0f;
            elev = -c * c * static_cast<float>(kPi * 0.5);
        } else {
            const float c = (v - 0.5f) * 2.0f;
            elev = c * c * static_cast<float>(kPi * 0.5);
        }
        const float cosE = std::cos(elev);
        const float sinE = std::sin(elev);

        for (int x = 0; x < kLutW; ++x) {
            const float u = (static_cast<float>(x) + 0.5f) / static_cast<float>(kLutW);
            const float az = (u - 0.5f) * 2.0f * static_cast<float>(kPi);
            const float ray[3] = {cosE * std::sin(az), sinE, -cosE * std::cos(az)};
            float rgb[3];
            evaluateScattering(ray, sunDir, turbidity, rgb);
            const size_t base = (static_cast<size_t>(y) * kLutW + static_cast<size_t>(x)) * 4;
            cpuLut_[base + 0] = rgb[0];
            cpuLut_[base + 1] = rgb[1];
            cpuLut_[base + 2] = rgb[2];
            cpuLut_[base + 3] = 1.0f;
        }
    }

    if (lutTexId_ != 0) {
        glBindTexture(GL_TEXTURE_2D, lutTexId_);
        glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, kLutW, kLutH, GL_RGBA, GL_FLOAT, cpuLut_.data());
        glBindTexture(GL_TEXTURE_2D, 0);
    }
    hasValidLut_ = true;
    return true;
}

void SkyAtmosphereLut::bindLut(GLuint textureUnit) const {
    if (lutTexId_ == 0) return;
    glActiveTexture(GL_TEXTURE0 + textureUnit);
    glBindTexture(GL_TEXTURE_2D, lutTexId_);
}

void SkyAtmosphereLut::sampleSkyView(const float rayDir[3], float outRgb[3]) const {
    if (!hasValidLut_) {
        evaluateScattering(rayDir, lastSunDir_, lastTurbidity_ > 0.0f ? lastTurbidity_ : 1.0f, outRgb);
        return;
    }
    const float az = std::atan2(rayDir[0], -rayDir[2]);
    float u = az / (2.0f * static_cast<float>(kPi)) + 0.5f;
    u = u - std::floor(u);

    const float elev = std::asin(std::clamp(rayDir[1], -1.0f, 1.0f));
    const float normE = std::sqrt(std::abs(elev) / static_cast<float>(kPi * 0.5));
    const float v = (elev >= 0.0f) ? (0.5f + 0.5f * normE) : (0.5f - 0.5f * normE);

    const int ix = std::clamp(static_cast<int>(u * kLutW), 0, kLutW - 1);
    const int iy = std::clamp(static_cast<int>(v * kLutH), 0, kLutH - 1);
    const size_t base = (static_cast<size_t>(iy) * kLutW + static_cast<size_t>(ix)) * 4;
    outRgb[0] = cpuLut_[base + 0];
    outRgb[1] = cpuLut_[base + 1];
    outRgb[2] = cpuLut_[base + 2];
}

} // namespace gwts
