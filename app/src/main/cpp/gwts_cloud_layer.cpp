#include "gwts_cloud_layer.hpp"
#include <algorithm>
#include <cmath>
#include <vector>

namespace gwts {

namespace {
inline uint32_t tileHash(int x, int y, int period) {
    int wx = ((x % period) + period) % period;
    int wy = ((y % period) + period) % period;
    uint32_t h = static_cast<uint32_t>(wx * 374761393 + wy * 668265263);
    h = (h ^ (h >> 13)) * 1274126177u;
    return h ^ (h >> 16);
}

inline float tileNoise(float x, float y, int period) {
    const int ix = static_cast<int>(std::floor(x));
    const int iy = static_cast<int>(std::floor(y));
    const float fx = x - ix;
    const float fy = y - iy;
    const float ux = fx * fx * (3.0f - 2.0f * fx);
    const float uy = fy * fy * (3.0f - 2.0f * fy);
    auto val = [&](int dx, int dy) {
        return static_cast<float>(tileHash(ix + dx, iy + dy, period) & 0xFFFFu) / 65535.0f;
    };
    const float a = val(0, 0) * (1.0f - ux) + val(1, 0) * ux;
    const float b = val(0, 1) * (1.0f - ux) + val(1, 1) * ux;
    return a * (1.0f - uy) + b * uy;
}

inline float worleyTile(float u, float v, int cells) {
    const float px = u * cells;
    const float py = v * cells;
    const int cx = static_cast<int>(std::floor(px));
    const int cy = static_cast<int>(std::floor(py));
    float minD2 = 4.0f;
    for (int dy = -1; dy <= 1; ++dy) {
        for (int dx = -1; dx <= 1; ++dx) {
            const uint32_t h = tileHash(cx + dx, cy + dy, cells);
            const float jx = cx + dx + 0.15f + 0.70f * (static_cast<float>(h & 0xFFu) / 255.0f);
            const float jy = cy + dy + 0.15f + 0.70f * (static_cast<float>((h >> 8) & 0xFFu) / 255.0f);
            const float ddx = jx - px;
            const float ddy = jy - py;
            minD2 = std::min(minD2, ddx * ddx + ddy * ddy);
        }
    }
    return std::clamp(1.0f - std::sqrt(minD2), 0.0f, 1.0f);
}
} // namespace

CloudLayerSystem::~CloudLayerSystem() {
    release();
}

void CloudLayerSystem::init() {
    release();
    std::vector<uint8_t> rgba(kTexSize * kTexSize * 4, 0);
    for (int y = 0; y < kTexSize; ++y) {
        const float v = static_cast<float>(y) / static_cast<float>(kTexSize);
        for (int x = 0; x < kTexSize; ++x) {
            const float u = static_cast<float>(x) / static_cast<float>(kTexSize);
            const float p1 = tileNoise(u * 4.0f, v * 4.0f, 4);
            const float p2 = tileNoise(u * 8.0f, v * 8.0f, 8);
            const float p3 = tileNoise(u * 16.0f, v * 16.0f, 16);
            const float perlinFbm = p1 * 0.56f + p2 * 0.29f + p3 * 0.15f;
            const float wLow  = worleyTile(u, v, 5);
            const float wHigh = worleyTile(u, v, 11);
            const float baseShape = std::clamp(perlinFbm * 0.60f + wLow * 0.40f, 0.0f, 1.0f);

            const size_t idx = (static_cast<size_t>(y) * kTexSize + static_cast<size_t>(x)) * 4;
            rgba[idx + 0] = static_cast<uint8_t>(baseShape * 255.0f);
            rgba[idx + 1] = static_cast<uint8_t>(wLow * 255.0f);
            rgba[idx + 2] = static_cast<uint8_t>(wHigh * 255.0f);
            rgba[idx + 3] = static_cast<uint8_t>(p2 * 255.0f);
        }
    }

    glGenTextures(1, &noiseTexId_);
    glBindTexture(GL_TEXTURE_2D, noiseTexId_);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, kTexSize, kTexSize, 0, GL_RGBA, GL_UNSIGNED_BYTE, rgba.data());
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_REPEAT);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_REPEAT);
    glGenerateMipmap(GL_TEXTURE_2D);
    glBindTexture(GL_TEXTURE_2D, 0);
}

void CloudLayerSystem::release() {
    if (noiseTexId_) {
        glDeleteTextures(1, &noiseTexId_);
        noiseTexId_ = 0;
    }
}

float CloudLayerSystem::targetCoverageForWeather(WeatherPreset preset) {
    switch (preset) {
        case WeatherPreset::CLEAR:       return 0.18f;
        case WeatherPreset::OVERCAST:    return 0.88f;
        case WeatherPreset::RAIN:        return 0.84f;
        case WeatherPreset::DENSE_FOG:   return 0.65f;
        case WeatherPreset::ALPINE_SNOW: return 0.90f;
        case WeatherPreset::STORM:       return 0.94f;
    }
    return 0.20f;
}

void CloudLayerSystem::update(double dtSec, WeatherPreset preset, float windX, float windZ) {
    const float targetCov = targetCoverageForWeather(preset);
    const float blend = static_cast<float>(std::min(1.0, dtSec * 0.45));
    coverage_ += (targetCov - coverage_) * blend;
    offsetX_ += windX * static_cast<float>(dtSec) * 0.0018f;
    offsetZ_ += windZ * static_cast<float>(dtSec) * 0.0018f;
}

void CloudLayerSystem::bindNoiseTexture(GLuint textureUnit) const {
    if (noiseTexId_ == 0) return;
    glActiveTexture(GL_TEXTURE0 + textureUnit);
    glBindTexture(GL_TEXTURE_2D, noiseTexId_);
}

float CloudLayerSystem::sampleGroundShadow(double worldX, double worldZ) const {
    const float u = static_cast<float>(worldX * 0.00022) + offsetX_;
    const float v = static_cast<float>(worldZ * 0.00022) + offsetZ_;
    const float n = 0.5f + 0.5f * std::sin(u * 6.28318f) * std::cos(v * 6.28318f);
    const float mask = std::clamp((n - (1.0f - coverage_)) * 2.2f, 0.0f, 1.0f);
    return 1.0f - mask * 0.28f * coverage_;
}

} // namespace gwts
