#pragma once

#include "gwts_atmosphere.hpp"
#include <GLES3/gl3.h>
#include <cstdint>

namespace gwts {

class CloudLayerSystem {
public:
    static constexpr int kTexSize = 256;

    CloudLayerSystem() = default;
    ~CloudLayerSystem();

    void init();
    void release();
    void update(double dtSec, WeatherPreset preset, float windX, float windZ);
    void bindNoiseTexture(GLuint textureUnit) const;

    // Smooth analytic cloud shadow multiplier [0.65 .. 1.0] for ground shading
    float sampleGroundShadow(double worldX, double worldZ) const;

    float coverage() const { return coverage_; }
    float windOffsetX() const { return offsetX_; }
    float windOffsetZ() const { return offsetZ_; }
    GLuint noiseTexId() const { return noiseTexId_; }

    static float targetCoverageForWeather(WeatherPreset preset);

private:
    GLuint noiseTexId_ = 0;
    float coverage_ = 0.22f;
    float offsetX_ = 0.0f;
    float offsetZ_ = 0.0f;
};

} // namespace gwts
