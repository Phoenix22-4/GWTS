#pragma once

#include "gwts_atmosphere.hpp"
#include "gwts_world.hpp"
#include <GLES3/gl3.h>
#include <cstdint>
#include <vector>

namespace gwts {

struct WeatherState {
    WeatherPreset preset = WeatherPreset::CLEAR;
    float rainIntensity = 0.0f;
    float snowIntensity = 0.0f;
    float wetness = 0.0f;
    float ambientTempC = 16.0f;
    float windX = 4.5f;
    float windZ = 1.8f;
    float blackIceMask = 0.0f;
    float wheelDustIntensity = 0.0f;
    float snowSprayIntensity = 0.0f;
};

struct WeatherParticleVertex {
    float x, y, z;       // camera-relative world position
    float sizeX, sizeY;  // quad half-extents or streak offset
    float r, g, b, a;
    float kind;          // 0=rain streak, 1=snow flake, 2=dust/mist puff
};

class WeatherEngine {
public:
    static constexpr int kMaxParticles = 1600;
    static constexpr double kSnowlineY = 950.0;

    WeatherEngine();
    ~WeatherEngine();

    void init();
    void release();

    void setPreset(WeatherPreset preset);
    void cyclePreset();

    void update(double dtSec, double playerX, double playerY, double playerZ,
                double speedMps, const GroundHit& groundHit,
                double camX, double camY, double camZ);

    void drawParticles(GLuint prog, const float viewRight[3], const float viewUp[3]);

    // Computes physical black-ice glaze mask [0..1] on freezing Alpine passes & shaded bridges
    static float computeBlackIceMask(double wy, float ambientTempC, float wetness, bool onBridge, bool inTunnel);

    void setTireSurfaceParticles(float dustIntensity, float snowSprayIntensity);

    const WeatherState& state() const { return state_; }
    int activeParticleCount() const { return static_cast<int>(particles_.size()); }

private:
    WeatherState state_{};
    GLuint vaoId_ = 0;
    GLuint vboId_ = 0;
    GLuint iboId_ = 0;
    GLuint instanceVboId_ = 0;
    std::vector<WeatherParticleVertex> particles_;
    std::vector<float> packedInstances_;
    double simTime_ = 0.0;
    uint32_t rng_ = 0x5A1793F1u;

    float rand01();
};

} // namespace gwts
