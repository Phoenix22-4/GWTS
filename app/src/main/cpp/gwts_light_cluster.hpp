#pragma once

#include "gwts_world.hpp"
#include <array>
#include <cstdint>
#include <vector>

namespace gwts {

struct DynamicLightEntry {
    double worldX = 0.0;
    double worldY = 0.0;
    double worldZ = 0.0;
    float dirX = 0.0f;
    float dirY = -0.15f;
    float dirZ = 1.0f;
    float r = 1.0f, g = 0.95f, b = 0.85f;
    float intensity = 0.0f;
    float rangeM = 35.0f;
    float spotCos = -1.0f; // <= -0.99 = omni point light; > 0 = ECE R112 asymmetric beam
    bool isTunnelOrAlwaysOn = false;
};

class ClusteredLightSystem {
public:
    static constexpr int kMaxActiveLights = 8;

    ClusteredLightSystem() = default;

    void buildStaticWorldLights(const ContinentalTerrainWorld& world);

    // Selects 2 player headlights + 6 nearest active streetlights/tunnel lamps in camera rel space
    void updateFrameLights(double playerX, double playerY, double playerZ, double playerYawRad,
                           double camX, double camY, double camZ,
                           bool headlightsOn, bool highBeam, bool streetlightsOn, bool inTunnel);

    // Packs kMaxActiveLights into 24 vec4 floats (3 vec4 per light: posRange, dirSpot, colorInt)
    void packShaderLightArray(float outFloats[kMaxActiveLights * 12]) const;

    int activeLightCount() const { return activeCount_; }
    const std::vector<DynamicLightEntry>& staticLights() const { return staticLights_; }

private:
    std::vector<DynamicLightEntry> staticLights_;
    std::array<DynamicLightEntry, kMaxActiveLights> activeLights_{};
    int activeCount_ = 0;
    float camOffX_ = 0.0f, camOffY_ = 0.0f, camOffZ_ = 0.0f;
};

} // namespace gwts
