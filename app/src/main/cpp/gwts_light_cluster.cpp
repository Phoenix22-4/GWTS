#include "gwts_light_cluster.hpp"
#include <algorithm>
#include <cmath>

namespace gwts {

void ClusteredLightSystem::buildStaticWorldLights(const ContinentalTerrainWorld& world) {
    staticLights_.clear();

    // 1. Alpine Tunnel warm sodium interior ceiling lamps every 60m along bore
    for (const auto& t : world.tunnelBridgeManager.tunnels) {
        const int steps = std::max(4, static_cast<int>(t.lengthM / 60.0));
        for (int i = 0; i <= steps; ++i) {
            const double frac = static_cast<double>(i) / static_cast<double>(steps);
            DynamicLightEntry e;
            e.worldX = t.startX + (t.endX - t.startX) * frac;
            e.worldY = t.startY + (t.endY - t.startY) * frac + t.archHeightM - 1.2;
            e.worldZ = t.startZ + (t.endZ - t.startZ) * frac;
            e.dirX = 0.0f; e.dirY = -1.0f; e.dirZ = 0.0f;
            e.r = 1.00f; e.g = 0.68f; e.b = 0.30f;
            e.intensity = 2.6f;
            e.rangeM = 48.0f;
            e.spotCos = -1.0f;
            e.isTunnelOrAlwaysOn = true;
            staticLights_.push_back(e);
        }
    }

    // 2. Metro Central avenue streetlights (80m spacing along main M1 & E50 corridors)
    for (int i = -10; i <= 10; ++i) {
        const double z = i * 95.0;
        const double h = world.sampleTerrainHeight(14.0, z);
        DynamicLightEntry e;
        e.worldX = 14.0; e.worldY = h + 8.5; e.worldZ = z;
        e.r = 1.00f; e.g = 0.84f; e.b = 0.56f;
        e.intensity = 1.85f;
        e.rangeM = 46.0f;
        e.spotCos = -1.0f;
        e.isTunnelOrAlwaysOn = false;
        staticLights_.push_back(e);
    }

    // 3. Cable-stayed bridge deck beacons
    for (const auto& b : world.tunnelBridgeManager.bridges) {
        const int lamps = 4;
        for (int i = 0; i <= lamps; ++i) {
            const double frac = static_cast<double>(i) / static_cast<double>(lamps);
            DynamicLightEntry e;
            e.worldX = b.startX + (b.endX - b.startX) * frac;
            e.worldY = b.startY + (b.endY - b.startY) * frac + 8.0;
            e.worldZ = b.startZ + (b.endZ - b.startZ) * frac;
            e.r = 0.96f; e.g = 0.86f; e.b = 0.68f;
            e.intensity = 1.75f;
            e.rangeM = 52.0f;
            e.spotCos = -1.0f;
            e.isTunnelOrAlwaysOn = false;
            staticLights_.push_back(e);
        }
    }
}

void ClusteredLightSystem::updateFrameLights(double playerX, double playerY, double playerZ, double playerYawRad,
                                             double camX, double camY, double camZ,
                                             bool headlightsOn, bool highBeam, bool streetlightsOn, bool inTunnel) {
    camOffX_ = static_cast<float>(camX);
    camOffY_ = static_cast<float>(camY);
    camOffZ_ = static_cast<float>(camZ);
    activeCount_ = 0;

    // 1. Player left & right ECE R112 asymmetric low/high beam headlights
    if (headlightsOn || inTunnel) {
        const double fwdX = std::cos(playerYawRad);
        const double fwdZ = -std::sin(playerYawRad);
        const double rightX = -fwdZ;
        const double rightZ = fwdX;
        const float range = highBeam ? 145.0f : 88.0f;
        const float spotCos = highBeam ? 0.82f : 0.88f;
        const float intensity = highBeam ? 3.8f : 2.5f;

        for (int side = -1; side <= 1; side += 2) {
            DynamicLightEntry hl;
            hl.worldX = playerX + fwdX * 4.45 + rightX * (side * 1.0);
            hl.worldY = playerY + 1.15;
            hl.worldZ = playerZ + fwdZ * 4.45 + rightZ * (side * 1.0);
            // Asymmetric right-hand-traffic slight curb raise on right lamp
            hl.dirX = static_cast<float>(fwdX);
            hl.dirY = (side > 0) ? -0.05f : -0.11f;
            hl.dirZ = static_cast<float>(fwdZ);
            const float dLen = std::sqrt(hl.dirX * hl.dirX + hl.dirY * hl.dirY + hl.dirZ * hl.dirZ);
            hl.dirX /= dLen; hl.dirY /= dLen; hl.dirZ /= dLen;
            hl.r = 1.00f; hl.g = 0.97f; hl.b = 0.90f;
            hl.intensity = intensity;
            hl.rangeM = range;
            hl.spotCos = spotCos;
            activeLights_[activeCount_++] = hl;
        }
    }

    // 2. Gather nearest <= (kMaxActiveLights - activeCount_) streetlights / tunnel lamps
    struct Candidate { int32_t idx; double distSq; };
    std::vector<Candidate> cands;
    cands.reserve(32);

    for (int32_t i = 0; i < static_cast<int32_t>(staticLights_.size()); ++i) {
        const auto& l = staticLights_[i];
        if (!l.isTunnelOrAlwaysOn && !streetlightsOn) continue;
        const double dx = l.worldX - playerX;
        const double dz = l.worldZ - playerZ;
        const double d2 = dx * dx + dz * dz;
        if (d2 <= 165.0 * 165.0) {
            cands.push_back({i, d2});
        }
    }
    std::sort(cands.begin(), cands.end(), [](const Candidate& a, const Candidate& b) {
        return a.distSq < b.distSq;
    });

    for (const auto& c : cands) {
        if (activeCount_ >= kMaxActiveLights) break;
        activeLights_[activeCount_++] = staticLights_[c.idx];
    }
}

void ClusteredLightSystem::packShaderLightArray(float outFloats[kMaxActiveLights * 12]) const {
    std::fill(outFloats, outFloats + kMaxActiveLights * 12, 0.0f);
    for (int i = 0; i < activeCount_; ++i) {
        const auto& l = activeLights_[i];
        const int base = i * 12;
        outFloats[base + 0] = static_cast<float>(l.worldX) - camOffX_;
        outFloats[base + 1] = static_cast<float>(l.worldY) - camOffY_;
        outFloats[base + 2] = static_cast<float>(l.worldZ) - camOffZ_;
        outFloats[base + 3] = l.rangeM;

        outFloats[base + 4] = l.dirX;
        outFloats[base + 5] = l.dirY;
        outFloats[base + 6] = l.dirZ;
        outFloats[base + 7] = l.spotCos;

        outFloats[base + 8]  = l.r;
        outFloats[base + 9]  = l.g;
        outFloats[base + 10] = l.b;
        outFloats[base + 11] = l.intensity;
    }
}

} // namespace gwts
