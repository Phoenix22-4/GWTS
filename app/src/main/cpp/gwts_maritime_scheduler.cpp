#include "gwts_maritime_scheduler.hpp"
#include <algorithm>
#include <cmath>

namespace gwts {

void MaritimeSchedulerSystem::initFromWorld() {
    vessels.clear();
    departureHornCount = 0;
    completedSailingsCount = 0;

    // 1. 3 Scheduled Ro-Ro Ferries docking at HubSeaport Calais ramp (-6256, -10) <-> Strait Port
    for (int i = 0; i < 3; ++i) {
        MaritimeVesselState v{};
        v.vesselId = 100 + i;
        v.kind = MaritimeVesselKind::RORO_FERRY;
        v.lengthM = 62.0f;
        v.halfWidthM = 8.4f;
        v.deckHeightY = 2.55f;
        v.cruiseSpeedMps = 12.0;

        const double zOff = (i == 0) ? -10.0 : (i == 1 ? -115.0 : 120.0);
        if (i == 0) {
            // Ferry #0 starts right in final approach/docked cycle at Calais Ro-Ro Berth
            v.waypoints = {
                {kSeaportBerthX, kSeaportBerthZ},
                {-6580.0, -10.0},
                {-7650.0, 260.0},
                {-8600.0, -900.0}
            };
            v.posX = kSeaportBerthX;
            v.posZ = kSeaportBerthZ;
            v.yawRad = 3.14159265; // Bow facing West (-X), stern touching quay ramp (+X)
            v.phase = FerryBerthPhase::DOCKED_RAMP_DOWN;
            v.dwellTimerSec = kFerryDwellWindowSec;
            v.sternRampOpen01 = 1.0f;
            v.nextWpIdx = 1;
        } else {
            v.waypoints = {
                {kSeaportBerthX - 6.0, zOff},
                {-6800.0, zOff - 180.0},
                {-8100.0, zOff - 1200.0},
                {-9200.0, zOff + 1400.0}
            };
            const int wpStart = i % static_cast<int>(v.waypoints.size());
            v.posX = v.waypoints[wpStart][0];
            v.posZ = v.waypoints[wpStart][1];
            v.nextWpIdx = (wpStart + 1) % static_cast<int>(v.waypoints.size());
            v.phase = FerryBerthPhase::CRUISING;
            v.speedMps = v.cruiseSpeedMps;
            const double dx = v.waypoints[v.nextWpIdx][0] - v.posX;
            const double dz = v.waypoints[v.nextWpIdx][1] - v.posZ;
            v.yawRad = std::atan2(-dz, dx);
        }
        v.posY = HydrologySystem::kSeaLevelY;
        vessels.push_back(std::move(v));
    }

    // 2. 4 Coastal Container Feeder Ships along Deep-Ocean Strait North-South corridor
    for (int i = 0; i < 4; ++i) {
        MaritimeVesselState v{};
        v.vesselId = 200 + i;
        v.kind = MaritimeVesselKind::CONTAINER_SHIP;
        v.lengthM = 112.0f;
        v.halfWidthM = 14.0f;
        v.deckHeightY = 4.6f;
        v.cruiseSpeedMps = 9.5;
        const double laneX = -6750.0 - i * 320.0;
        v.waypoints = {
            {laneX, -6800.0},
            {laneX - 180.0, -2400.0},
            {laneX + 120.0, 2400.0},
            {laneX, 6800.0}
        };
        const int sIdx = i % 4;
        v.posX = v.waypoints[sIdx][0];
        v.posZ = v.waypoints[sIdx][1];
        v.posY = HydrologySystem::kSeaLevelY;
        v.nextWpIdx = (sIdx + 1) % 4;
        v.speedMps = v.cruiseSpeedMps;
        const double dx = v.waypoints[v.nextWpIdx][0] - v.posX;
        const double dz = v.waypoints[v.nextWpIdx][1] - v.posZ;
        v.yawRad = std::atan2(-dz, dx);
        vessels.push_back(std::move(v));
    }

    // 3. 3 River / Estuary Barges navigating coastal estuary west of Seaport
    for (int i = 0; i < 3; ++i) {
        MaritimeVesselState v{};
        v.vesselId = 300 + i;
        v.kind = MaritimeVesselKind::RIVER_BARGE;
        v.lengthM = 38.0f;
        v.halfWidthM = 5.4f;
        v.deckHeightY = 1.6f;
        v.cruiseSpeedMps = 6.2;
        const double xBase = -6360.0 - i * 110.0;
        v.waypoints = {
            {xBase, -950.0},
            {xBase - 60.0, 400.0},
            {xBase - 140.0, 1450.0},
            {xBase + 40.0, -400.0}
        };
        const int sIdx = i % 4;
        v.posX = v.waypoints[sIdx][0];
        v.posZ = v.waypoints[sIdx][1];
        v.posY = HydrologySystem::kSeaLevelY;
        v.nextWpIdx = (sIdx + 1) % 4;
        v.speedMps = v.cruiseSpeedMps;
        const double dx = v.waypoints[v.nextWpIdx][0] - v.posX;
        const double dz = v.waypoints[v.nextWpIdx][1] - v.posZ;
        v.yawRad = std::atan2(-dz, dx);
        vessels.push_back(std::move(v));
    }
}

void MaritimeSchedulerSystem::step(double dtSec, double simTimeSec, bool nightOrFogLights) {
    const double dt = std::clamp(dtSec, 0.001, 0.15);

    for (auto& v : vessels) {
        v.navLightsOn = nightOrFogLights;
        v.wakeEmitPhase = static_cast<float>(std::fmod(simTimeSec * 0.9 + v.vesselId * 0.37, 1.0));
        v.posY = HydrologySystem::kSeaLevelY + std::sin(simTimeSec * 1.1 + v.vesselId) * 0.08;

        if (v.kind == MaritimeVesselKind::RORO_FERRY && v.vesselId == 100) {
            if (v.phase == FerryBerthPhase::DOCKED_RAMP_DOWN) {
                v.speedMps = 0.0;
                v.posX = kSeaportBerthX;
                v.posZ = kSeaportBerthZ;
                v.yawRad = 3.14159265;
                v.sternRampOpen01 = std::min(1.0f, v.sternRampOpen01 + static_cast<float>(dt * 0.85));
                v.dwellTimerSec -= dt;
                if (v.dwellTimerSec <= 0.0) {
                    v.dwellTimerSec = 0.0;
                    v.phase = FerryBerthPhase::RAMP_RAISING;
                    departureHornCount++;
                }
                continue;
            }
            if (v.phase == FerryBerthPhase::RAMP_RAISING) {
                v.sternRampOpen01 = std::max(0.0f, v.sternRampOpen01 - static_cast<float>(dt * 0.85));
                if (v.sternRampOpen01 <= 0.01f) {
                    v.sternRampOpen01 = 0.0f;
                    v.phase = FerryBerthPhase::DEPARTING;
                    v.nextWpIdx = 1;
                    v.reverseLeg = false;
                }
                continue;
            }
        }

        // Waypoint steering & approach deceleration
        const auto& wp = v.waypoints[v.nextWpIdx % v.waypoints.size()];
        const double dx = wp[0] - v.posX;
        const double dz = wp[1] - v.posZ;
        const double dist = std::hypot(dx, dz);

        const bool approachingMainBerth =
            (v.kind == MaritimeVesselKind::RORO_FERRY && v.vesselId == 100 && v.nextWpIdx == 0);

        double desiredSpd = v.cruiseSpeedMps;
        if (approachingMainBerth && dist < 240.0) {
            v.phase = (dist < 48.0) ? FerryBerthPhase::BERTHING_ALIGN : FerryBerthPhase::APPROACHING;
            desiredSpd = std::clamp(dist * 0.085, 1.4, v.cruiseSpeedMps);
        } else {
            v.phase = FerryBerthPhase::CRUISING;
        }

        const double accel = (v.speedMps < desiredSpd) ? 1.15 : 1.65;
        if (v.speedMps < desiredSpd) v.speedMps = std::min(desiredSpd, v.speedMps + accel * dt);
        else v.speedMps = std::max(desiredSpd, v.speedMps - accel * dt);

        if (dist > 0.5) {
            const double tgtYaw = approachingMainBerth && dist < 42.0
                ? 3.14159265
                : std::atan2(-dz, dx);
            double diff = tgtYaw - v.yawRad;
            while (diff > kPi) diff -= 2.0 * kPi;
            while (diff < -kPi) diff += 2.0 * kPi;
            v.yawRad += std::clamp(diff, -0.45 * dt, 0.45 * dt);

            v.posX += (dx / dist) * v.speedMps * dt;
            v.posZ += (dz / dist) * v.speedMps * dt;
        }

        if (dist <= (approachingMainBerth ? 6.5 : 42.0)) {
            if (approachingMainBerth) {
                v.posX = kSeaportBerthX;
                v.posZ = kSeaportBerthZ;
                v.yawRad = 3.14159265;
                v.speedMps = 0.0;
                v.phase = FerryBerthPhase::DOCKED_RAMP_DOWN;
                v.dwellTimerSec = kFerryDwellWindowSec;
                completedSailingsCount++;
            } else if (v.kind == MaritimeVesselKind::RORO_FERRY && v.vesselId == 100) {
                if (!v.reverseLeg) {
                    if (v.nextWpIdx + 1 < static_cast<int32_t>(v.waypoints.size())) {
                        v.nextWpIdx++;
                    } else {
                        v.reverseLeg = true;
                        v.nextWpIdx = static_cast<int32_t>(v.waypoints.size()) - 2;
                    }
                } else {
                    if (v.nextWpIdx > 0) v.nextWpIdx--;
                    else v.reverseLeg = false;
                }
            } else {
                v.nextWpIdx = (v.nextWpIdx + 1) % static_cast<int32_t>(v.waypoints.size());
            }
        }
    }
}

double MaritimeSchedulerSystem::nextFerryEtaSec() const {
    for (const auto& v : vessels) {
        if (v.kind != MaritimeVesselKind::RORO_FERRY || v.vesselId != 100) continue;
        if (v.phase == FerryBerthPhase::DOCKED_RAMP_DOWN) return 0.0;
        const double distToBerth = std::hypot(kSeaportBerthX - v.posX, kSeaportBerthZ - v.posZ);
        return distToBerth / std::max(4.5, v.cruiseSpeedMps);
    }
    return 180.0;
}

bool MaritimeSchedulerSystem::isAnyFerryRampLowered(int32_t* outVesselId) const {
    for (const auto& v : vessels) {
        if (v.kind == MaritimeVesselKind::RORO_FERRY &&
            v.phase == FerryBerthPhase::DOCKED_RAMP_DOWN &&
            v.sternRampOpen01 > 0.4f) {
            if (outVesselId) *outVesselId = v.vesselId;
            return true;
        }
    }
    return false;
}

void MaritimeSchedulerSystem::buildWalkableFerryDecks(std::vector<WalkablePlatform>& outPlatforms) const {
    for (const auto& v : vessels) {
        if (v.kind != MaritimeVesselKind::RORO_FERRY) continue;
        WalkablePlatform wp{};
        wp.bodyId = 7000 + v.vesselId;
        wp.centerX = v.posX;
        wp.centerY = v.posY;
        wp.centerZ = v.posZ;
        wp.yawRad = v.yawRad;
        wp.halfWidthX = v.halfWidthM - 0.6f;
        wp.halfLengthZ = v.lengthM * 0.48f;
        wp.deckTopOffsetY = v.deckHeightY;
        wp.attachBandY = 2.6f;
        outPlatforms.push_back(wp);
    }
}

} // namespace gwts
