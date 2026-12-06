#include "gwts_pedestrian_mass.hpp"
#include <algorithm>
#include <cmath>

namespace gwts {

void GwtsPedestrianMassSystem::initCityCrowds(const ContinentalTerrainWorld& world,
                                              const UrbanBuilder* urban,
                                              int32_t desiredCount) {
    activeCount = std::clamp(desiredCount, 0, kMaxPedestrians);
    lod0Indices.reserve(kMaxLod0Near);
    lod1Indices.reserve(kMaxPedestrians);

    std::vector<int32_t> citySegs;
    citySegs.reserve(256);
    for (int32_t i = 0; i < static_cast<int32_t>(world.roadNetwork.segments.size()); ++i) {
        const auto& s = world.roadNetwork.segments[i];
        if (!s.isBridge && !s.isTunnel &&
            (s.tier == RoadTier::CITY_STREET || s.tier == RoadTier::ARTERIAL)) {
            citySegs.push_back(i);
        }
    }
    if (citySegs.empty()) {
        for (int32_t i = 0; i < static_cast<int32_t>(world.roadNetwork.segments.size()); ++i) {
            citySegs.push_back(i);
        }
    }
    if (citySegs.empty()) {
        activeCount = 0;
        return;
    }

    uint32_t rng = 0x51A7BEEFu;
    auto rand01 = [&rng]() -> float {
        rng = rng * 1664525u + 1013904223u;
        return static_cast<float>((rng >> 8) & 0xFFFFu) / 65535.0f;
    };

    for (int32_t i = 0; i < activeCount; ++i) {
        const int32_t segId = citySegs[(i * 7 + static_cast<int32_t>(rand01() * 5.0f)) % citySegs.size()];
        const auto& seg = world.roadNetwork.segments[segId];
        const float t = 0.15f + 0.70f * rand01();
        const int8_t side = (i % 2 == 0) ? 1 : -1;
        const float halfW = roadTierSpec(seg.tier).halfWidthM;
        const double sidewalkLat = static_cast<double>(side) * (halfW + 1.85);

        double sx = seg.x0 + (seg.x1 - seg.x0) * t + seg.rightX * sidewalkLat;
        double sz = seg.z0 + (seg.z1 - seg.z0) * t + seg.rightZ * sidewalkLat;
        double sy = seg.y0 + (seg.y1 - seg.y0) * t;

        if (urban != nullptr) {
            double px = 0.0, pz = 0.0;
            if (urban->checkBuildingCollision(sx, sy, sz, 0.45, px, pz)) {
                sx += px;
                sz += pz;
            }
        }
        GroundHit gh{};
        world.sampleGroundSurface(sx, sz, sy + 2.0, GroundLayerMask::ALL_SOLID, gh);
        if (gh.hit) sy = gh.hitY;

        posX[i] = sx;
        posY[i] = sy;
        posZ[i] = sz;
        roadSegIdx[i] = segId;
        sidewalkSide[i] = side;
        laneDir[i] = (i % 3 == 0) ? -1 : 1;
        baseSpeed[i] = 1.25f + 0.45f * rand01();
        gaitPhase[i] = rand01();
        outfitId[i] = static_cast<uint8_t>(i % 12);
        hasUmbrella[i] = 0;
        ragdollTimer[i] = 0.0f;
        headLookYaw[i] = 0.0f;
        state[i] = PedestrianAiState::SIDEWALK_WALK;
        const double dir = static_cast<double>(laneDir[i]);
        velX[i] = static_cast<float>(seg.dirX * dir * baseSpeed[i]);
        velZ[i] = static_cast<float>(seg.dirZ * dir * baseSpeed[i]);
        yawRad[i] = std::atan2(-velZ[i], velX[i]);
    }
}

PedestrianStrikeEvent GwtsPedestrianMassSystem::step(double dtSec,
                                                     double camX, double camZ,
                                                     double playerVehX, double playerVehZ,
                                                     double playerVehSpeedMps, double playerVehHalfW, double playerVehHalfL,
                                                     const ContinentalTerrainWorld& world,
                                                     const StreetFurnitureSystem* furniture,
                                                     const UrbanBuilder* urban,
                                                     float densityMultiplier,
                                                     float speedWeatherMultiplier,
                                                     bool rainUmbrellas) {
    PedestrianStrikeEvent strike{};
    const float dt = static_cast<float>(std::clamp(dtSec, 0.0, 0.05));
    const int32_t enabledLimit = std::clamp(static_cast<int32_t>(std::round(activeCount * densityMultiplier)), 0, activeCount);

    lod0Indices.clear();
    lod1Indices.clear();
    std::vector<std::pair<float, int32_t>> nearCandidates;
    nearCandidates.reserve(64);

    const float vehAvoidRad = static_cast<float>(std::max(playerVehHalfW, playerVehHalfL) + 1.6);

    for (int32_t i = 0; i < enabledLimit; ++i) {
        hasUmbrella[i] = rainUmbrellas ? 1 : 0;

        if (state[i] == PedestrianAiState::RAGDOLL_STRUCK) {
            ragdollTimer[i] -= dt;
            posX[i] += velX[i] * dt;
            posZ[i] += velZ[i] * dt;
            velX[i] *= std::max(0.0f, 1.0f - dt * 4.5f);
            velZ[i] *= std::max(0.0f, 1.0f - dt * 4.5f);
            if (ragdollTimer[i] <= 0.0f) {
                state[i] = PedestrianAiState::SIDEWALK_WALK;
            }
            continue;
        }

        const int32_t sIdx = roadSegIdx[i];
        if (sIdx < 0 || sIdx >= static_cast<int32_t>(world.roadNetwork.segments.size())) continue;
        const auto& seg = world.roadNetwork.segments[sIdx];

        // 1. Check pedestrian vehicle-strike vs step-back hazard avoidance
        const double dvx = posX[i] - playerVehX;
        const double dvz = posZ[i] - playerVehZ;
        const double distVeh = std::hypot(dvx, dvz);
        if (distVeh < std::max(1.2, playerVehHalfW + 0.35) && playerVehSpeedMps > 2.8) {
            state[i] = PedestrianAiState::RAGDOLL_STRUCK;
            ragdollTimer[i] = 3.2f;
            const double invD = 1.0 / std::max(0.1, distVeh);
            velX[i] = static_cast<float>((dvx * invD) * std::min(12.0, playerVehSpeedMps * 0.65));
            velZ[i] = static_cast<float>((dvz * invD) * std::min(12.0, playerVehSpeedMps * 0.65));
            if (!strike.triggered) {
                strike.triggered = true;
                strike.pedIndex = i;
            }
            continue;
        }

        // 2. Crosswalk signal check near road junctions / traffic lights
        bool mustWaitRed = false;
        const double dx0 = posX[i] - seg.x0, dz0 = posZ[i] - seg.z0;
        const double dx1 = posX[i] - seg.x1, dz1 = posZ[i] - seg.z1;
        const bool nearEnd = (dx0 * dx0 + dz0 * dz0 < 12.0 * 12.0) || (dx1 * dx1 + dz1 * dz1 < 12.0 * 12.0);
        if (nearEnd && furniture != nullptr) {
            for (const auto& item : furniture->items) {
                if (item.type != FurnitureType::TRAFFIC_LIGHT_SIGNAL) continue;
                if (std::abs(item.x - posX[i]) < 24.0 && std::abs(item.z - posZ[i]) < 24.0) {
                    // Pedestrian crosses on aspect != 2 (or Red for vehicles = Green for ped!)
                    // StreetFurniture aspect 0 = Red for cars -> Green for ped; 1/2 -> Ped waits
                    if (item.currentSignalAspect != 0) {
                        mustWaitRed = true;
                    }
                    break;
                }
            }
        }

        if (mustWaitRed) {
            state[i] = PedestrianAiState::CROSSWALK_WAIT_RED;
            velX[i] = 0.0f;
            velZ[i] = 0.0f;
            headLookYaw[i] = 0.45f * std::sin(gaitPhase[i] * 6.28318f + static_cast<float>(i));
            gaitPhase[i] = std::fmod(gaitPhase[i] + dt * 0.45f, 1.0f);
        } else {
            state[i] = nearEnd ? PedestrianAiState::CROSSWALK_CROSSING : PedestrianAiState::SIDEWALK_WALK;
            headLookYaw[i] = 0.0f;
            const double dir = static_cast<double>(laneDir[i]);
            float desVx = static_cast<float>(seg.dirX * dir * baseSpeed[i] * speedWeatherMultiplier);
            float desVz = static_cast<float>(seg.dirZ * dir * baseSpeed[i] * speedWeatherMultiplier);

            // Step back onto sidewalk curb if approaching vehicle passes closely
            if (distVeh < vehAvoidRad) {
                const double invD = 1.0 / std::max(0.25, distVeh);
                desVx += static_cast<float>((dvx * invD) * 2.2);
                desVz += static_cast<float>((dvz * invD) * 2.2);
            }

            // RVO2 local neighbor social-force separation against nearby slice
            const int32_t jStart = std::max(0, i - 6);
            const int32_t jEnd = std::min(enabledLimit, i + 6);
            for (int32_t j = jStart; j < jEnd; ++j) {
                if (j == i) continue;
                const float rx = static_cast<float>(posX[i] - posX[j]);
                const float rz = static_cast<float>(posZ[i] - posZ[j]);
                const float d2 = rx * rx + rz * rz;
                if (d2 > 1e-4f && d2 < 1.1f * 1.1f) {
                    const float d = std::sqrt(d2);
                    const float push = (1.1f - d) * 1.6f / d;
                    desVx += rx * push;
                    desVz += rz * push;
                }
            }

            velX[i] += (desVx - velX[i]) * std::min(1.0f, dt * 8.0f);
            velZ[i] += (desVz - velZ[i]) * std::min(1.0f, dt * 8.0f);
            posX[i] += velX[i] * dt;
            posZ[i] += velZ[i] * dt;

            // Keep strictly on sidewalk corridor outside asphalt lanes unless crossing
            const double relX = posX[i] - seg.x0;
            const double relZ = posZ[i] - seg.z0;
            const double along = relX * seg.dirX + relZ * seg.dirZ;
            const double lat = relX * seg.rightX + relZ * seg.rightZ;
            const double halfW = roadTierSpec(seg.tier).halfWidthM;
            const double targetSideLat = static_cast<double>(sidewalkSide[i]) * (halfW + 1.85);
            if (!nearEnd && std::abs(lat) < halfW + 0.9) {
                const double corr = targetSideLat - lat;
                posX[i] += seg.rightX * corr * 0.35;
                posZ[i] += seg.rightZ * corr * 0.35;
            }
            if (along < 1.5) {
                laneDir[i] = 1;
            } else if (along > seg.lengthM - 1.5) {
                laneDir[i] = -1;
            }

            // Building interior exclusion
            if (urban != nullptr) {
                double px = 0.0, pz = 0.0;
                if (urban->checkBuildingCollision(posX[i], posY[i], posZ[i], 0.38, px, pz)) {
                    posX[i] += px;
                    posZ[i] += pz;
                }
            }

            // Refresh ground Y periodically for LOD0/LOD1 or nearest pedestrians
            const float spd = std::hypot(velX[i], velZ[i]);
            if (spd > 0.1f) {
                yawRad[i] = std::atan2(-velZ[i], velX[i]);
                gaitPhase[i] = std::fmod(gaitPhase[i] + (spd / 1.35f) * dt, 1.0f);
            }
        }

        const float camDist = static_cast<float>(std::hypot(posX[i] - camX, posZ[i] - camZ));
        if (camDist < kLod0RadiusM) {
            GroundHit gh{};
            world.sampleGroundSurface(posX[i], posZ[i], posY[i] + 2.0, GroundLayerMask::ALL_SOLID, gh);
            if (gh.hit) posY[i] = gh.hitY;
            nearCandidates.push_back({camDist, i});
        } else if (camDist < kLod1RadiusM) {
            lod1Indices.push_back(i);
        }
    }

    if (static_cast<int32_t>(nearCandidates.size()) > kMaxLod0Near) {
        std::partial_sort(nearCandidates.begin(), nearCandidates.begin() + kMaxLod0Near, nearCandidates.end(),
                          [](const auto& a, const auto& b) { return a.first < b.first; });
        for (int32_t k = 0; k < kMaxLod0Near; ++k) {
            lod0Indices.push_back(nearCandidates[k].second);
        }
        for (size_t k = kMaxLod0Near; k < nearCandidates.size(); ++k) {
            lod1Indices.push_back(nearCandidates[k].second);
        }
    } else {
        for (const auto& p : nearCandidates) {
            lod0Indices.push_back(p.second);
        }
    }
    lod0Count = static_cast<int32_t>(lod0Indices.size());
    lod1Count = static_cast<int32_t>(lod1Indices.size());
    return strike;
}

} // namespace gwts
