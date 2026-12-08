#include "gwts_traffic_mass.hpp"
#include <algorithm>
#include <cmath>
#include <unordered_map>

namespace gwts {

float TrafficMassSoA::nextRand01() {
    rng_ ^= rng_ << 13;
    rng_ ^= rng_ >> 17;
    rng_ ^= rng_ << 5;
    return static_cast<float>(rng_ & 0xFFFFu) / 65535.0f;
}

float TrafficMassSoA::outerRightLaneOffset(const RoadPolySegment& seg) const {
    const auto& spec = roadTierSpec(seg.tier);
    if (seg.tier == RoadTier::MOTORWAY) {
        return std::max(3.2f, spec.halfWidthM - 2.6f); // Rightmost cruising lane (~8.4m from median)
    }
    if (seg.tier == RoadTier::ARTERIAL) {
        return std::max(2.6f, spec.halfWidthM * 0.66f);
    }
    return std::max(1.8f, spec.halfWidthM * 0.46f);
}

float TrafficMassSoA::passingLeftLaneOffset(const RoadPolySegment& seg) const {
    const auto& spec = roadTierSpec(seg.tier);
    if (seg.tier == RoadTier::MOTORWAY) {
        return 3.4f; // Inner fast lane next to median
    }
    if (seg.tier == RoadTier::ARTERIAL) {
        return 2.0f;
    }
    return -std::max(1.8f, spec.halfWidthM * 0.46f); // Oncoming lane for 2-lane passing
}

void TrafficMassSoA::buildSegmentGraph(const RoadNetwork& net) {
    const size_t nSeg = net.segments.size();
    segLinks.assign(nSeg, TrafficSegLink{});
    segOccupants.assign(nSeg, {});
    eligibleSegs_.clear();
    if (nSeg == 0) return;

    // Spatial hash of segment endpoints to resolve sequential & junction links in O(N)
    constexpr double kCell = 40.0;
    struct EndpointRef {
        int32_t segIdx;
        bool isStart;
        double x, y, z, outX, outZ;
        RoadTier tier;
    };
    std::unordered_map<int64_t, std::vector<EndpointRef>> grid;
    grid.reserve(nSeg * 2);

    auto cellKey = [](int32_t cx, int32_t cz) -> int64_t {
        return (static_cast<int64_t>(cz) << 24) | (static_cast<int64_t>(cx) & 0xFFFFFFLL);
    };

    for (size_t i = 0; i < nSeg; ++i) {
        const auto& s = net.segments[i];
        if (s.tier != RoadTier::RURAL_DIRT && s.lengthM > 2.0) {
            eligibleSegs_.push_back(static_cast<int32_t>(i));
        }
        const int32_t cx0 = static_cast<int32_t>(std::floor((s.x0 + 32000.0) / kCell));
        const int32_t cz0 = static_cast<int32_t>(std::floor((s.z0 + 32000.0) / kCell));
        grid[cellKey(cx0, cz0)].push_back({static_cast<int32_t>(i), true, s.x0, s.y0, s.z0, s.dirX, s.dirZ, s.tier});

        const int32_t cx1 = static_cast<int32_t>(std::floor((s.x1 + 32000.0) / kCell));
        const int32_t cz1 = static_cast<int32_t>(std::floor((s.z1 + 32000.0) / kCell));
        grid[cellKey(cx1, cz1)].push_back({static_cast<int32_t>(i), false, s.x1, s.y1, s.z1, -s.dirX, -s.dirZ, s.tier});
    }

    auto findContinuation = [&](int32_t srcIdx, bool atEnd) -> std::pair<int32_t, bool> {
        const auto& src = net.segments[srcIdx];
        const double px = atEnd ? src.x1 : src.x0;
        const double py = atEnd ? src.y1 : src.y0;
        const double pz = atEnd ? src.z1 : src.z0;
        const double travX = atEnd ? src.dirX : -src.dirX;
        const double travZ = atEnd ? src.dirZ : -src.dirZ;

        const int32_t cx = static_cast<int32_t>(std::floor((px + 32000.0) / kCell));
        const int32_t cz = static_cast<int32_t>(std::floor((pz + 32000.0) / kCell));

        int32_t bestSeg = -1;
        bool bestSameDir = true;
        double bestScore = -1e9;

        for (int dz = -1; dz <= 1; ++dz) {
            for (int dx = -1; dx <= 1; ++dx) {
                auto it = grid.find(cellKey(cx + dx, cz + dz));
                if (it == grid.end()) continue;
                for (const auto& cand : it->second) {
                    if (cand.segIdx == srcIdx) continue;
                    const double d = std::hypot(cand.x - px, cand.z - pz);
                    if (d > 24.0 || std::abs(cand.y - py) > 4.2) continue;
                    // Outbound travel vector into candidate
                    const double dot = travX * cand.outX + travZ * cand.outZ;
                    if (dot < -0.35) continue; // Avoid immediate 180-deg U-turn back onto opposing link
                    const double sameRouteBonus = (net.segments[cand.segIdx].routeName == src.routeName) ? 2.5 : 0.0;
                    const double score = dot * 3.0 - d * 0.14 + sameRouteBonus;
                    if (score > bestScore) {
                        bestScore = score;
                        bestSeg = cand.segIdx;
                        bestSameDir = cand.isStart;
                    }
                }
            }
        }
        return {bestSeg, bestSameDir};
    };

    for (size_t i = 0; i < nSeg; ++i) {
        const auto fwd = findContinuation(static_cast<int32_t>(i), true);
        const auto bwd = findContinuation(static_cast<int32_t>(i), false);
        segLinks[i].nextForwardSeg = fwd.first;
        segLinks[i].nextForwardSameDir = fwd.second;
        segLinks[i].nextBackwardSeg = bwd.first;
        segLinks[i].nextBackwardSameDir = bwd.second;
    }
}

void TrafficMassSoA::spawnVehicleAtSeg(int32_t idx, int32_t segIdx, int8_t dirSign,
                                       TrafficArchetype arch, double arcFrac, const RoadNetwork& net) {
    if (net.segments.empty()) return;
    segIdx = std::clamp(segIdx, 0, static_cast<int32_t>(net.segments.size()) - 1);
    const auto& seg = net.segments[segIdx];
    const float laneOff = outerRightLaneOffset(seg);

    vehicleId[idx] = idx + 1;
    archetype[idx] = arch;
    lodTier[idx] = TrafficLodTier::RING2_SPLINE;
    colorVariant[idx] = static_cast<uint8_t>((idx * 7 + 3) % 6);

    segmentIdx[idx] = segIdx;
    segDirSign[idx] = (dirSign >= 0) ? 1 : -1;
    segArcM[idx] = std::clamp(arcFrac, 0.05, 0.95) * seg.lengthM;
    baseLaneOffsetM[idx] = laneOff;
    laneOffsetM[idx] = laneOff;
    targetLaneOffsetM[idx] = laneOff;
    startLaneOffsetM[idx] = laneOff;
    laneChangeTimerSec[idx] = 0.0f;
    laneChangeDurationSec[idx] = 0.0f;

    const double frac = (seg.lengthM > 1e-3) ? (segArcM[idx] / seg.lengthM) : 0.0;
    const double dirX = seg.dirX * segDirSign[idx];
    const double dirZ = seg.dirZ * segDirSign[idx];
    const double rgtX = -dirZ;
    const double rgtZ = dirX;

    posX[idx] = WorldNoise::lerp(seg.x0, seg.x1, frac) + rgtX * laneOff;
    posY[idx] = WorldNoise::lerp(seg.y0, seg.y1, frac);
    posZ[idx] = WorldNoise::lerp(seg.z0, seg.z1, frac) + rgtZ * laneOff;
    yawRad[idx] = std::atan2(-dirZ, dirX);
    pitchRad[idx] = static_cast<float>(std::atan2((seg.y1 - seg.y0) * segDirSign[idx], std::max(1.0, seg.lengthM)));
    rollRad[idx] = 0.0f;
    steerAngleRad[idx] = 0.0f;

    switch (arch) {
        case TrafficArchetype::TRUCK:
            maxAccelMps2[idx] = 1.65f;
            maxDecelMps2[idx] = 4.50f; // Task 08.02 spec
            lengthM[idx] = 11.8f;
            halfWidthM[idx] = 1.25f;
            heightM[idx] = 3.65f;
            wheelRadiusM[idx] = 0.52f;
            break;
        case TrafficArchetype::BUS:
            maxAccelMps2[idx] = 1.85f;
            maxDecelMps2[idx] = 5.00f;
            lengthM[idx] = 11.6f;
            halfWidthM[idx] = 1.24f;
            heightM[idx] = 3.15f;
            wheelRadiusM[idx] = 0.48f;
            break;
        case TrafficArchetype::MOTO:
            maxAccelMps2[idx] = 4.20f;
            maxDecelMps2[idx] = 8.00f;
            lengthM[idx] = 2.15f;
            halfWidthM[idx] = 0.44f;
            heightM[idx] = 1.28f;
            wheelRadiusM[idx] = 0.31f;
            break;
        case TrafficArchetype::SERVICE:
            maxAccelMps2[idx] = 2.50f;
            maxDecelMps2[idx] = 6.20f;
            lengthM[idx] = 5.60f;
            halfWidthM[idx] = 1.02f;
            heightM[idx] = 2.45f;
            wheelRadiusM[idx] = 0.38f;
            break;
        case TrafficArchetype::SEDAN_VAN:
        default:
            maxAccelMps2[idx] = 3.10f;
            maxDecelMps2[idx] = 7.50f; // Task 08.02 spec
            lengthM[idx] = 4.85f;
            halfWidthM[idx] = 0.94f;
            heightM[idx] = 1.48f;
            wheelRadiusM[idx] = 0.35f;
            break;
    }

    const float roadLim = static_cast<float>(currentSpeedLimitMps(idx, net));
    const float initSpd = roadLim * (0.72f + 0.18f * nextRand01());
    desiredSpeedMps[idx] = roadLim;
    speedMps[idx] = initSpd;
    velX[idx] = dirX * initSpd;
    velZ[idx] = dirZ * initSpd;
    idmAccelMps2[idx] = 0.0f;
    wheelSpinRad[idx] = 0.0f;
    suspCompM[idx] = {0.06f, 0.06f, 0.06f, 0.06f};

    braking[idx] = 0;
    leftSignal[idx] = 0;
    rightSignal[idx] = 0;
    hazardBlinkers[idx] = 0;
    headlightsOn[idx] = 0;
    crashed[idx] = 0;

    slowBlockedSec[idx] = 0.0f;
    signalPreWaitSec[idx] = 0.0f;
    stuckNonRedSec[idx] = 0.0f;
    offCameraSec[idx] = 0.0f;
    priorityYieldTimerSec[idx] = 0.0f;
    priorityBoostTimerSec[idx] = 0.0f;
}

void TrafficMassSoA::init(const ContinentalTerrainWorld& world, int32_t desiredCount) {
    count = std::clamp(desiredCount, 0, kMaxVehicles);
    buildSegmentGraph(world.roadNetwork);

    vehicleId.assign(count, 0);
    archetype.assign(count, TrafficArchetype::SEDAN_VAN);
    lodTier.assign(count, TrafficLodTier::RING2_SPLINE);
    colorVariant.assign(count, 0);

    segmentIdx.assign(count, 0);
    segArcM.assign(count, 0.0);
    segDirSign.assign(count, 1);
    baseLaneOffsetM.assign(count, 2.5f);
    laneOffsetM.assign(count, 2.5f);
    targetLaneOffsetM.assign(count, 2.5f);
    startLaneOffsetM.assign(count, 2.5f);
    laneChangeTimerSec.assign(count, 0.0f);
    laneChangeDurationSec.assign(count, 0.0f);

    posX.assign(count, 0.0);
    posY.assign(count, 14.0);
    posZ.assign(count, 0.0);
    velX.assign(count, 0.0);
    velZ.assign(count, 0.0);
    yawRad.assign(count, 0.0);
    pitchRad.assign(count, 0.0f);
    rollRad.assign(count, 0.0f);
    steerAngleRad.assign(count, 0.0f);

    speedMps.assign(count, 0.0f);
    desiredSpeedMps.assign(count, 18.0f);
    idmAccelMps2.assign(count, 0.0f);
    maxAccelMps2.assign(count, 2.5f);
    maxDecelMps2.assign(count, 6.0f);
    lengthM.assign(count, 4.8f);
    halfWidthM.assign(count, 0.95f);
    heightM.assign(count, 1.5f);
    wheelRadiusM.assign(count, 0.36f);
    wheelSpinRad.assign(count, 0.0f);
    suspCompM.assign(count, {0.06f, 0.06f, 0.06f, 0.06f});

    braking.assign(count, 0);
    leftSignal.assign(count, 0);
    rightSignal.assign(count, 0);
    hazardBlinkers.assign(count, 0);
    headlightsOn.assign(count, 0);
    crashed.assign(count, 0);

    slowBlockedSec.assign(count, 0.0f);
    signalPreWaitSec.assign(count, 0.0f);
    stuckNonRedSec.assign(count, 0.0f);
    offCameraSec.assign(count, 0.0f);
    priorityYieldTimerSec.assign(count, 0.0f);
    priorityBoostTimerSec.assign(count, 0.0f);

    if (eligibleSegs_.empty() || count == 0) return;

    // Exact 50% sedan/van, 25% truck, 10% bus, 10% moto, 5% service distribution over cyclic 20-vehicle blocks
    auto archForIdx = [](int32_t i) -> TrafficArchetype {
        const int m = i % 20;
        if (m < 10) return TrafficArchetype::SEDAN_VAN; // 10/20 = 50%
        if (m < 15) return TrafficArchetype::TRUCK;     //  5/20 = 25%
        if (m < 17) return TrafficArchetype::BUS;       //  2/20 = 10%
        if (m < 19) return TrafficArchetype::MOTO;      //  2/20 = 10%
        return TrafficArchetype::SERVICE;               //  1/20 =  5%
    };

    const size_t nElig = eligibleSegs_.size();
    for (int32_t i = 0; i < count; ++i) {
        // Place ~1/3 near Metro/E50 corridors so traffic feels rich right out of HQ, remainder continent-wide
        int32_t segPick = 0;
        if (i < count / 3) {
            segPick = eligibleSegs_[(i * 7) % std::min<size_t>(nElig, 180)];
        } else {
            segPick = eligibleSegs_[(i * 37 + 11) % nElig];
        }
        const int8_t dirSign = (i % 2 == 0) ? 1 : -1;
        const double arcFrac = 0.15 + 0.70 * ((i % 5) / 4.0);
        spawnVehicleAtSeg(i, segPick, dirSign, archForIdx(i), arcFrac, world.roadNetwork);
    }
    rebuildSegmentOccupancy();
}

double TrafficMassSoA::currentSpeedLimitMps(int32_t idx, const RoadNetwork& net) const {
    const int32_t sIdx = segmentIdx[idx];
    if (sIdx < 0 || sIdx >= static_cast<int32_t>(net.segments.size())) return 13.8;
    const auto& seg = net.segments[sIdx];
    const auto& spec = roadTierSpec(seg.tier);
    double kmh = static_cast<double>(spec.speedLimitKmh);
    if (archetype[idx] == TrafficArchetype::TRUCK || archetype[idx] == TrafficArchetype::BUS) {
        kmh = std::min(kmh, 88.0); // European heavy commercial limiter
    } else if (archetype[idx] == TrafficArchetype::SEDAN_VAN) {
        kmh *= (0.94 + 0.10 * ((idx % 5) / 4.0));
    }
    return kmh / 3.6;
}

int32_t TrafficMassSoA::nextConnectedSegment(int32_t segIdx, int8_t dirSign, int8_t& outNewDirSign) const {
    if (segIdx < 0 || segIdx >= static_cast<int32_t>(segLinks.size())) return -1;
    const auto& lnk = segLinks[segIdx];
    if (dirSign >= 0) {
        outNewDirSign = lnk.nextForwardSameDir ? 1 : -1;
        return lnk.nextForwardSeg;
    }
    outNewDirSign = lnk.nextBackwardSameDir ? 1 : -1;
    return lnk.nextBackwardSeg;
}

FleetVehicleClass TrafficMassSoA::toFleetClass(int32_t idx) const {
    switch (archetype[idx]) {
        case TrafficArchetype::TRUCK:     return FleetVehicleClass::SEMI_TRUCK;
        case TrafficArchetype::BUS:       return FleetVehicleClass::CITY_BUS;
        case TrafficArchetype::MOTO:      return FleetVehicleClass::MOTORCYCLE;
        case TrafficArchetype::SERVICE:   return FleetVehicleClass::DELIVERY_VAN;
        case TrafficArchetype::SEDAN_VAN:
        default:
            return (idx % 3 == 0) ? FleetVehicleClass::DELIVERY_VAN : FleetVehicleClass::EXECUTIVE_SEDAN;
    }
}

void TrafficMassSoA::markCrashed(int32_t idx) {
    if (idx < 0 || idx >= count) return;
    crashed[idx] = 1;
    hazardBlinkers[idx] = 1;
    braking[idx] = 1;
    speedMps[idx] *= 0.25f;
}

void TrafficMassSoA::recycleVehicleToClearSegment(int32_t idx, const ContinentalTerrainWorld& world,
                                                  double avoidX, double avoidZ) {
    if (idx < 0 || idx >= count || eligibleSegs_.empty()) return;
    const size_t nElig = eligibleSegs_.size();
    for (int tries = 0; tries < 24; ++tries) {
        const int32_t candSeg = eligibleSegs_[(static_cast<size_t>(idx * 19 + tries * 43 + static_cast<int>(nextRand01() * 97.0f))) % nElig];
        const auto& seg = world.roadNetwork.segments[candSeg];
        const double mx = 0.5 * (seg.x0 + seg.x1);
        const double mz = 0.5 * (seg.z0 + seg.z1);
        const double dist = std::hypot(mx - avoidX, mz - avoidZ);
        if (dist > 260.0 && dist < 3800.0) {
            spawnVehicleAtSeg(idx, candSeg, segDirSign[idx], archetype[idx], 0.35 + 0.3 * nextRand01(), world.roadNetwork);
            return;
        }
    }
    const int32_t fallbackSeg = eligibleSegs_[(idx * 31 + 5) % nElig];
    spawnVehicleAtSeg(idx, fallbackSeg, segDirSign[idx], archetype[idx], 0.5, world.roadNetwork);
}

void TrafficMassSoA::rebuildSegmentOccupancy() {
    for (auto& vec : segOccupants) vec.clear();
    const int32_t nSeg = static_cast<int32_t>(segOccupants.size());
    for (int32_t i = 0; i < count; ++i) {
        const int32_t s = segmentIdx[i];
        if (s >= 0 && s < nSeg) {
            segOccupants[s].push_back(i);
        }
    }
}

void TrafficMassSoA::stepKinematicsAndLod(double dtSec,
                                          const ContinentalTerrainWorld& world,
                                          double camX, double camZ,
                                          double camFwdX, double camFwdZ,
                                          float densityScale,
                                          float weatherSpeedScale,
                                          bool autoHeadlights) {
    if (count == 0 || world.roadNetwork.segments.empty()) return;
    const double dt = std::clamp(dtSec, 0.0, 0.1);
    const auto& segs = world.roadNetwork.segments;
    const int32_t nSegs = static_cast<int32_t>(segs.size());

    // 1. Classify LOD rings around camera while enforcing mobile max Ring0 cap (scaled by density)
    const int32_t ring0Cap = std::clamp(static_cast<int32_t>(std::round(kMaxRing0Physics * densityScale)), 6, 24);
    ringSortScratch_.clear();
    ringSortScratch_.reserve(count);

    ring0ActiveCount = 0;
    ring1ActiveCount = 0;
    ring2ActiveCount = 0;

    for (int32_t i = 0; i < count; ++i) {
        const double dx = posX[i] - camX;
        const double dz = posZ[i] - camZ;
        const double d = std::hypot(dx, dz);
        if (d < kRing0RadiusM) {
            ringSortScratch_.emplace_back(d, i);
            lodTier[i] = TrafficLodTier::RING1_BICYCLE; // Promoted below up to ring0Cap
        } else if (d < kRing1RadiusM) {
            lodTier[i] = TrafficLodTier::RING1_BICYCLE;
            ring1ActiveCount++;
        } else {
            lodTier[i] = TrafficLodTier::RING2_SPLINE;
            ring2ActiveCount++;
        }
    }

    if (!ringSortScratch_.empty()) {
        const size_t promoteN = std::min<size_t>(ringSortScratch_.size(), static_cast<size_t>(ring0Cap));
        if (ringSortScratch_.size() > promoteN) {
            std::nth_element(ringSortScratch_.begin(),
                             ringSortScratch_.begin() + promoteN,
                             ringSortScratch_.end(),
                             [](const auto& a, const auto& b) { return a.first < b.first; });
        }
        for (size_t k = 0; k < ringSortScratch_.size(); ++k) {
            const int32_t idx = ringSortScratch_[k].second;
            if (k < promoteN) {
                lodTier[idx] = TrafficLodTier::RING0_PHYSICS;
                ring0ActiveCount++;
            } else {
                lodTier[idx] = TrafficLodTier::RING1_BICYCLE;
                ring1ActiveCount++;
            }
        }
    }

    // 2. Integrate spline progression, lane-change quintic curves & LOD-tiered kinematics
    for (int32_t i = 0; i < count; ++i) {
        headlightsOn[i] = autoHeadlights ? 1 : 0;

        // Track off-camera duration for graceful cleanup of crashed/stuck off-lane vehicles (> 30s)
        const double cdx = posX[i] - camX;
        const double cdz = posZ[i] - camZ;
        const double cDist = std::hypot(cdx, cdz);
        const bool inFront = (cdx * camFwdX + cdz * camFwdZ) > -25.0;
        if (cDist > 210.0 || (!inFront && cDist > 55.0)) {
            offCameraSec[i] += static_cast<float>(dt);
        } else {
            offCameraSec[i] = 0.0f;
        }

        if (crashed[i]) {
            hazardBlinkers[i] = 1;
            braking[i] = 1;
            speedMps[i] = std::max(0.0f, speedMps[i] - static_cast<float>(maxDecelMps2[i] * dt));
            posX[i] += velX[i] * dt * 0.2;
            posZ[i] += velZ[i] * dt * 0.2;
            velX[i] *= std::max(0.0, 1.0 - dt * 4.0);
            velZ[i] *= std::max(0.0, 1.0 - dt * 4.0);
            if (offCameraSec[i] > 30.0f) {
                recycleVehicleToClearSegment(i, world, camX, camZ);
            }
            continue;
        }

        int32_t sIdx = std::clamp(segmentIdx[i], 0, nSegs - 1);
        const RoadPolySegment* seg = &segs[sIdx];
        const float rawLim = static_cast<float>(currentSpeedLimitMps(i, world.roadNetwork));
        desiredSpeedMps[i] = std::max(4.5f, rawLim * weatherSpeedScale);

        // Smooth quintic lane offset interpolation when an overtake lane change is active
        if (laneChangeDurationSec[i] > 0.01f) {
            laneChangeTimerSec[i] += static_cast<float>(dt);
            const float u = std::clamp(laneChangeTimerSec[i] / laneChangeDurationSec[i], 0.0f, 1.0f);
            const float quintic = u * u * u * (10.0f + u * (-15.0f + 6.0f * u));
            laneOffsetM[i] = startLaneOffsetM[i] + (targetLaneOffsetM[i] - startLaneOffsetM[i]) * quintic;
            if (u >= 1.0f) {
                laneOffsetM[i] = targetLaneOffsetM[i];
                laneChangeDurationSec[i] = 0.0f;
                leftSignal[i] = 0;
                rightSignal[i] = 0;
            }
        } else {
            laneOffsetM[i] += (targetLaneOffsetM[i] - laneOffsetM[i]) * static_cast<float>(std::min(1.0, dt * 4.0));
        }

        // Apply IDM acceleration (preserving speed across 90m Ring0/Ring1/Ring2 LOD transitions)
        const float nextSpd = std::clamp(
            speedMps[i] + idmAccelMps2[i] * static_cast<float>(dt),
            0.0f,
            desiredSpeedMps[i] * 1.15f);
        braking[i] = (idmAccelMps2[i] < -1.1f || nextSpd < 0.35f) ? 1 : 0;
        speedMps[i] = nextSpd;

        // Advance arc along spline segment, transitioning across connected segments seamlessly
        double arc = segArcM[i] + static_cast<double>(nextSpd) * dt;
        int hopGuard = 0;
        while (arc >= seg->lengthM && hopGuard < 4) {
            arc -= seg->lengthM;
            int8_t nextDir = 1;
            const int32_t nxt = nextConnectedSegment(sIdx, segDirSign[i], nextDir);
            if (nxt >= 0 && nxt < nSegs) {
                sIdx = nxt;
                seg = &segs[sIdx];
                segDirSign[i] = nextDir;
                if (laneChangeDurationSec[i] <= 0.01f) {
                    const float newOuter = outerRightLaneOffset(*seg);
                    baseLaneOffsetM[i] = newOuter;
                    if (std::abs(laneOffsetM[i] - targetLaneOffsetM[i]) < 0.3f) {
                        targetLaneOffsetM[i] = newOuter;
                    }
                }
            } else {
                // Dead-end road endpoint: cleanly turn around into opposing lane
                segDirSign[i] = -segDirSign[i];
                arc = std::max(0.0, seg->lengthM - arc);
                break;
            }
            hopGuard++;
        }

        segmentIdx[i] = sIdx;
        segArcM[i] = std::clamp(arc, 0.0, seg->lengthM);

        const double t = (seg->lengthM > 1e-3) ? (segArcM[i] / seg->lengthM) : 0.0;
        const double dirX = seg->dirX * segDirSign[i];
        const double dirZ = seg->dirZ * segDirSign[i];
        const double rgtX = -dirZ;
        const double rgtZ = dirX;

        const double targetPosX = WorldNoise::lerp(seg->x0, seg->x1, t) + rgtX * laneOffsetM[i];
        const double targetPosZ = WorldNoise::lerp(seg->z0, seg->z1, t) + rgtZ * laneOffsetM[i];
        const double targetDeckY = WorldNoise::lerp(seg->y0, seg->y1, t);
        const double splineYaw = std::atan2(-dirZ, dirX);

        // Compute heading difference for bicycle steering angle & suspension pitch/roll
        double yawDiff = splineYaw - yawRad[i];
        while (yawDiff > kPi) yawDiff -= 2.0 * kPi;
        while (yawDiff < -kPi) yawDiff += 2.0 * kPi;

        if (lodTier[i] == TrafficLodTier::RING0_PHYSICS) {
            // Smooth rigid-frame yaw/position alignment + terrain/bridge deck sample + 4-corner spring response
            const double blend = std::min(1.0, dt * 10.5);
            posX[i] = WorldNoise::lerp(posX[i], targetPosX, blend);
            posZ[i] = WorldNoise::lerp(posZ[i], targetPosZ, blend);
            yawRad[i] += yawDiff * std::min(1.0, dt * 8.0);
            steerAngleRad[i] = static_cast<float>(std::clamp(yawDiff * 1.4, -0.55, 0.55));

            GroundHit gh{};
            if (world.sampleGroundSurface(posX[i], posZ[i], targetDeckY + 2.5, GroundLayerMask::ALL_SOLID, gh) && gh.hit) {
                posY[i] = WorldNoise::lerp(posY[i], gh.hitY, std::min(1.0, dt * 16.0));
            } else {
                posY[i] = targetDeckY;
            }
            const float targetPitch = static_cast<float>(
                std::atan2((seg->y1 - seg->y0) * segDirSign[i], std::max(1.0, seg->lengthM))
                - std::clamp(idmAccelMps2[i] * 0.008f, -0.05f, 0.05f));
            const float targetRoll = static_cast<float>(
                std::clamp(static_cast<double>(nextSpd * steerAngleRad[i]) * 0.006, -0.07, 0.07));
            pitchRad[i] += (targetPitch - pitchRad[i]) * static_cast<float>(std::min(1.0, dt * 9.0));
            rollRad[i] += (targetRoll - rollRad[i]) * static_cast<float>(std::min(1.0, dt * 9.0));

            // 4-wheel suspension travel (FL, FR, RL, RR) reacting to longitudinal dive/squat + roll
            const float baseComp = 0.065f;
            const float dive = pitchRad[i] * 0.18f;
            const float lean = rollRad[i] * 0.22f;
            suspCompM[i][0] = std::clamp(baseComp - dive - lean, 0.01f, 0.16f);
            suspCompM[i][1] = std::clamp(baseComp - dive + lean, 0.01f, 0.16f);
            suspCompM[i][2] = std::clamp(baseComp + dive - lean, 0.01f, 0.16f);
            suspCompM[i][3] = std::clamp(baseComp + dive + lean, 0.01f, 0.16f);
        } else if (lodTier[i] == TrafficLodTier::RING1_BICYCLE) {
            // Bicycle kinematics + deck ground clamp (smooth continuity at 90m threshold)
            posX[i] = targetPosX;
            posZ[i] = targetPosZ;
            posY[i] = targetDeckY;
            yawRad[i] += yawDiff * std::min(1.0, dt * 12.0);
            steerAngleRad[i] = static_cast<float>(std::clamp(yawDiff * 1.2, -0.45, 0.45));
            pitchRad[i] = static_cast<float>(std::atan2((seg->y1 - seg->y0) * segDirSign[i], std::max(1.0, seg->lengthM)));
            rollRad[i] *= 0.85f;
        } else {
            // Ring2 1D spline scalar follow
            posX[i] = targetPosX;
            posZ[i] = targetPosZ;
            posY[i] = targetDeckY;
            yawRad[i] = splineYaw;
            steerAngleRad[i] = 0.0f;
            pitchRad[i] = 0.0f;
            rollRad[i] = 0.0f;
        }

        const double fX = std::cos(yawRad[i]);
        const double fZ = -std::sin(yawRad[i]);
        velX[i] = fX * nextSpd;
        velZ[i] = fZ * nextSpd;
        wheelSpinRad[i] = std::fmod(wheelSpinRad[i] + static_cast<float>(nextSpd * dt / std::max(0.25f, wheelRadiusM[i])), 6.2831853f);
    }

    rebuildSegmentOccupancy();
}

} // namespace gwts
