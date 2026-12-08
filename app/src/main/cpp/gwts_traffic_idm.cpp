#include "gwts_traffic_idm.hpp"
#include <algorithm>
#include <cmath>

namespace gwts {

namespace {

// Returns positive longitudinal distance from self front bumper to target rear edge if inside beam
double rayVsObbForwardDist(double originX, double originZ,
                           double rayDirX, double rayDirZ,
                           double targetX, double targetZ,
                           double targetYawRad, double tgtHalfLen, double tgtHalfWid,
                           double beamHalfWidthM, double maxRangeM) {
    const double toTx = targetX - originX;
    const double toTz = targetZ - originZ;
    const double proj = toTx * rayDirX + toTz * rayDirZ;
    if (proj < -1.0 || proj > maxRangeM + tgtHalfLen) return maxRangeM + 100.0;

    // Project beam closest point onto target OBB local axes
    const double px = originX + rayDirX * std::clamp(proj, 0.0, maxRangeM);
    const double pz = originZ + rayDirZ * std::clamp(proj, 0.0, maxRangeM);
    const double dx = px - targetX;
    const double dz = pz - targetZ;
    const double tfX = std::cos(targetYawRad);
    const double tfZ = -std::sin(targetYawRad);
    const double trX = -tfZ;
    const double trZ = tfX;

    const double localLong = std::abs(dx * tfX + dz * tfZ);
    const double localLat  = std::abs(dx * trX + dz * trZ);

    const double maxLatAllowed = tgtHalfWid + beamHalfWidthM;
    const double maxLongAllowed = tgtHalfLen + 0.65;
    if (localLat <= maxLatAllowed && localLong <= maxLongAllowed) {
        const double edgeProj = proj - (tgtHalfLen * std::abs(rayDirX * tfX + rayDirZ * tfZ) +
                                        tgtHalfWid * std::abs(rayDirX * trX + rayDirZ * trZ));
        return std::max(0.0, edgeProj);
    }
    return maxRangeM + 100.0;
}

} // namespace

double TrafficIdmSolver::evalIdmAccel(double v, double v0, double sGap, double deltaV,
                                      double aMax, double bComfort, double headwaySec) {
    const double safeV0 = std::max(3.5, v0);
    const double safeS  = std::max(0.25, sGap);
    const double sqrtAB = std::sqrt(std::max(0.1, aMax * bComfort));
    const double sStar  = kStandstillGapM + std::max(0.0, v * headwaySec + (v * deltaV) / (2.0 * sqrtAB));
    const double freeTerm = std::pow(v / safeV0, 4.0);
    const double intTerm  = (sStar / safeS) * (sStar / safeS);
    return std::clamp(aMax * (1.0 - freeTerm - intTerm), -bComfort * 1.45, aMax);
}

double TrafficIdmSolver::castFiveRayFan(int32_t selfIdx,
                                        const TrafficMassSoA& traffic,
                                        const PlayerHazardBox& playerHazard,
                                        double* outLeadVelAlong,
                                        bool* outIsPlayerHit) const {
    static constexpr double kFanAnglesRad[5] = {0.0, -0.20944, 0.20944, -0.48869, 0.48869}; // 0, +-12, +-28 deg
    static constexpr double kBeamWidths[5]   = {0.95, 0.72, 0.72, 0.45, 0.45};

    const double selfX = traffic.posX[selfIdx];
    const double selfY = traffic.posY[selfIdx];
    const double selfZ = traffic.posZ[selfIdx];
    const double selfYaw = traffic.yawRad[selfIdx];
    const double selfFwdX = std::cos(selfYaw);
    const double selfFwdZ = -std::sin(selfYaw);
    const double selfHalfL = 0.5 * static_cast<double>(traffic.lengthM[selfIdx]);
    const double selfHalfW = static_cast<double>(traffic.halfWidthM[selfIdx]);
    const double frontX = selfX + selfFwdX * selfHalfL;
    const double frontZ = selfZ + selfFwdZ * selfHalfL;

    double bestGap = kMaxRayRangeM + 50.0;
    double bestLeadVel = traffic.speedMps[selfIdx];
    bool playerHit = false;

    for (int r = 0; r < 5; ++r) {
        const double ang = selfYaw + kFanAnglesRad[r];
        const double rX = std::cos(ang);
        const double rZ = -std::sin(ang);
        const double beamW = (r == 0) ? std::max(0.85, selfHalfW * 0.92) : kBeamWidths[r];
        const double rayCap = (r == 0) ? kMaxRayRangeM : (r <= 2 ? 62.0 : 32.0);

        // 1. Check Player vehicle OBB
        if (playerHazard.active && std::abs(playerHazard.y - selfY) <= 5.0) {
            const double d = rayVsObbForwardDist(
                frontX, frontZ, rX, rZ,
                playerHazard.x, playerHazard.z, playerHazard.yawRad,
                playerHazard.halfLengthM, playerHazard.halfWidthM,
                beamW, rayCap);
            if (d <= rayCap && d < bestGap) {
                bestGap = d;
                bestLeadVel = playerHazard.velX * selfFwdX + playerHazard.velZ * selfFwdZ;
                playerHit = true;
            }
        }

        // 2. Check nearby AI traffic OBBs (within 120m bounding check first)
        for (int32_t j = 0; j < traffic.count; ++j) {
            if (j == selfIdx) continue;
            if (std::abs(traffic.posY[j] - selfY) > 5.0) continue;
            const double dx = traffic.posX[j] - selfX;
            const double dz = traffic.posZ[j] - selfZ;
            if (dx * dx + dz * dz > 125.0 * 125.0) continue;
            // Ensure candidate is ahead
            if (dx * selfFwdX + dz * selfFwdZ < -1.0) continue;

            const double d = rayVsObbForwardDist(
                frontX, frontZ, rX, rZ,
                traffic.posX[j], traffic.posZ[j], traffic.yawRad[j],
                0.5 * static_cast<double>(traffic.lengthM[j]),
                static_cast<double>(traffic.halfWidthM[j]),
                beamW, rayCap);
            if (d <= rayCap && d < bestGap) {
                bestGap = d;
                bestLeadVel = traffic.velX[j] * selfFwdX + traffic.velZ[j] * selfFwdZ;
                playerHit = false;
            }
        }
    }

    if (outLeadVelAlong) *outLeadVelAlong = bestLeadVel;
    if (outIsPlayerHit) *outIsPlayerHit = playerHit;
    return bestGap;
}

void TrafficIdmSolver::step(double dtSec,
                            TrafficMassSoA& traffic,
                            const ContinentalTerrainWorld& world,
                            const IntersectionController& intersections,
                            const PlayerHazardBox& playerHazard,
                            float weatherHeadwaySec) {
    if (traffic.count == 0) return;
    const double dt = std::clamp(dtSec, 0.001, 0.1);
    const double headway = std::clamp(static_cast<double>(weatherHeadwaySec), 1.6, 3.2);
    const auto& segs = world.roadNetwork.segments;
    const int32_t nSegs = static_cast<int32_t>(segs.size());

    metrics.ring0RayCasts = 0;

    // Collect vehicles currently inside roundabout rings for yield checks
    circVehX_.clear();
    circVehZ_.clear();
    if (playerHazard.active) {
        circVehX_.push_back(playerHazard.x);
        circVehZ_.push_back(playerHazard.z);
    }
    for (int32_t i = 0; i < traffic.count; ++i) {
        if (traffic.lodTier[i] != TrafficLodTier::RING2_SPLINE) {
            circVehX_.push_back(traffic.posX[i]);
            circVehZ_.push_back(traffic.posZ[i]);
        }
    }

    for (int32_t i = 0; i < traffic.count; ++i) {
        if (traffic.crashed[i]) {
            traffic.idmAccelMps2[i] = -traffic.maxDecelMps2[i];
            continue;
        }

        const double v = static_cast<double>(traffic.speedMps[i]);
        const double v0 = static_cast<double>(traffic.desiredSpeedMps[i]);
        const double aMax = static_cast<double>(traffic.maxAccelMps2[i]);
        const double bMax = static_cast<double>(traffic.maxDecelMps2[i]);
        const double yaw = traffic.yawRad[i];
        const double fwdX = std::cos(yaw);
        const double fwdZ = -std::sin(yaw);

        double bestGap = 1e9;
        double leadVel = v0;
        bool playerBlocked = false;

        if (traffic.lodTier[i] != TrafficLodTier::RING2_SPLINE) {
            // Ring0 & Ring1: 5-ray forward hazard cone + intersection/crossing stop lines
            bestGap = castFiveRayFan(i, traffic, playerHazard, &leadVel, &playerBlocked);
            if (traffic.lodTier[i] == TrafficLodTier::RING0_PHYSICS) {
                metrics.ring0RayCasts += 5;
            }

            const IntersectionYieldResult iYield = intersections.evaluateVehicleApproach(
                traffic.posX[i], traffic.posY[i], traffic.posZ[i],
                fwdX, fwdZ, v, &circVehX_, &circVehZ_);
            if (iYield.mustStop) {
                const double frontOffset = 0.5 * static_cast<double>(traffic.lengthM[i]);
                const double stopGap = std::max(0.25, iYield.distToStopLineM - frontOffset + kStandstillGapM);
                if (stopGap < bestGap) {
                    bestGap = stopGap;
                    leadVel = 0.0;
                    playerBlocked = false;
                }
            }
        } else {
            // Ring2 (>350m): O(1) spline lane occupancy buffer + player proximity check
            const int32_t sIdx = traffic.segmentIdx[i];
            if (sIdx >= 0 && sIdx < nSegs) {
                const double selfArc = traffic.segArcM[i];
                const double selfLen = segs[sIdx].lengthM;
                const auto checkOccupantsOnSeg = [&](int32_t targetSeg, int8_t targetDir, double arcBaseOffset) {
                    if (targetSeg < 0 || targetSeg >= nSegs) return;
                    for (int32_t occ : traffic.segOccupants[targetSeg]) {
                        if (occ == i) continue;
                        if (traffic.segDirSign[occ] != targetDir) continue;
                        if (std::abs(traffic.laneOffsetM[occ] - traffic.laneOffsetM[i]) > 1.75f) continue;
                        const double relArc = (arcBaseOffset > 0.0)
                            ? (arcBaseOffset + traffic.segArcM[occ])
                            : (traffic.segArcM[occ] - selfArc);
                        const double bumperGap = relArc - 0.5 * (traffic.lengthM[i] + traffic.lengthM[occ]);
                        if (bumperGap > -1.0 && bumperGap < bestGap) {
                            bestGap = std::max(0.3, bumperGap);
                            leadVel = traffic.speedMps[occ];
                        }
                    }
                };
                checkOccupantsOnSeg(sIdx, traffic.segDirSign[i], 0.0);
                int8_t nxtDir = 1;
                const int32_t nxtSeg = traffic.nextConnectedSegment(sIdx, traffic.segDirSign[i], nxtDir);
                if (nxtSeg >= 0) {
                    checkOccupantsOnSeg(nxtSeg, nxtDir, std::max(0.0, selfLen - selfArc));
                }
            }
            if (playerHazard.active && std::abs(playerHazard.y - traffic.posY[i]) <= 5.0) {
                const double dx = playerHazard.x - traffic.posX[i];
                const double dz = playerHazard.z - traffic.posZ[i];
                const double along = dx * fwdX + dz * fwdZ;
                const double lat = std::abs(-dx * fwdZ + dz * fwdX);
                if (along > 0.0 && along < 95.0 && lat < 3.4) {
                    const double pGap = std::max(0.4, along - playerHazard.halfLengthM - 0.5 * traffic.lengthM[i]);
                    if (pGap < bestGap) {
                        bestGap = pGap;
                        leadVel = playerHazard.velX * fwdX + playerHazard.velZ * fwdZ;
                        playerBlocked = true;
                    }
                }
            }
            // Ring2 signal stop line check
            const IntersectionYieldResult iYield = intersections.evaluateVehicleApproach(
                traffic.posX[i], traffic.posY[i], traffic.posZ[i],
                fwdX, fwdZ, v, nullptr, nullptr);
            if (iYield.mustStop) {
                const double frontOffset = 0.5 * static_cast<double>(traffic.lengthM[i]);
                const double stopGap = std::max(0.25, iYield.distToStopLineM - frontOffset + kStandstillGapM);
                if (stopGap < bestGap) {
                    bestGap = stopGap;
                    leadVel = 0.0;
                    playerBlocked = false;
                }
            }
        }

        // Priority yield from anti-deadlock watchdog
        if (traffic.priorityYieldTimerSec[i] > 0.0f) {
            traffic.priorityYieldTimerSec[i] = std::max(0.0f, traffic.priorityYieldTimerSec[i] - static_cast<float>(dt));
            bestGap = std::min(bestGap, 3.8);
            leadVel = 0.0;
        } else if (traffic.priorityBoostTimerSec[i] > 0.0f) {
            traffic.priorityBoostTimerSec[i] = std::max(0.0f, traffic.priorityBoostTimerSec[i] - static_cast<float>(dt));
        }

        double rawAccel = 0.0;
        if (bestGap < kMaxRayRangeM) {
            const double deltaV = v - leadVel;
            rawAccel = evalIdmAccel(v, v0, bestGap, deltaV, aMax, bMax, headway);

            // Emergency ABS / Horn / Near-miss hazard trigger for sudden cut-in or hard closing velocity
            const double ttc = (deltaV > 1.5) ? (bestGap / deltaV) : 99.0;
            if ((ttc < 1.35 && v > 6.5) || (bestGap < 5.5 && deltaV > 4.0)) {
                rawAccel = -bMax;
                metrics.emergencyBrakesTriggered++;
                if (playerBlocked) {
                    metrics.aiHornPulses++;
                }
                if (bestGap < 4.8 && v > 8.0) {
                    traffic.hazardBlinkers[i] = 1;
                }
            } else if (traffic.hazardBlinkers[i] && bestGap > 14.0 && v > 3.0) {
                traffic.hazardBlinkers[i] = 0;
            }
        } else {
            // Free-flow acceleration curve
            rawAccel = aMax * (1.0 - std::pow(v / std::max(3.5, v0), 4.0));
            if (traffic.hazardBlinkers[i] && v > 3.0) {
                traffic.hazardBlinkers[i] = 0;
            }
        }

        // Clamp stop-line creep cleanly to exact stop within 3.5-5.0 m behind bumper
        if (bestGap <= kStandstillGapM + 0.6 && leadVel < 0.8) {
            rawAccel = std::min(rawAccel, -bMax * 0.92);
        }

        // Smooth archetype reaction filter (~0.24s)
        const double reactAlpha = std::min(1.0, dt * 8.5);
        traffic.idmAccelMps2[i] = static_cast<float>(
            WorldNoise::lerp(static_cast<double>(traffic.idmAccelMps2[i]), rawAccel, reactAlpha));

        // Update slow-blocked timer (only if impeded by slower lead vehicle, not red light)
        const bool impededByVehicle = (bestGap < 52.0 && leadVel > 0.25 && v < v0 * 0.78);
        if (impededByVehicle) {
            traffic.slowBlockedSec[i] += static_cast<float>(dt);
        } else {
            traffic.slowBlockedSec[i] = std::max(0.0f, traffic.slowBlockedSec[i] - static_cast<float>(dt) * 1.5f);
        }
    }
}

} // namespace gwts
