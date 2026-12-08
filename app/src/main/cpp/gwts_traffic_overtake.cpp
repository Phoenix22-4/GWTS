#include "gwts_traffic_overtake.hpp"
#include <algorithm>
#include <cmath>

namespace gwts {

void TrafficOvertakeSolver::scanLaneGaps(int32_t selfIdx,
                                         double targetLaneOffsetM,
                                         const TrafficMassSoA& traffic,
                                         const PlayerHazardBox& playerHazard,
                                         double& outFrontClearM,
                                         double& outRearClearM,
                                         double& outFrontSpeedMps,
                                         double& outOncomingClearM) {
    outFrontClearM = 999.0;
    outRearClearM = 999.0;
    outFrontSpeedMps = 50.0;
    outOncomingClearM = 999.0;

    const double sx = traffic.posX[selfIdx];
    const double sy = traffic.posY[selfIdx];
    const double sz = traffic.posZ[selfIdx];
    const double syaw = traffic.yawRad[selfIdx];
    const double fwdX = std::cos(syaw);
    const double fwdZ = -std::sin(syaw);
    const double rgtX = -fwdZ;
    const double rgtZ = fwdX;
    const double curLane = static_cast<double>(traffic.laneOffsetM[selfIdx]);
    const double halfSelfLen = 0.5 * static_cast<double>(traffic.lengthM[selfIdx]);

    auto considerTarget = [&](double tx, double ty, double tz, double tvx, double tvz,
                              double tYaw, double tHalfLen) {
        if (std::abs(ty - sy) > 5.0) return;
        const double dx = tx - sx;
        const double dz = tz - sz;
        if (dx * dx + dz * dz > 165.0 * 165.0) return;

        const double along = dx * fwdX + dz * fwdZ;
        const double latFromSelf = dx * rgtX + dz * rgtZ;
        const double targetRelLat = curLane + latFromSelf;

        const double tFwdX = std::cos(tYaw);
        const double tFwdZ = -std::sin(tYaw);
        const bool sameHeading = (tFwdX * fwdX + tFwdZ * fwdZ) > 0.25;

        if (!sameHeading && targetLaneOffsetM < 0.0) {
            // Approaching oncoming traffic in opposite lane
            if (along > -10.0 && std::abs(latFromSelf) < 5.5) {
                const double c = std::max(0.0, along - halfSelfLen - tHalfLen);
                if (c < outOncomingClearM) outOncomingClearM = c;
            }
            return;
        }

        if (std::abs(targetRelLat - targetLaneOffsetM) < 1.95) {
            const double gap = std::abs(along) - halfSelfLen - tHalfLen;
            if (along >= 0.0) {
                if (gap < outFrontClearM) {
                    outFrontClearM = gap;
                    outFrontSpeedMps = tvx * fwdX + tvz * fwdZ;
                }
            } else {
                if (gap < outRearClearM) {
                    outRearClearM = gap;
                }
            }
        }
    };

    if (playerHazard.active) {
        considerTarget(playerHazard.x, playerHazard.y, playerHazard.z,
                       playerHazard.velX, playerHazard.velZ,
                       playerHazard.yawRad, playerHazard.halfLengthM);
    }
    for (int32_t j = 0; j < traffic.count; ++j) {
        if (j == selfIdx) continue;
        considerTarget(traffic.posX[j], traffic.posY[j], traffic.posZ[j],
                       traffic.velX[j], traffic.velZ[j],
                       traffic.yawRad[j], 0.5 * static_cast<double>(traffic.lengthM[j]));
    }
}

void TrafficOvertakeSolver::step(double dtSec,
                                 TrafficMassSoA& traffic,
                                 const ContinentalTerrainWorld& world,
                                 const IntersectionController& intersections,
                                 const PlayerHazardBox& playerHazard) {
    if (traffic.count == 0 || world.roadNetwork.segments.empty()) return;
    const double dt = std::clamp(dtSec, 0.001, 0.1);
    const auto& segs = world.roadNetwork.segments;
    const int32_t nSegs = static_cast<int32_t>(segs.size());

    // 10 Hz staggered pass (evaluate ~1/3 of pool per step when running at 30-60 Hz)
    staggerPhase_ = (staggerPhase_ + 1u) % 3u;

    for (int32_t i = 0; i < traffic.count; ++i) {
        if (traffic.crashed[i]) continue;
        const int32_t sIdx = std::clamp(traffic.segmentIdx[i], 0, nSegs - 1);
        const auto& seg = segs[sIdx];
        const float outerLane = traffic.outerRightLaneOffset(seg);
        const float passLane  = traffic.passingLeftLaneOffset(seg);
        const bool isInPassLane = (std::abs(traffic.targetLaneOffsetM[i] - passLane) < 0.8f) &&
                                  (std::abs(outerLane - passLane) > 1.0f);

        // Advance active pre-signal countdown even outside stagger slice so blinkers feel crisp
        if (traffic.signalPreWaitSec[i] > 0.0f) {
            traffic.signalPreWaitSec[i] -= static_cast<float>(dt);
            if (traffic.signalPreWaitSec[i] <= 0.0f) {
                traffic.signalPreWaitSec[i] = 0.0f;
                // Safety re-verify immediately before executing lane swing
                double fClr = 0.0, rClr = 0.0, fSpd = 0.0, oncClr = 0.0;
                scanLaneGaps(i, passLane, traffic, playerHazard, fClr, rClr, fSpd, oncClr);
                const bool oncomingSafe = (passLane >= 0.0f) || (oncClr > kOncomingClearMinM);
                if (fClr > kFrontClearMinM && rClr > kRearClearMinM && oncomingSafe) {
                    traffic.startLaneOffsetM[i] = traffic.laneOffsetM[i];
                    traffic.targetLaneOffsetM[i] = passLane;
                    traffic.laneChangeTimerSec[i] = 0.0f;
                    traffic.laneChangeDurationSec[i] = kLaneChangeDurationSec;
                    overtakesInitiated++;
                } else {
                    traffic.leftSignal[i] = 0;
                    overtakesAborted++;
                }
            }
            continue;
        }

        if ((static_cast<uint32_t>(i) % 3u) != staggerPhase_) continue;
        if (traffic.laneChangeDurationSec[i] > 0.01f) continue;

        // Only evaluate overtakes when vehicles are within meaningful sight or active highway corridors
        const double fwdX = std::cos(traffic.yawRad[i]);
        const double fwdZ = -std::sin(traffic.yawRad[i]);
        const IntersectionYieldResult iYield = intersections.evaluateVehicleApproach(
            traffic.posX[i], traffic.posY[i], traffic.posZ[i], fwdX, fwdZ, traffic.speedMps[i]);
        if (iYield.mustStop) {
            if (isInPassLane) {
                // Safe abort back to outer lane if approaching red light / crossing in 2-lane oncoming lane
                if (passLane < 0.0f) {
                    traffic.startLaneOffsetM[i] = traffic.laneOffsetM[i];
                    traffic.targetLaneOffsetM[i] = outerLane;
                    traffic.laneChangeTimerSec[i] = 0.0f;
                    traffic.laneChangeDurationSec[i] = kLaneChangeDurationSec;
                    traffic.rightSignal[i] = 1;
                    overtakesAborted++;
                }
            }
            continue;
        }

        if (isInPassLane) {
            // Check right outer lane behind/ahead to merge back right cleanly or abort if oncoming closes
            double rFrontClr = 0.0, rRearClr = 0.0, rFrontSpd = 0.0, unusedOnc = 0.0;
            scanLaneGaps(i, outerLane, traffic, playerHazard, rFrontClr, rRearClr, rFrontSpd, unusedOnc);

            double pFrontClr = 0.0, pRearClr = 0.0, pFrontSpd = 0.0, pOncClr = 0.0;
            scanLaneGaps(i, passLane, traffic, playerHazard, pFrontClr, pRearClr, pFrontSpd, pOncClr);

            const bool oncomingThreat = (passLane < 0.0f) && (pOncClr < 80.0);
            const bool completedPass = (rRearClr > 18.0 && rFrontClr > 22.0);
            if (completedPass || oncomingThreat) {
                traffic.startLaneOffsetM[i] = traffic.laneOffsetM[i];
                traffic.targetLaneOffsetM[i] = outerLane;
                traffic.laneChangeTimerSec[i] = 0.0f;
                traffic.laneChangeDurationSec[i] = kLaneChangeDurationSec;
                traffic.rightSignal[i] = 1;
                traffic.leftSignal[i] = 0;
                if (completedPass && !oncomingThreat) {
                    overtakesCompleted++;
                } else {
                    overtakesAborted++;
                }
            }
        } else {
            // Currently in right lane: check MOBIL incentive + safety gap to pull out left
            const bool incentiveMet =
                (traffic.slowBlockedSec[i] >= kMinBlockedTriggerSec) &&
                (traffic.speedMps[i] < traffic.desiredSpeedMps[i] * 0.78f) &&
                (std::abs(outerLane - passLane) > 1.0f);
            if (!incentiveMet) continue;

            // Only fast cars, vans, motorcycles, and faster unladen trucks initiate passes
            if (traffic.archetype[i] == TrafficArchetype::BUS) continue;
            if (seg.isTunnel || seg.tier == RoadTier::RURAL_DIRT) continue;

            double fClr = 0.0, rClr = 0.0, fSpd = 0.0, oncClr = 0.0;
            scanLaneGaps(i, passLane, traffic, playerHazard, fClr, rClr, fSpd, oncClr);

            const bool oncomingSafe = (passLane >= 0.0f) || (oncClr > kOncomingClearMinM);
            if (fClr > kFrontClearMinM && rClr > kRearClearMinM && oncomingSafe &&
                fSpd > traffic.speedMps[i] + 2.5) {
                traffic.leftSignal[i] = 1;
                traffic.rightSignal[i] = 0;
                traffic.signalPreWaitSec[i] = kPreSignalDelaySec;
            }
        }
    }
}

} // namespace gwts
