#include "gwts_traffic_watchdog.hpp"
#include <algorithm>
#include <cmath>

namespace gwts {

void TrafficWatchdogSystem::step(double dtSec,
                                 TrafficMassSoA& traffic,
                                 const ContinentalTerrainWorld& world,
                                 const IntersectionController& intersections,
                                 const PlayerHazardBox& playerHazard,
                                 double camX, double camZ) {
    if (traffic.count == 0) return;
    const double dt = std::clamp(dtSec, 0.001, 0.25);
    sweepAccumSec_ += dt;
    if (sweepAccumSec_ < kSweepIntervalSec) return;
    const float sweepDt = static_cast<float>(sweepAccumSec_);
    sweepAccumSec_ = 0.0;

    for (int32_t i = 0; i < traffic.count; ++i) {
        if (traffic.crashed[i]) continue;

        const double fwdX = std::cos(traffic.yawRad[i]);
        const double fwdZ = -std::sin(traffic.yawRad[i]);

        // Determine if vehicle is lawfully waiting at a red light, all-red box, or closed railway crossing
        const IntersectionYieldResult hold = intersections.evaluateVehicleApproach(
            traffic.posX[i], traffic.posY[i], traffic.posZ[i], fwdX, fwdZ, traffic.speedMps[i]);
        const bool lawfulRedHold = hold.mustStop &&
            (hold.reason == IntersectionHoldReason::RED_LIGHT ||
             hold.reason == IntersectionHoldReason::ALL_RED_CLEAR ||
             hold.reason == IntersectionHoldReason::RAIL_CROSSING);

        if (traffic.speedMps[i] < 0.65f && !lawfulRedHold) {
            traffic.stuckNonRedSec[i] += sweepDt;
        } else {
            traffic.stuckNonRedSec[i] = 0.0f;
            continue;
        }

        // Check if player is intentionally blocking junction in front of this vehicle
        if (playerHazard.active && traffic.stuckNonRedSec[i] >= 6.0f) {
            const double dP = std::hypot(playerHazard.x - traffic.posX[i], playerHazard.z - traffic.posZ[i]);
            if (dP < 24.0) {
                playerBlockHornCount++;
                // Attempt gentle lane shift / reroute around player if road allows
                if (traffic.stuckNonRedSec[i] >= 9.0f) {
                    const int32_t sIdx = std::clamp(traffic.segmentIdx[i], 0,
                        static_cast<int32_t>(world.roadNetwork.segments.size()) - 1);
                    const auto& seg = world.roadNetwork.segments[sIdx];
                    const float passOff = traffic.passingLeftLaneOffset(seg);
                    if (std::abs(passOff - traffic.laneOffsetM[i]) > 1.0f && traffic.laneChangeDurationSec[i] <= 0.01f) {
                        traffic.startLaneOffsetM[i] = traffic.laneOffsetM[i];
                        traffic.targetLaneOffsetM[i] = passOff;
                        traffic.laneChangeTimerSec[i] = 0.0f;
                        traffic.laneChangeDurationSec[i] = 1.6f;
                        traffic.leftSignal[i] = 1;
                        traffic.stuckNonRedSec[i] = 0.0f;
                        deadlocksResolved++;
                        continue;
                    }
                }
            }
        }

        // Graceful off-camera recycle after 25s stuck outside red-signal zones
        if (traffic.stuckNonRedSec[i] >= kOffCameraRecycleSec &&
            traffic.offCameraSec[i] >= kOffCameraRecycleSec * 0.7f) {
            traffic.recycleVehicleToClearSegment(i, world, camX, camZ);
            offCameraRecycles++;
            deadlocksResolved++;
            continue;
        }

        // Resolve mutual roundabout / merge standoffs deterministically by vehicleId tie-break
        if (traffic.stuckNonRedSec[i] >= kStandoffResolveSec) {
            for (int32_t j = i + 1; j < traffic.count; ++j) {
                if (traffic.crashed[j] || traffic.stuckNonRedSec[j] < kStandoffResolveSec) continue;
                const double d = std::hypot(traffic.posX[i] - traffic.posX[j], traffic.posZ[i] - traffic.posZ[j]);
                if (d < 22.0) {
                    // Deterministic priority: lower vehicleId yields briefly while higher vehicleId boosts clear
                    const int32_t yieldIdx = (traffic.vehicleId[i] < traffic.vehicleId[j]) ? i : j;
                    const int32_t boostIdx = (yieldIdx == i) ? j : i;
                    traffic.priorityYieldTimerSec[yieldIdx] = 2.8f;
                    traffic.priorityBoostTimerSec[boostIdx] = 3.2f;
                    traffic.speedMps[boostIdx] = std::max(traffic.speedMps[boostIdx], 5.5f);
                    traffic.stuckNonRedSec[boostIdx] = 0.0f;
                    traffic.stuckNonRedSec[yieldIdx] = 0.0f;
                    deadlocksResolved++;
                    break;
                }
            }
        }
    }
}

} // namespace gwts
