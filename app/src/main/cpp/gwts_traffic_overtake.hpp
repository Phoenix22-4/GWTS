#pragma once

#include "gwts_intersections.hpp"
#include "gwts_traffic_idm.hpp"
#include "gwts_traffic_mass.hpp"
#include <cstdint>

namespace gwts {

class TrafficOvertakeSolver {
public:
    static constexpr float kMinBlockedTriggerSec = 2.5f;
    static constexpr float kPreSignalDelaySec = 1.2f;
    static constexpr float kLaneChangeDurationSec = 1.8f;
    static constexpr double kFrontClearMinM = 28.0;
    static constexpr double kRearClearMinM = 22.0;
    static constexpr double kOncomingClearMinM = 115.0;

    int32_t overtakesInitiated = 0;
    int32_t overtakesCompleted = 0;
    int32_t overtakesAborted = 0;

    void step(double dtSec,
              TrafficMassSoA& traffic,
              const ContinentalTerrainWorld& world,
              const IntersectionController& intersections,
              const PlayerHazardBox& playerHazard);

private:
    uint32_t staggerPhase_ = 0;

    static void scanLaneGaps(int32_t selfIdx,
                             double targetLaneOffsetM,
                             const TrafficMassSoA& traffic,
                             const PlayerHazardBox& playerHazard,
                             double& outFrontClearM,
                             double& outRearClearM,
                             double& outFrontSpeedMps,
                             double& outOncomingClearM);
};

} // namespace gwts
