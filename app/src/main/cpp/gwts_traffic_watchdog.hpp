#pragma once

#include "gwts_intersections.hpp"
#include "gwts_traffic_idm.hpp"
#include "gwts_traffic_mass.hpp"
#include <cstdint>

namespace gwts {

class TrafficWatchdogSystem {
public:
    static constexpr double kSweepIntervalSec = 1.0; // 1 Hz staggered watchdog sweep
    static constexpr float kStandoffResolveSec = 6.0f;
    static constexpr float kOffCameraRecycleSec = 25.0f;

    int32_t deadlocksResolved = 0;
    int32_t playerBlockHornCount = 0;
    int32_t offCameraRecycles = 0;

    void step(double dtSec,
              TrafficMassSoA& traffic,
              const ContinentalTerrainWorld& world,
              const IntersectionController& intersections,
              const PlayerHazardBox& playerHazard,
              double camX, double camZ);

private:
    double sweepAccumSec_ = 0.0;
};

} // namespace gwts
