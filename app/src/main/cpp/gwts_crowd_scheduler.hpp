#pragma once

#include "gwts_pedestrian_mass.hpp"
#include "gwts_weather.hpp"
#include <cstdint>

namespace gwts {

struct CrowdScheduleSnapshot {
    float densityMultiplier = 0.7f;
    float walkSpeedMultiplier = 1.0f;
    bool openUmbrellas = false;
    int32_t busStopWaitingCount = 0;
};

class GwtsCrowdScheduler {
public:
    static constexpr double kMinSpawnRadiusM = 95.0;

    int32_t busStopQueueCount = 6;

    // 24-hour density curve: 03:00 -> 0.12, 08:30 -> 0.95, 13:00 -> 1.00, 22:00 -> 0.35
    static float targetDensityForHour(double hourOfDay);

    static bool isSpawnRadiusSafe(double candidateX, double candidateZ, double camX, double camZ);

    CrowdScheduleSnapshot evaluate(double hourOfDay,
                                   float rainIntensity,
                                   float snowIntensity,
                                   bool busAtStopWithDoorOpen,
                                   double dtSec);
};

} // namespace gwts
