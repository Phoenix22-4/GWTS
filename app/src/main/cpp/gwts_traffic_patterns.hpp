#pragma once

#include "gwts_atmosphere.hpp"
#include <cstdint>

namespace gwts {

struct TrafficEnvCurveOutput {
    float densityMultiplier = 1.0f;     // 0.42 midnight .. 1.35 rush hour
    float truckShareMultiplier = 1.0f;  // >1.0 night freight corridors
    float speedMultiplier = 1.0f;       // 1.0 clear, 0.85 rain, 0.65 fog, 0.60 snow/ice
    float headwaySec = 1.8f;            // 1.8s dry .. 2.8s adverse weather
    bool headlightsOn = false;
    bool foglightsOn = false;
    bool rushHourPeak = false;
    bool nightFreightPeak = false;
};

class TrafficPatternsController {
public:
    static TrafficEnvCurveOutput evaluate(double timeOfDayHours,
                                          WeatherPreset preset,
                                          float rainIntensity,
                                          float snowIntensity,
                                          float blackIceMask);
};

} // namespace gwts
