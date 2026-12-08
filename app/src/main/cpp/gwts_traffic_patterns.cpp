#include "gwts_traffic_patterns.hpp"
#include <algorithm>
#include <cmath>

namespace gwts {

TrafficEnvCurveOutput TrafficPatternsController::evaluate(double timeOfDayHours,
                                                          WeatherPreset preset,
                                                          float rainIntensity,
                                                          float snowIntensity,
                                                          float blackIceMask) {
    TrafficEnvCurveOutput out{};
    double h = std::fmod(timeOfDayHours, 24.0);
    if (h < 0.0) h += 24.0;

    // Morning commuter peak (07:30-09:30) and evening rush hour (16:30-18:30)
    const bool amRush = (h >= 7.5 && h <= 9.5);
    const bool pmRush = (h >= 16.5 && h <= 18.5);
    const bool rushShoulder = (h >= 6.8 && h < 7.5) || (h > 9.5 && h <= 10.2) ||
                              (h >= 15.8 && h < 16.5) || (h > 18.5 && h <= 19.3);
    // Deep-night continental freight window (01:00-04:30)
    const bool nightFreight = (h >= 1.0 && h <= 4.5);
    const bool lateNight = (h >= 22.5 || h < 5.5);

    if (amRush || pmRush) {
        out.densityMultiplier = 1.35f;
        out.truckShareMultiplier = 0.85f;
        out.rushHourPeak = true;
    } else if (rushShoulder) {
        out.densityMultiplier = 1.15f;
        out.truckShareMultiplier = 0.95f;
    } else if (nightFreight) {
        out.densityMultiplier = 0.44f;
        out.truckShareMultiplier = 1.75f;
        out.nightFreightPeak = true;
    } else if (lateNight) {
        out.densityMultiplier = 0.56f;
        out.truckShareMultiplier = 1.45f;
    } else {
        out.densityMultiplier = 1.00f;
        out.truckShareMultiplier = 1.00f;
    }

    // Weather speed & following-headway modulation
    out.speedMultiplier = 1.0f;
    out.headwaySec = 1.8f;

    if (preset == WeatherPreset::ALPINE_SNOW || snowIntensity > 0.20f || blackIceMask > 0.35f) {
        out.speedMultiplier = 0.60f;
        out.headwaySec = 2.8f;
    } else if (preset == WeatherPreset::DENSE_FOG) {
        out.speedMultiplier = 0.65f;
        out.headwaySec = 2.75f;
    } else if (preset == WeatherPreset::STORM || rainIntensity > 0.55f) {
        out.speedMultiplier = 0.80f;
        out.headwaySec = 2.6f;
    } else if (preset == WeatherPreset::RAIN || rainIntensity > 0.12f) {
        out.speedMultiplier = 0.85f;
        out.headwaySec = 2.25f;
    }

    const bool lowSunOrNight = (h < 6.5 || h > 19.2);
    const bool daytimeStorm = (rainIntensity > 0.12f || snowIntensity > 0.10f ||
                               preset == WeatherPreset::DENSE_FOG ||
                               preset == WeatherPreset::RAIN ||
                               preset == WeatherPreset::STORM ||
                               preset == WeatherPreset::ALPINE_SNOW);
    out.headlightsOn = lowSunOrNight || daytimeStorm;
    out.foglightsOn = (preset == WeatherPreset::DENSE_FOG) || (rainIntensity > 0.60f) || (snowIntensity > 0.40f);
    return out;
}

} // namespace gwts
