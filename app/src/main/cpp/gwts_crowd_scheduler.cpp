#include "gwts_crowd_scheduler.hpp"
#include <algorithm>
#include <cmath>

namespace gwts {

float GwtsCrowdScheduler::targetDensityForHour(double hourOfDay) {
    double h = std::fmod(hourOfDay, 24.0);
    if (h < 0.0) h += 24.0;

    struct KeyPt { double h; float d; };
    static constexpr KeyPt kCurve[8] = {
        { 0.0, 0.22f},
        { 3.0, 0.12f},
        { 6.5, 0.48f},
        { 8.5, 0.95f},
        {13.0, 1.00f},
        {18.0, 0.88f},
        {22.0, 0.35f},
        {24.0, 0.22f}
    };

    for (int i = 0; i < 7; ++i) {
        if (h >= kCurve[i].h && h <= kCurve[i + 1].h) {
            const float u = static_cast<float>((h - kCurve[i].h) / (kCurve[i + 1].h - kCurve[i].h));
            const float smoothU = u * u * (3.0f - 2.0f * u);
            return kCurve[i].d + (kCurve[i + 1].d - kCurve[i].d) * smoothU;
        }
    }
    return 0.50f;
}

bool GwtsCrowdScheduler::isSpawnRadiusSafe(double candidateX, double candidateZ, double camX, double camZ) {
    return std::hypot(candidateX - camX, candidateZ - camZ) > kMinSpawnRadiusM;
}

CrowdScheduleSnapshot GwtsCrowdScheduler::evaluate(double hourOfDay,
                                                   float rainIntensity,
                                                   float snowIntensity,
                                                   bool busAtStopWithDoorOpen,
                                                   double dtSec) {
    CrowdScheduleSnapshot s{};
    s.densityMultiplier = targetDensityForHour(hourOfDay);
    const bool wetWeather = (rainIntensity > 0.12f || snowIntensity > 0.12f);
    s.openUmbrellas = wetWeather;
    s.walkSpeedMultiplier = wetWeather ? 1.35f : 1.0f;

    if (busAtStopWithDoorOpen && busStopQueueCount > 0 && dtSec > 0.0) {
        if (std::fmod(hourOfDay * 3600.0, 1.0) < dtSec * 1.5) {
            busStopQueueCount = std::max(0, busStopQueueCount - 1);
        }
    } else if (!busAtStopWithDoorOpen && busStopQueueCount < 8 && s.densityMultiplier > 0.5f) {
        if (std::fmod(hourOfDay * 3600.0, 8.0) < dtSec) {
            busStopQueueCount++;
        }
    }
    s.busStopWaitingCount = busStopQueueCount;
    return s;
}

} // namespace gwts
