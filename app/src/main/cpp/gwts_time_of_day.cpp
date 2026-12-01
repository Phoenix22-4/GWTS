#include "gwts_time_of_day.hpp"
#include "gwts_math.hpp"
#include <algorithm>
#include <cmath>

namespace gwts {

WorldClock::WorldClock() {
    reset(10.2);
}

void WorldClock::reset(double startHours) {
    setTimeOfDayHours(startHours);
    cumulativeSimSeconds_ = simSeconds_;
}

void WorldClock::tick(double realDtSec) {
    if (realDtSec <= 0.0) return;
    const double delta = realDtSec * timeScale_;
    simSeconds_ += delta;
    cumulativeSimSeconds_ += delta;
    if (simSeconds_ >= kSecondsPerDay) {
        const double days = std::floor(simSeconds_ / kSecondsPerDay);
        dayIndex_ += static_cast<int32_t>(days);
        simSeconds_ -= days * kSecondsPerDay;
    }
    updateEphemeris();
}

void WorldClock::setTimeOfDayHours(double hours) {
    double wrapped = std::fmod(hours, 24.0);
    if (wrapped < 0.0) wrapped += 24.0;
    simSeconds_ = wrapped * 3600.0;
    cumulativeSimSeconds_ = static_cast<double>(dayIndex_) * kSecondsPerDay + simSeconds_;
    updateEphemeris();
}

void WorldClock::advanceHours(double deltaHours) {
    tick((deltaHours * 3600.0) / std::max(1e-6, timeScale_));
}

double WorldClock::timeOfDayHours() const {
    return simSeconds_ / 3600.0;
}

void WorldClock::kelvinToRgb(float kelvin, float outRgb[3]) {
    const float k = std::clamp(kelvin, 1800.0f, 10000.0f) / 100.0f;
    float r, g, b;
    if (k <= 66.0f) {
        r = 255.0f;
        g = 99.4708025861f * std::log(k) - 161.1195681661f;
        if (k <= 19.0f) b = 0.0f;
        else b = 138.5177312231f * std::log(k - 10.0f) - 305.0447927307f;
    } else {
        r = 329.698727446f * std::pow(k - 60.0f, -0.1332047592f);
        g = 288.1221695283f * std::pow(k - 60.0f, -0.0755148492f);
        b = 255.0f;
    }
    outRgb[0] = std::clamp(r / 255.0f, 0.0f, 1.0f);
    outRgb[1] = std::clamp(g / 255.0f, 0.0f, 1.0f);
    outRgb[2] = std::clamp(b / 255.0f, 0.0f, 1.0f);
}

void WorldClock::updateEphemeris() {
    const double hours = timeOfDayHours();
    state_.timeOfDayHours = hours;
    state_.solarTimeScale = timeScale_;

    // European summer/spring solstice blend at lat = 49.5 N, declination = +16.5 deg
    const double latRad = kDefaultLatitudeDeg * (kPi / 180.0);
    const double declRad = 16.5 * (kPi / 180.0);
    const double hourAngleRad = (hours - 12.0) * 15.0 * (kPi / 180.0);

    const double sinElev = std::sin(latRad) * std::sin(declRad) +
                           std::cos(latRad) * std::cos(declRad) * std::cos(hourAngleRad);
    const double clampedSinElev = std::clamp(sinElev, -1.0, 1.0);
    const double elevRad = std::asin(clampedSinElev);
    const double cosElev = std::max(1e-4, std::cos(elevRad));

    // Azimuth clockwise from North (+Z is South in our world; -Z is North)
    const double cosAz = std::clamp(
        (std::sin(declRad) - std::sin(latRad) * clampedSinElev) / (std::cos(latRad) * cosElev),
        -1.0, 1.0
    );
    double azRad = std::acos(cosAz);
    if (hourAngleRad > 0.0) azRad = 2.0 * kPi - azRad;

    // World basis: North = -Z, East = +X, Up = +Y
    const float sx = static_cast<float>(cosElev * std::sin(azRad));
    const float sy = static_cast<float>(clampedSinElev);
    const float sz = static_cast<float>(-cosElev * std::cos(azRad));
    const float slen = std::max(1e-5f, std::sqrt(sx * sx + sy * sy + sz * sz));
    state_.sunDir[0] = sx / slen;
    state_.sunDir[1] = sy / slen;
    state_.sunDir[2] = sz / slen;

    // Moon follows tilted anti-solar orbital path
    float mx = -state_.sunDir[0] * 0.94f + 0.18f;
    float my = -state_.sunDir[1] + 0.22f;
    float mz = -state_.sunDir[2] * 0.94f - 0.12f;
    const float mlen = std::max(1e-5f, std::sqrt(mx * mx + my * my + mz * mz));
    state_.moonDir[0] = mx / mlen;
    state_.moonDir[1] = my / mlen;
    state_.moonDir[2] = mz / mlen;

    state_.sunElevDeg = static_cast<float>(elevRad * (180.0 / kPi));
    state_.sunAzimuthDeg = static_cast<float>(azRad * (180.0 / kPi));

    // Solar color temperature [2200K .. 6500K] from elevation
    const float dayT = std::clamp((state_.sunElevDeg + 2.0f) / 38.0f, 0.0f, 1.0f);
    state_.kelvinTemp = 2200.0f + (6500.0f - 2200.0f) * std::pow(dayT, 0.72f);
    kelvinToRgb(state_.kelvinTemp, state_.sunColor);

    const float sunAboveHorizon = std::clamp((state_.sunElevDeg + 3.0f) / 14.0f, 0.0f, 1.0f);
    state_.sunIntensity = sunAboveHorizon * (0.55f + 0.90f * std::clamp(state_.sunElevDeg / 45.0f, 0.0f, 1.0f));

    const float moonUp = std::clamp((state_.moonDir[1] + 0.05f) * 3.5f, 0.0f, 1.0f);
    const float nightFactor = 1.0f - std::clamp((state_.sunElevDeg + 6.0f) / 12.0f, 0.0f, 1.0f);
    state_.moonIntensity = 0.02f + 0.14f * moonUp * nightFactor;
    state_.starVisibility = nightFactor * std::clamp((-state_.sunElevDeg - 2.0f) / 12.0f, 0.0f, 1.0f);
    state_.moonPhase = 0.5f + 0.5f * std::sin(static_cast<float>(dayIndex_) * 0.42f + 0.8f);

    // Ambient sky fill transitions cleanly from sunlit sky to deep moonlit night
    state_.ambientColor[0] = 0.035f + dayT * 0.22f;
    state_.ambientColor[1] = 0.050f + dayT * 0.30f;
    state_.ambientColor[2] = 0.095f + dayT * 0.44f;

    state_.streetlightsOn = (state_.sunElevDeg < 6.0f);
    state_.headlightsRecommended = (state_.sunElevDeg < 8.5f);
}

} // namespace gwts
