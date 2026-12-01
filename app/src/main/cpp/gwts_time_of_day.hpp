#pragma once

#include <cstdint>

namespace gwts {

struct EphemerisState {
    double timeOfDayHours = 10.2;
    double solarTimeScale = 24.0; // 1 real hour (3600s) = 24 in-game hours (86400s) -> 150s/hr

    float sunDir[3] = {0.56f, 0.64f, 0.52f};
    float moonDir[3] = {-0.56f, -0.64f, -0.52f};
    float sunElevDeg = 40.0f;
    float sunAzimuthDeg = 140.0f;

    float sunColor[3] = {1.00f, 0.96f, 0.88f};
    float sunIntensity = 1.35f;
    float moonColor[3] = {0.32f, 0.44f, 0.68f};
    float moonIntensity = 0.08f;
    float ambientColor[3] = {0.26f, 0.36f, 0.52f};

    float kelvinTemp = 5800.0f;
    float starVisibility = 0.0f;
    float moonPhase = 0.72f;
    bool streetlightsOn = false;
    bool headlightsRecommended = false;
};

class WorldClock {
public:
    static constexpr double kDefaultLatitudeDeg = 49.5; // Central Europe
    static constexpr double kSecondsPerDay = 86400.0;
    static constexpr double kDefaultTimeScale = 24.0;   // 150 real seconds = 1 in-game hour

    WorldClock();

    void reset(double startHours = 10.2);
    void tick(double realDtSec);
    void setTimeOfDayHours(double hours);
    void advanceHours(double deltaHours);
    void setTimeScale(double scale) { timeScale_ = scale > 0.0 ? scale : 0.0; }

    double timeOfDayHours() const;
    double elapsedSimSeconds() const { return cumulativeSimSeconds_; }
    double timeScale() const { return timeScale_; }

    const EphemerisState& state() const { return state_; }
    static void kelvinToRgb(float kelvin, float outRgb[3]);

private:
    double simSeconds_ = 10.2 * 3600.0;
    double cumulativeSimSeconds_ = 10.2 * 3600.0;
    double timeScale_ = kDefaultTimeScale;
    int32_t dayIndex_ = 0;
    EphemerisState state_{};

    void updateEphemeris();
};

} // namespace gwts
