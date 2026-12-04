#pragma once

#include "gwts_braking.hpp"
#include "gwts_door_animator.hpp"
#include "gwts_powertrain.hpp"
#include "gwts_trailer_coupling.hpp"
#include <cstdint>

namespace gwts {

enum class TruckIgnitionStage : int32_t {
    OFF = 0,
    ACCESSORY_ON = 1,
    CRANKING = 2,
    RUNNING = 3
};

struct TruckDashboardNeedles {
    float rpmNeedleDeg = 0.0f;         // 0..2200 RPM -> 0..240 deg
    float speedNeedleDeg = 0.0f;       // 0..120 km/h -> 0..250 deg
    float turboBarNeedleDeg = 0.0f;    // 0..2.8 bar -> 0..180 deg
    float airPressureNeedleDeg = 0.0f; // 0..10 bar -> 0..220 deg
    float coolantTempNeedleDeg = 0.0f; // 40..110 C -> 0..180 deg
    float fuelLevel01 = 0.92f;
    float steeringWheelDeg = 0.0f;     // -450..+450 deg (900 deg lock-to-lock)
};

class ScaniaTruckController {
public:
    static constexpr double kStarterCrankSec = 0.90;
    static constexpr double kMinCruiseSpeedKmh = 30.0;
    static constexpr double kMaxCruiseSpeedKmh = 90.0;

    TruckIgnitionStage ignitionStage = TruckIgnitionStage::RUNNING;
    double crankTimerSec = 0.0;
    bool starterSwitchHeld = false;

    // Cab auxiliary switches
    bool leftBlinker = false;
    bool rightBlinker = false;
    bool hazardLights = false;
    bool highBeam = false;
    bool lowBeam = true;
    bool roofBeacons = false;
    bool hornActive = false;
    bool airHornActive = false;
    bool liftAxleUp = false;
    bool diffLockEngaged = false;

    // Cruise Control
    bool cruiseActive = false;
    double cruiseSetKmh = 0.0;
    double cruiseLastSavedKmh = 80.0;

    double coolantTempC = 82.0;
    float fuelLevel01 = 0.92f;
    TruckDashboardNeedles needles{};

    void setColdStart();
    void toggleIgnitionKey();
    void setStarterCrankHeld(bool held);
    void pressCruiseSetOrPlus(double currentSpeedKmh);
    void pressCruiseMinus();
    void pressCruiseResume(double currentSpeedKmh);
    void toggleLiftAxle(bool hasHeavyCargo);
    void toggleDiffLock() { diffLockEngaged = !diffLockEngaged; }

    // Evaluates ignition crank, air pressure build requirement, cruise control throttle & brake/retarder disengage,
    // and fills 900-deg wheel + Scania S730 V8 needle cluster telemetry.
    double stepSystems(double throttleInput01,
                       double brakeInput01,
                       double steerInputMinus1To1,
                       double speedMps,
                       PowertrainState& powertrain,
                       BrakeSystemState& brakes,
                       const FifthWheelState& fifthWheel,
                       double dtSec);
};

} // namespace gwts
