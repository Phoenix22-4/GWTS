#pragma once

#include "gwts_suspension.hpp"
#include <cstdint>

namespace gwts {

struct BrakeSystemState {
    float airPressureBar = 9.2f;       // 0..10 bar reservoir
    bool lowAirWarning = false;        // < 5.5 bar
    bool lowAirEmergencyLock = false;  // < 4.5 bar spring brakes engaged
    bool absActive = false;
    int32_t retarderStage = 0;         // 0..3 stages
    bool parkingBrake = false;
    double maxServiceTorqueNm = 18500.0;
    double maxParkingTorqueNm = 26000.0;
    double appliedBrakeForceTotalN = 0.0;
};

class BrakingSystem {
public:
    static void setRetarderStage(BrakeSystemState& state, int32_t stage);

    // Updates air-brake reservoir, applies ABS-modulated service brakes, retarder downhill drag,
    // and parking brake locks STRICTLY opposing current wheel rotation down to omega = 0.
    // GUARANTEE: Pressing service brake NEVER initiates negative/reverse wheel torque!
    static double computeWheelOpposingTorqueNm(BrakeSystemState& state,
                                               const WheelSpec& spec,
                                               WheelState& wState,
                                               double serviceBrake01,
                                               double vehicleSpeedMps,
                                               bool engineRunning,
                                               double dtSec,
                                               bool isPrimaryReservoirTick = false);
};

} // namespace gwts
