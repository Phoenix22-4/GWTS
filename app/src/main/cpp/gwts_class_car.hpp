#pragma once

#include "gwts_door_animator.hpp"
#include "gwts_powertrain.hpp"
#include <cstdint>

namespace gwts {

enum class CarDriveMode : int32_t {
    ECO = 0,
    NORMAL = 1,
    SPORT = 2
};

class ExecutiveCarController {
public:
    CarDriveMode driveMode = CarDriveMode::NORMAL;
    bool escEnabled = true;
    bool escIntervening = false;
    bool engineBayExposed = false;
    int32_t trunkCargoSlotsUsed = 0;
    static constexpr int32_t kMaxTrunkSlots = 4;

    void cycleDriveMode();
    void setDriveMode(CarDriveMode mode) { driveMode = mode; }

    void toggleHood(VehicleDoorAnimator& doors) { doors.toggleDoor("hood"); }
    void toggleTrunk(VehicleDoorAnimator& doors) { doors.toggleDoor("trunk"); }

    // Evaluates Eco/Normal/Sport throttle + shift profile, speed-sensitive steering curve,
    // and ESC yaw stabilization torque
    void evaluateDrivingAssist(double rawThrottle01,
                               double rawSteerMinus1To1,
                               double speedMps,
                               double yawRateRadS,
                               double latSlipMps,
                               const VehicleDoorAnimator& doors,
                               PowertrainProfile& outProf,
                               double& outThrottle01,
                               double& outSteer01,
                               double& outEscYawDampingNm);
};

} // namespace gwts
