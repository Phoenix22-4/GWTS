#pragma once

#include "gwts_door_animator.hpp"
#include "gwts_suspension.hpp"
#include <cstdint>
#include <string>

namespace gwts {

class CityBusController {
public:
    static constexpr double kKneelDropM = 0.085; // 85 mm curb-side suspension kneel
    static constexpr int32_t kMaxSeatCapacity = 42;

    bool kneelEngaged = false;
    bool stopBrakeEngaged = false;
    bool doorInterlockBuzzer = false;
    int32_t seatedPassengerCount = 6;
    int32_t waitingAtStopCount = 0;
    std::string destinationLedSign = "101 METRO CENTRAL -> AIRPORT";

    double passengerBoardTimerSec = 0.0;
    double baseRightSpringRestM = 0.32;
    bool baseRestCaptured = false;

    void toggleFrontDoor(VehicleDoorAnimator& doors) { doors.toggleDoor("door_pass_front"); }
    void toggleMidDoor(VehicleDoorAnimator& doors) { doors.toggleDoor("door_pass_mid"); }
    void toggleKneel(double speedMps);

    // Enforces door-open Stop Brake interlock (prevents Drive throttle while pneumatic doors are open),
    // applies 85 mm right-side suspension kneeling, and boards waiting bus-stop passengers when doors open.
    void stepBusSystems(double requestedThrottle01,
                        double speedMps,
                        bool atBusStop,
                        VehicleDoorAnimator& doors,
                        VehicleSuspensionSystem& suspension,
                        double& outAllowedThrottle01,
                        double dtSec);
};

} // namespace gwts
