#include "gwts_class_bus.hpp"
#include <algorithm>
#include <cmath>

namespace gwts {

void CityBusController::toggleKneel(double speedMps) {
    if (std::abs(speedMps) < 0.6) {
        kneelEngaged = !kneelEngaged;
    } else {
        kneelEngaged = false;
    }
}

void CityBusController::stepBusSystems(double requestedThrottle01,
                                       double speedMps,
                                       bool atBusStop,
                                       VehicleDoorAnimator& doors,
                                       VehicleSuspensionSystem& suspension,
                                       double& outAllowedThrottle01,
                                       double dtSec) {
    const double dt = std::max(0.0, dtSec);
    const double absSpd = std::abs(speedMps);

    const bool anyPassDoorOpen = doors.isDoorOpen("door_pass_front", 0.04) ||
                                 doors.isDoorOpen("door_pass_mid", 0.04);

    if (absSpd >= 1.5) {
        kneelEngaged = false;
    }

    // Stop-Brake interlock: never allow throttle when pneumatic passenger doors are open
    stopBrakeEngaged = anyPassDoorOpen;
    if (anyPassDoorOpen) {
        outAllowedThrottle01 = 0.0;
        doorInterlockBuzzer = (requestedThrottle01 > 0.08);
    } else {
        outAllowedThrottle01 = std::clamp(requestedThrottle01, 0.0, 1.0);
        doorInterlockBuzzer = false;
    }

    // Apply 85 mm right-side (localZ > 0) suspension kneeling smoothly
    for (auto& sp : suspension.specs) {
        if (!baseRestCaptured && sp.localZ > 0.0) {
            baseRightSpringRestM = sp.restLengthM;
            baseRestCaptured = true;
        }
        if (sp.localZ > 0.0 && baseRestCaptured) {
            const double targetRest = kneelEngaged
                ? std::max(0.14, baseRightSpringRestM - kKneelDropM)
                : baseRightSpringRestM;
            sp.restLengthM += (targetRest - sp.restLengthM) * std::min(1.0, dt * 4.5);
        }
    }

    // Board waiting bus-stop pedestrians smoothly when docked with doors open
    if (atBusStop && anyPassDoorOpen && absSpd < 0.4 && waitingAtStopCount > 0 && seatedPassengerCount < kMaxSeatCapacity) {
        passengerBoardTimerSec += dt;
        if (passengerBoardTimerSec >= 0.65) {
            passengerBoardTimerSec = 0.0;
            waitingAtStopCount--;
            seatedPassengerCount++;
        }
    }
}

} // namespace gwts
