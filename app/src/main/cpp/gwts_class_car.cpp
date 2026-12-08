#include "gwts_class_car.hpp"
#include <algorithm>
#include <cmath>

namespace gwts {

void ExecutiveCarController::cycleDriveMode() {
    driveMode = static_cast<CarDriveMode>((static_cast<int>(driveMode) + 1) % 3);
}

void ExecutiveCarController::evaluateDrivingAssist(double rawThrottle01,
                                                   double rawSteerMinus1To1,
                                                   double speedMps,
                                                   double yawRateRadS,
                                                   double latSlipMps,
                                                   const VehicleDoorAnimator& doors,
                                                   PowertrainProfile& outProf,
                                                   double& outThrottle01,
                                                   double& outSteer01,
                                                   double& outEscYawDampingNm) {
    outProf = PowertrainSystem::getProfile(PowertrainClass::SEDAN_TURBO_260HP);
    engineBayExposed = doors.isDoorOpen("hood", 0.35);

    const double tIn = std::clamp(rawThrottle01, 0.0, 1.0);
    switch (driveMode) {
        case CarDriveMode::ECO:
            outThrottle01 = std::pow(tIn, 1.35) * 0.84;
            outProf.upshiftRpm = 3050.0;
            outProf.downshiftRpm = 1350.0;
            break;
        case CarDriveMode::NORMAL:
            outThrottle01 = tIn;
            outProf.upshiftRpm = 4250.0;
            outProf.downshiftRpm = 1750.0;
            break;
        case CarDriveMode::SPORT:
            outThrottle01 = std::pow(tIn, 0.72);
            outProf.upshiftRpm = 5850.0;
            outProf.downshiftRpm = 2500.0;
            break;
    }

    // Responsive full-lock steering in city; gentle highway stabilization above 14 m/s without choking fast corners
    const double speedFactor = std::clamp(1.0 - std::max(0.0, std::abs(speedMps) - 14.0) * 0.005, 0.80, 1.0);
    outSteer01 = std::clamp(rawSteerMinus1To1, -1.0, 1.0) * speedFactor;

    // Electronic Stability Control (ESC) dampens snap oversteer / excessive lateral slip
    escIntervening = false;
    outEscYawDampingNm = 0.0;
    if (escEnabled && std::abs(speedMps) > 4.0) {
        const double slipMag = std::abs(latSlipMps);
        if (slipMag > 2.4 || std::abs(yawRateRadS) > 0.94) {
            escIntervening = true;
            outEscYawDampingNm = -yawRateRadS * 3600.0;
        }
    }
}

} // namespace gwts
