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
            outThrottle01 = std::pow(tIn, 1.45) * 0.80;
            outProf.upshiftRpm = 2450.0;
            outProf.downshiftRpm = 1250.0;
            break;
        case CarDriveMode::NORMAL:
            outThrottle01 = tIn;
            outProf.upshiftRpm = 3400.0;
            outProf.downshiftRpm = 1650.0;
            break;
        case CarDriveMode::SPORT:
            outThrottle01 = std::pow(tIn, 0.72);
            outProf.upshiftRpm = 5600.0;
            outProf.downshiftRpm = 2400.0;
            break;
    }

    // Speed-sensitive urban vs motorway steering attenuation
    const double speedKmh = std::abs(speedMps) * 3.6;
    const double speedGain = std::clamp(1.0 - (speedKmh / 190.0), 0.32, 1.0);
    outSteer01 = std::clamp(rawSteerMinus1To1, -1.0, 1.0) * speedGain;

    // Electronic Stability Control (ESC) dampens snap oversteer / excessive lateral slip
    escIntervening = false;
    outEscYawDampingNm = 0.0;
    if (escEnabled && std::abs(speedMps) > 4.0) {
        const double slipMag = std::abs(latSlipMps);
        if (slipMag > 2.4 || std::abs(yawRateRadS) > 1.05) {
            escIntervening = true;
            outEscYawDampingNm = -yawRateRadS * 4200.0;
        }
    }
}

} // namespace gwts
