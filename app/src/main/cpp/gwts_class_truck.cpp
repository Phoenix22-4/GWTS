#include "gwts_class_truck.hpp"
#include <algorithm>
#include <cmath>

namespace gwts {

void ScaniaTruckController::setColdStart() {
    ignitionStage = TruckIgnitionStage::OFF;
    crankTimerSec = 0.0;
    starterSwitchHeld = false;
    cruiseActive = false;
    coolantTempC = 22.0;
}

void ScaniaTruckController::toggleIgnitionKey() {
    if (ignitionStage == TruckIgnitionStage::OFF) {
        ignitionStage = TruckIgnitionStage::ACCESSORY_ON;
    } else if (ignitionStage == TruckIgnitionStage::RUNNING || ignitionStage == TruckIgnitionStage::ACCESSORY_ON) {
        ignitionStage = TruckIgnitionStage::OFF;
        cruiseActive = false;
        crankTimerSec = 0.0;
    }
}

void ScaniaTruckController::setStarterCrankHeld(bool held) {
    starterSwitchHeld = held;
    if (held && ignitionStage == TruckIgnitionStage::ACCESSORY_ON) {
        ignitionStage = TruckIgnitionStage::CRANKING;
    }
}

void ScaniaTruckController::pressCruiseSetOrPlus(double currentSpeedKmh) {
    if (ignitionStage != TruckIgnitionStage::RUNNING) return;
    if (!cruiseActive) {
        if (currentSpeedKmh >= kMinCruiseSpeedKmh) {
            cruiseActive = true;
            cruiseSetKmh = std::clamp(currentSpeedKmh, kMinCruiseSpeedKmh, kMaxCruiseSpeedKmh);
            cruiseLastSavedKmh = cruiseSetKmh;
        }
    } else {
        cruiseSetKmh = std::min(kMaxCruiseSpeedKmh, cruiseSetKmh + 5.0);
        cruiseLastSavedKmh = cruiseSetKmh;
    }
}

void ScaniaTruckController::pressCruiseMinus() {
    if (cruiseActive) {
        cruiseSetKmh = std::max(kMinCruiseSpeedKmh, cruiseSetKmh - 5.0);
        cruiseLastSavedKmh = cruiseSetKmh;
    }
}

void ScaniaTruckController::pressCruiseResume(double currentSpeedKmh) {
    if (ignitionStage == TruckIgnitionStage::RUNNING && currentSpeedKmh >= 20.0 && cruiseLastSavedKmh >= kMinCruiseSpeedKmh) {
        cruiseActive = true;
        cruiseSetKmh = cruiseLastSavedKmh;
    }
}

void ScaniaTruckController::toggleLiftAxle(bool hasHeavyCargo) {
    if (!hasHeavyCargo) {
        liftAxleUp = !liftAxleUp;
    } else {
        liftAxleUp = false; // Heavy load automatically keeps tag axle planted
    }
}

double ScaniaTruckController::stepSystems(double throttleInput01,
                                          double brakeInput01,
                                          double steerInputMinus1To1,
                                          double speedMps,
                                          PowertrainState& powertrain,
                                          BrakeSystemState& brakes,
                                          const FifthWheelState& fifthWheel,
                                          double dtSec) {
    const double dt = std::max(0.0, dtSec);
    const double speedKmh = std::abs(speedMps) * 3.6;

    // 1. Starter Crank (0.9 s -> RUNNING)
    if (ignitionStage == TruckIgnitionStage::CRANKING) {
        if (starterSwitchHeld) {
            crankTimerSec += dt;
            powertrain.engineRpm = 240.0 + 140.0 * std::sin(crankTimerSec * 22.0);
            if (crankTimerSec >= kStarterCrankSec) {
                ignitionStage = TruckIgnitionStage::RUNNING;
                powertrain.engineRpm = 650.0;
                crankTimerSec = 0.0;
            }
        } else {
            ignitionStage = TruckIgnitionStage::ACCESSORY_ON;
            crankTimerSec = 0.0;
            powertrain.engineRpm = 0.0;
        }
    } else if (ignitionStage == TruckIgnitionStage::OFF || ignitionStage == TruckIgnitionStage::ACCESSORY_ON) {
        powertrain.engineRpm = 0.0;
        cruiseActive = false;
    }

    // 2. Cruise Control disengages immediately on Brake tap, Retarder engagement, or Parking Brake
    if (brakeInput01 > 0.05 || brakes.retarderStage > 0 || brakes.parkingBrake) {
        cruiseActive = false;
    }

    double effThrottle = std::clamp(throttleInput01, 0.0, 1.0);
    if (ignitionStage != TruckIgnitionStage::RUNNING) {
        effThrottle = 0.0;
    } else if (cruiseActive) {
        const double errKmh = cruiseSetKmh - speedKmh;
        const double ccThrottle = std::clamp(errKmh * 0.14 + 0.25, 0.0, 1.0);
        effThrottle = std::max(effThrottle, ccThrottle);
    }

    // Air brake compressor replenishment when engine running
    if (ignitionStage == TruckIgnitionStage::RUNNING) {
        brakes.airPressureBar = std::min(10.0f, brakes.airPressureBar + static_cast<float>(dt * 0.42));
        brakes.lowAirWarning = (brakes.airPressureBar < 5.5f);
        brakes.lowAirEmergencyLock = (brakes.airPressureBar < 4.5f);
        if (brakes.lowAirEmergencyLock) {
            brakes.parkingBrake = true; // Cannot release parking brake while air < 4.5 bar
        }
        coolantTempC = std::min(88.0, coolantTempC + dt * (0.4 + effThrottle * 1.1));
        fuelLevel01 = std::max(0.0f, fuelLevel01 - static_cast<float>((0.00001 + effThrottle * 0.00005) * dt));
    }

    // 3. Dashboard Needle Angles (Scania S730 V8 Cluster)
    const double rpmNorm = std::clamp(powertrain.engineRpm / 2200.0, 0.0, 1.0);
    const double spdNorm = std::clamp(speedKmh / 120.0, 0.0, 1.0);
    const double trbNorm = std::clamp(powertrain.turboBoostBar / 2.8, 0.0, 1.0);
    const double airNorm = std::clamp(static_cast<double>(brakes.airPressureBar) / 10.0, 0.0, 1.0);
    const double tmpNorm = std::clamp((coolantTempC - 40.0) / 70.0, 0.0, 1.0);

    needles.rpmNeedleDeg         = static_cast<float>(rpmNorm * 240.0);
    needles.speedNeedleDeg       = static_cast<float>(spdNorm * 250.0);
    needles.turboBarNeedleDeg    = static_cast<float>(trbNorm * 180.0);
    needles.airPressureNeedleDeg = static_cast<float>(airNorm * 220.0);
    needles.coolantTempNeedleDeg = static_cast<float>(tmpNorm * 180.0);
    needles.fuelLevel01          = fuelLevel01;
    // 900 deg lock-to-lock = +-450 deg
    needles.steeringWheelDeg     = static_cast<float>(std::clamp(steerInputMinus1To1, -1.0, 1.0) * 450.0);

    (void)fifthWheel;
    return effThrottle;
}

} // namespace gwts
