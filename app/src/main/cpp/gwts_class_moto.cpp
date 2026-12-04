#include "gwts_class_moto.hpp"
#include <algorithm>
#include <cmath>

namespace gwts {

void TourerMotoController::setMounted(bool mounted) {
    motoState.mounted = mounted;
    if (!mounted) {
        motoState.kickstandDeployed = true;
    }
}

void TourerMotoController::toggleKickstand(double speedMps) {
    if (std::abs(speedMps) < 0.8) {
        motoState.kickstandDeployed = !motoState.kickstandDeployed;
    } else {
        motoState.kickstandDeployed = false;
    }
}

void TourerMotoController::triggerVisorWipe() {
    visorDroplets01 = 0.0f;
    visorWipeCooldownSec = 1.25;
}

void TourerMotoController::stepMoto(double throttle01,
                                    double serviceBrake01,
                                    double steerMinus1To1,
                                    double speedMps,
                                    double yawRateRadS,
                                    float rainIntensity,
                                    bool inTunnel,
                                    double dtSec) {
    const double dt = std::max(0.0, dtSec);
    const double absSpd = std::abs(speedMps);

    // Auto-retract kickstand when riding off smoothly
    if (motoState.mounted && (throttle01 > 0.08 || absSpd > 0.9)) {
        motoState.kickstandDeployed = false;
    }

    // Core speed-coupled lean + gyro stability
    MotoAndDamageSystem::updateMotorcycle(motoState, speedMps, yawRateRadS, steerMinus1To1, dt);

    // Ensure dismounted resting pose settles cleanly to -7 deg left on kickstand
    if (!motoState.mounted && motoState.kickstandDeployed && absSpd < 0.2) {
        const double targetRad = kParkTiltDeg * (kPi / 180.0);
        motoState.leanAngleRad += (targetRad - motoState.leanAngleRad) * std::min(1.0, dt * 6.0);
    }

    // Rider torso counter-weight lean & visual fork counter-steer
    riderTorsoShiftRad = motoState.leanAngleRad * 0.28;
    forkSteerRad = (absSpd > 6.5) ? (-steerMinus1To1 * 0.06) : (steerMinus1To1 * 0.42);

    // Split front/rear braking distribution
    const double brk = std::clamp(serviceBrake01, 0.0, 1.0);
    frontBrakeCommand01 = brk * frontBrakeBias;
    rearBrakeCommand01  = brk * rearBrakeBias;

    // Rain droplet accumulation on helmet visor & glove-wipe decay
    if (visorWipeCooldownSec > 0.0) {
        visorWipeCooldownSec = std::max(0.0, visorWipeCooldownSec - dt);
        visorDroplets01 = 0.0f;
    } else if (!inTunnel && rainIntensity > 0.02f) {
        visorDroplets01 = std::min(1.0f, visorDroplets01 + rainIntensity * static_cast<float>(dt * 0.35));
    } else {
        visorDroplets01 = std::max(0.0f, visorDroplets01 - static_cast<float>(dt * 0.12));
    }
}

} // namespace gwts
