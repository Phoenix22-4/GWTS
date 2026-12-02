#include "gwts_moto_damage.hpp"
#include <algorithm>
#include <cmath>

namespace gwts {

float VehicleDamageState::maxPowerMultiplier() const {
    const float engineFactor = std::clamp(engineHealth, 0.22f, 1.0f);
    const float gearFactor = 0.65f + 0.35f * std::clamp(gearboxHealth, 0.25f, 1.0f);
    return engineFactor * gearFactor;
}

void MotoAndDamageSystem::updateMotorcycle(MotorcycleState& moto,
                                           double speedMps,
                                           double yawRateRadS,
                                           double steerInputMinus1To1,
                                           double dtSec) {
    if (dtSec <= 1e-6) return;

    const double absSpeed = std::abs(speedMps);
    moto.gyroStability01 = std::clamp((absSpeed - 0.8) / (kGyroMinSpeedMps - 0.8), 0.0, 1.0);

    if (!moto.mounted && absSpeed < 0.6) {
        moto.kickstandDeployed = true;
        moto.targetLeanRad = -kKickstandRad; // Rests cleanly at 6 deg onto left kickstand
        moto.steerCounterAngleRad = -0.35;
    } else {
        moto.kickstandDeployed = false;
        // Centripetal equilibrium lean: theta = atan((v * yawRate) / g)
        const double rawLean = std::atan((absSpeed * (-yawRateRadS)) / RigidBodyWorld::kGravityMps2);
        // Subtle low-speed counter-steer/foot-dab assist at tight U-turns
        const double uTurnLean = (absSpeed < kGyroMinSpeedMps)
            ? (steerInputMinus1To1 * 0.22 * (absSpeed / kGyroMinSpeedMps))
            : 0.0;
        moto.targetLeanRad = std::clamp(rawLean + uTurnLean, -kMaxLeanRad, kMaxLeanRad);

        // Above ~25 km/h counter-steering subtly leads turn initiation
        const double counterFactor = std::clamp((absSpeed - 6.5) / 10.0, 0.0, 1.0);
        moto.steerCounterAngleRad = steerInputMinus1To1 * (0.48 - 0.58 * counterFactor);
    }

    const double rate = moto.mounted ? (6.5 + 4.5 * moto.gyroStability01) : 5.0;
    moto.leanAngleRad += (moto.targetLeanRad - moto.leanAngleRad) * std::min(1.0, dtSec * rate);
}

void MotoAndDamageSystem::registerImpact(VehicleDamageState& dmg, double impulseNs, double vehicleMassKg) {
    if (impulseNs <= kMinDamageImpulseNs || vehicleMassKg <= 50.0) return;

    const double deltaV = impulseNs / vehicleMassKg;
    if (deltaV <= 1.2) return; // Minor curb brush ignored

    // Scaled progressive wear (never instant arcade explosion)
    const float severity = static_cast<float>(std::clamp((deltaV - 1.2) / 28.0, 0.01, 0.42));
    dmg.impactCount++;
    dmg.chassisWear = std::clamp(dmg.chassisWear + severity * 0.85f, 0.0f, 1.0f);
    dmg.visualDentWeight = std::clamp(dmg.visualDentWeight + severity * 0.72f, 0.0f, 1.0f);
    dmg.engineHealth = std::clamp(dmg.engineHealth - severity * 0.55f, 0.22f, 1.0f);
    dmg.gearboxHealth = std::clamp(dmg.gearboxHealth - severity * 0.35f, 0.25f, 1.0f);
    dmg.tiresHealth = std::clamp(dmg.tiresHealth - severity * 0.28f, 0.25f, 1.0f);
    dmg.glassCrack = std::clamp(dmg.glassCrack + severity * 0.90f, 0.0f, 1.0f);
}

} // namespace gwts
