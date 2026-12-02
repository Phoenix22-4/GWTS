#pragma once

#include "gwts_physics_rb.hpp"
#include <cstdint>

namespace gwts {

struct MotorcycleState {
    bool mounted = true;
    bool kickstandDeployed = false;
    double leanAngleRad = 0.0;      // Current chassis roll angle (+ = right lean)
    double targetLeanRad = 0.0;     // Bounded +-46 deg
    double steerCounterAngleRad = 0.0;
    double gyroStability01 = 0.0;   // Active > 12 km/h (3.33 m/s)
};

struct VehicleDamageState {
    float chassisWear = 0.0f;       // 0..1
    float engineHealth = 1.0f;      // 1 = healthy .. 0.18 = limp mode
    float gearboxHealth = 1.0f;     // 1 = healthy .. 0.25 = worn
    float tiresHealth = 1.0f;       // 1 = fresh .. 0.25 = shredded
    float glassCrack = 0.0f;        // 0..1 windshield overlay crack
    float visualDentWeight = 0.0f;  // 0..1 vertex displacement dent weight
    int32_t impactCount = 0;

    float maxPowerMultiplier() const;
};

class MotoAndDamageSystem {
public:
    static constexpr double kMaxLeanRad = 46.0 * (kPi / 180.0);
    static constexpr double kKickstandRad = 6.0 * (kPi / 180.0);
    static constexpr double kGyroMinSpeedMps = 12.0 / 3.6; // 12 km/h
    static constexpr double kMinDamageImpulseNs = 2400.0;  // J > J_min threshold

    // Updates speed-coupled motorcycle lean `atan((v * yawRate) / g)` bounded +-46 deg,
    // gyroscopic self-righting stability > 12 km/h, and 6 deg kickstand pose when dismounted.
    static void updateMotorcycle(MotorcycleState& moto,
                                 double speedMps,
                                 double yawRateRadS,
                                 double steerInputMinus1To1,
                                 double dtSec);

    // Accumulates progressive mechanical wear & visual dent/glass crack weights when collision impulse > J_min.
    static void registerImpact(VehicleDamageState& dmg, double impulseNs, double vehicleMassKg);
};

} // namespace gwts
