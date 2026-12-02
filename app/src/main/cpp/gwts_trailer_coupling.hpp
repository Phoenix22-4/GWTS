#pragma once

#include "gwts_physics_rb.hpp"
#include "gwts_suspension.hpp"
#include <cstdint>

namespace gwts {

enum class TrailerKind : int32_t {
    CURTAINSIDER = 0,
    REEFER = 1,
    FLATBED = 2,
    TANKER = 3,
    CONTAINER = 4
};

struct TrailerSpec {
    TrailerKind kind = TrailerKind::CURTAINSIDER;
    double lengthM = 13.6;
    double emptyMassKg = 6800.0;
    double cargoMassKg = 18000.0;
    double kingpinLocalX = 5.4;      // Relative to trailer center (+X forward)
    double kingpinLocalY = -0.35;
    double tractorSaddleLocalX = -2.1; // Relative to tractor center (+X forward)
    double tractorSaddleLocalY = 0.15;
    double landingLegY = -1.25;
};

struct FifthWheelState {
    bool coupled = false;
    bool landingLegsDown = true;
    bool airLinesConnected = false;
    bool airHissTriggered = false;
    bool uncoupleBlockedBySpeed = false;
    bool jackknifeWarning = false;
    double relYawRad = 0.0;
    double relPitchRad = 0.0;
    double relRollRad = 0.0;
    double lastConstraintImpulseN = 0.0;
    double triAxleEqualizerLoadN = 0.0;
};

class TrailerCouplingSystem {
public:
    static constexpr double kMaxYawRad = 85.0 * (kPi / 180.0);
    static constexpr double kMaxPitchRad = 14.0 * (kPi / 180.0);
    static constexpr double kMaxRollRad = 8.0 * (kPi / 180.0);
    static constexpr double kUncoupleMaxSpeedMps = 3.0 / 3.6; // 3 km/h safety lock

    static TrailerSpec defaultSpec(TrailerKind kind, double cargoMassKg = 18000.0);

    // Attempts to couple if tractor fifth-wheel saddle is within capture radius of trailer kingpin.
    static bool tryCouple(const RigidBody& tractor,
                          const RigidBody& trailer,
                          const TrailerSpec& spec,
                          FifthWheelState& state,
                          double maxCaptureDistM = 1.65);

    // Attempts to uncouple; blocked if |tractor.vel| >= 3 km/h. Triggers air-line hiss on success.
    static bool requestUncouple(const RigidBody& tractor, FifthWheelState& state);

    // Solves 3-DOF fifth-wheel ball-socket + cone-twist angular limits between tractor & trailer,
    // plus landing leg ground support when uncoupled and tri-axle bogie load equalization.
    static void solveStep(RigidBody& tractor,
                          RigidBody& trailer,
                          const TrailerSpec& spec,
                          FifthWheelState& state,
                          VehicleSuspensionSystem& trailerSuspension,
                          bool brakingWhileTurning,
                          double dtSec);
};

} // namespace gwts
