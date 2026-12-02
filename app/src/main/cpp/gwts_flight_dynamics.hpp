#pragma once

#include "gwts_physics_rb.hpp"
#include "gwts_world.hpp"
#include <cstdint>

namespace gwts {

enum class AircraftClass : int32_t {
    ATR72_TURBOPROP = 0,
    BUSH_PLANE = 1
};

struct AircraftSpec {
    AircraftClass klass = AircraftClass::ATR72_TURBOPROP;
    double massKg = 19500.0;
    double wingAreaM2 = 61.0;
    double maxThrustN = 48000.0;
    double reverseThrustN = 22000.0;
    double rotateSpeedMps = 69.4; // ~135 kt Vr for ATR-72 class
    double stallAoARad = 0.28;    // ~16 deg
    double gearRestOffsetY = 2.15;
    double gearStiffness = 280000.0;
    double gearDamper = 26000.0;
};

struct AircraftControlInput {
    double throttle01 = 0.0;      // 0..1
    bool reverseThrust = false;
    double elevator = 0.0;        // -1..+1 (+ = pitch up)
    double aileron = 0.0;         // -1..+1 (+ = roll right)
    double rudder = 0.0;          // -1..+1 (+ = yaw right)
    double flaps01 = 0.35;        // 0..1
    double wheelBrake01 = 0.0;    // 0..1
    bool requestGearRetract = false;
};

struct AircraftState {
    bool weightOnWheels = true;
    bool gearDown = true;
    bool squatSwitchBlockedRetract = false;
    bool airborne = false;
    double airspeedMps = 0.0;
    double airspeedKnots = 0.0;
    double aoaRad = 0.0;
    double liftN = 0.0;
    double dragN = 0.0;
    double altitudeAglM = 0.0;
    double pitchRad = 0.0;
    double rollRad = 0.0;
    double yawRad = 0.0;
};

class FlightDynamicsSystem {
public:
    static constexpr double kAirDensitySeaLevel = 1.225;

    static AircraftSpec getSpec(AircraftClass klass);

    // 6-DOF aerodynamics (CL(alpha,flaps), induced+parasitic CD, elevator/aileron/rudder moments),
    // thrust + reverse thrust, and tricycle landing gear contact on runway/terrain with squat-switch interlock.
    static void update(RigidBody& body,
                       const AircraftSpec& spec,
                       const AircraftControlInput& input,
                       AircraftState& state,
                       const ContinentalTerrainWorld& world,
                       double dtSec);
};

} // namespace gwts
