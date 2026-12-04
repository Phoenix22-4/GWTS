#pragma once

#include "gwts_door_animator.hpp"
#include "gwts_flight_dynamics.hpp"
#include "gwts_physics_rb.hpp"
#include "gwts_world.hpp"
#include <cstdint>

namespace gwts {

struct PfdTelemetry {
    double airspeedKnots = 0.0;
    double altitudeM = 0.0;
    double verticalSpeedMps = 0.0;
    double pitchDeg = 0.0;
    double rollDeg = 0.0;
    double headingDeg = 0.0;
    int32_t flapsDeg = 15;
    bool gearDown = true;
    bool stallWarningActive = false;
    bool reverseThrustActive = false;
};

class RegionalPlaneController {
public:
    static constexpr double kStallWarningKnots = 85.0; // V_s threshold

    AircraftSpec spec = FlightDynamicsSystem::getSpec(AircraftClass::ATR72_TURBOPROP);
    AircraftState flightState{};
    AircraftControlInput controlInput{};
    PfdTelemetry pfd{};

    int32_t flapDetentIdx = 1; // 0->0 deg, 1->15 deg, 2->30 deg
    bool parkingBrake = false;
    bool strobeLights = true;
    bool landingLights = true;
    double throttleLever01 = 0.0;

    void cycleFlaps();
    void toggleGear();
    void toggleAirstair(VehicleDoorAnimator& doors, const RigidBody& acBody);

    void stepAirplane(RigidBody& acBody,
                      const ContinentalTerrainWorld& world,
                      double accelInput01,
                      double brakeInput01,
                      double yokeRollMinus1To1,
                      double yokePitchMinus1To1,
                      double dtSec);
};

} // namespace gwts
