#pragma once

#include "gwts_buoyancy.hpp"
#include "gwts_door_animator.hpp"
#include "gwts_physics_rb.hpp"
#include "gwts_world.hpp"
#include <cstdint>

namespace gwts {

enum class ShipTelegraph : int32_t {
    FULL_ASTERN = -2,
    HALF_ASTERN = -1,
    STOP = 0,
    HALF_AHEAD = 1,
    FULL_AHEAD = 2
};

class FerryShipController {
public:
    static constexpr double kMaxRudderDeg = 35.0;
    static constexpr double kQuayMaxRampWaterDepthM = 8.0;

    ShipTelegraph telegraph = ShipTelegraph::STOP;
    double rudderAngleDeg = 0.0;        // -35 .. +35 deg
    double bowThrusterCmd = 0.0;        // -1 (Port) .. +1 (Starboard)
    bool anchorDropped = false;
    bool rampLowered = false;
    bool rampBlockedAtSea = false;
    bool foghornActive = false;
    bool navLightsOn = true;

    // Car-deck multimodal transport lock (carries semi-truck seamlessly across sea)
    bool vehicleChockedOnDeck = false;
    Vec3d prevDeckPos{0.0, 0.0, 0.0};
    Quatd prevDeckOrient = Quatd::identity();
    bool prevDeckPoseValid = false;

    void stepTelegraphUp();
    void stepTelegraphDown();
    void setAnchorDropped(bool dropped) { anchorDropped = dropped; }
    bool requestSternRampLower(bool lower, double currentWaterDepthM, VehicleDoorAnimator& doors);

    // Checks whether an external vehicle (e.g., Scania semi-truck) is parked inside the ferry Ro-Ro car deck bounds
    bool isVehicleInsideCarDeck(const RigidBody& shipBody, const RigidBody& carriedVehicle) const;
    void lockVehicleChocks(const RigidBody& shipBody, const RigidBody& carriedVehicle);
    void unlockVehicleChocks() { vehicleChockedOnDeck = false; }

    // Steps Archimedes floating ferry dynamics, engine telegraph propulsion, rudder torque, lateral bow thrusters,
    // anchor drag, and carries locked deck vehicle cleanly via `platformVel * dt` with zero sliding!
    void stepShip(RigidBody& shipBody,
                  const HydroProfile& prof,
                  HydroState& hydro,
                  const ContinentalTerrainWorld& world,
                  double simTimeSec,
                  double throttleInput01,
                  double brakeInput01,
                  double steerMinus1To1,
                  double camX,
                  double camZ,
                  double dtSec,
                  RigidBody* optionalCarriedVehicle = nullptr);
};

} // namespace gwts
