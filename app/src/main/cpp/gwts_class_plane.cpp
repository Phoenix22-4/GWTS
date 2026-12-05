#include "gwts_class_plane.hpp"
#include <algorithm>
#include <cmath>

namespace gwts {

void RegionalPlaneController::cycleFlaps() {
    flapDetentIdx = (flapDetentIdx + 1) % 3;
    static constexpr double kFlapNorm[3] = {0.0, 0.45, 1.0};
    static constexpr int32_t kFlapDeg[3] = {0, 15, 30};
    controlInput.flaps01 = kFlapNorm[flapDetentIdx];
    pfd.flapsDeg = kFlapDeg[flapDetentIdx];
}

void RegionalPlaneController::toggleGear() {
    controlInput.requestGearRetract = flightState.gearDown;
}

void RegionalPlaneController::toggleAirstair(VehicleDoorAnimator& doors, const RigidBody& acBody) {
    (void)acBody;
    if (flightState.weightOnWheels && flightState.airspeedKnots < 5.0) {
        doors.toggleDoor("door_airstair");
    } else {
        doors.setDoorOpen("door_airstair", false);
    }
}

void RegionalPlaneController::stepAirplane(RigidBody& acBody,
                                           const ContinentalTerrainWorld& world,
                                           double accelInput01,
                                           double brakeInput01,
                                           double yokeRollMinus1To1,
                                           double yokePitchMinus1To1,
                                           double dtSec) {
    const double dt = std::max(0.0, dtSec);

    // Map unified HUD Accelerator / Brake inputs smoothly onto aviation throttle & reverse/wheel brakes
    if (accelInput01 > 0.05) {
        throttleLever01 = std::min(1.0, throttleLever01 + accelInput01 * dt * 0.85);
        controlInput.reverseThrust = false;
    } else if (brakeInput01 > 0.05 && flightState.weightOnWheels) {
        throttleLever01 = std::max(0.0, throttleLever01 - brakeInput01 * dt * 1.4);
        controlInput.reverseThrust = (flightState.airspeedKnots > 10.0);
    }

    controlInput.throttle01 = std::clamp(throttleLever01, 0.0, 1.0);
    controlInput.aileron    = std::clamp(yokeRollMinus1To1, -1.0, 1.0);
    controlInput.rudder     = std::clamp(yokeRollMinus1To1 * 0.55, -1.0, 1.0);
    controlInput.wheelBrake01 = parkingBrake ? 1.0 : std::clamp(brakeInput01, 0.0, 1.0);

    // Stall warning & automatic nose-drop recovery below 85 kt when airborne
    const bool inStall = flightState.airborne && (flightState.airspeedKnots < kStallWarningKnots || flightState.aoaRad > 0.25);
    pfd.stallWarningActive = inStall;
    if (inStall) {
        controlInput.elevator = std::min(yokePitchMinus1To1, -0.45); // Gentle nose-down pitch recovery
    } else {
        controlInput.elevator = std::clamp(yokePitchMinus1To1, -1.0, 1.0);
    }

    if (flightState.airborne) {
        // Ensure airstair stows automatically upon liftoff
        controlInput.reverseThrust = false;
    }

    FlightDynamicsSystem::update(acBody, spec, controlInput, flightState, world, dt);

    acBody.vel.x += (acBody.forceAccum.x * acBody.invMass) * dt;
    acBody.vel.y += (acBody.forceAccum.y * acBody.invMass - RigidBodyWorld::kGravityMps2) * dt;
    acBody.vel.z += (acBody.forceAccum.z * acBody.invMass) * dt;

    double invI[9];
    acBody.computeWorldInvInertia(invI);
    acBody.angVel.x += (invI[0] * acBody.torqueAccum.x + invI[1] * acBody.torqueAccum.y + invI[2] * acBody.torqueAccum.z) * dt;
    acBody.angVel.y += (invI[3] * acBody.torqueAccum.x + invI[4] * acBody.torqueAccum.y + invI[5] * acBody.torqueAccum.z) * dt;
    acBody.angVel.z += (invI[6] * acBody.torqueAccum.x + invI[7] * acBody.torqueAccum.y + invI[8] * acBody.torqueAccum.z) * dt;

    acBody.pos.x = std::clamp(acBody.pos.x + acBody.vel.x * dt, -19850.0, 19850.0);
    acBody.pos.y += acBody.vel.y * dt;
    acBody.pos.z = std::clamp(acBody.pos.z + acBody.vel.z * dt, -19850.0, 19850.0);

    const double wx = acBody.angVel.x, wy = acBody.angVel.y, wz = acBody.angVel.z;
    const Quatd q = acBody.orientation;
    acBody.orientation = Quatd{
        q.x + 0.5 * (wx * q.w + wy * q.z - wz * q.y) * dt,
        q.y + 0.5 * (wy * q.w + wz * q.x - wx * q.z) * dt,
        q.z + 0.5 * (wz * q.w + wx * q.y - wy * q.x) * dt,
        q.w + 0.5 * (-wx * q.x - wy * q.y - wz * q.z) * dt
    }.normalized();
    acBody.forceAccum = {};
    acBody.torqueAccum = {};

    pfd.airspeedKnots       = flightState.airspeedKnots;
    pfd.altitudeM           = acBody.pos.y;
    pfd.verticalSpeedMps    = acBody.vel.y;
    pfd.pitchDeg            = flightState.pitchRad * (180.0 / kPi);
    pfd.rollDeg             = flightState.rollRad * (180.0 / kPi);
    pfd.headingDeg          = std::fmod(flightState.yawRad * (180.0 / kPi) + 360.0, 360.0);
    pfd.gearDown            = flightState.gearDown;
    pfd.reverseThrustActive = controlInput.reverseThrust;
}

} // namespace gwts
