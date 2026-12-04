#include "gwts_class_ship.hpp"
#include <algorithm>
#include <cmath>

namespace gwts {

void FerryShipController::stepTelegraphUp() {
    const int next = std::min(2, static_cast<int>(telegraph) + 1);
    telegraph = static_cast<ShipTelegraph>(next);
}

void FerryShipController::stepTelegraphDown() {
    const int next = std::max(-2, static_cast<int>(telegraph) - 1);
    telegraph = static_cast<ShipTelegraph>(next);
}

bool FerryShipController::requestSternRampLower(bool lower, double currentWaterDepthM, VehicleDoorAnimator& doors) {
    if (!lower) {
        rampLowered = false;
        rampBlockedAtSea = false;
        doors.setDoorOpen("ramp_stern", false);
        return true;
    }

    // Sea safety guard: cannot lower stern Ro-Ro ramp in deep open water (> 8 m depth)
    if (currentWaterDepthM > kQuayMaxRampWaterDepthM) {
        rampBlockedAtSea = true;
        rampLowered = false;
        doors.setDoorOpen("ramp_stern", false);
        return false;
    }

    rampBlockedAtSea = false;
    rampLowered = true;
    doors.setDoorOpen("ramp_stern", true);
    return true;
}

bool FerryShipController::isVehicleInsideCarDeck(const RigidBody& shipBody, const RigidBody& carriedVehicle) const {
    const Vec3d delta{
        carriedVehicle.pos.x - shipBody.pos.x,
        carriedVehicle.pos.y - shipBody.pos.y,
        carriedVehicle.pos.z - shipBody.pos.z
    };
    // Rotate world delta into ship local frame via conjugate orientation
    const Quatd invQ{-shipBody.orientation.x, -shipBody.orientation.y, -shipBody.orientation.z, shipBody.orientation.w};
    const Vec3d local = invQ.rotate(delta);
    return std::abs(local.x) <= 32.0 && std::abs(local.z) <= 7.5 && std::abs(local.y) <= 8.0;
}

void FerryShipController::lockVehicleChocks(const RigidBody& shipBody, const RigidBody& carriedVehicle) {
    if (isVehicleInsideCarDeck(shipBody, carriedVehicle)) {
        vehicleChockedOnDeck = true;
    }
}

void FerryShipController::stepShip(RigidBody& shipBody,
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
                                   RigidBody* optionalCarriedVehicle) {
    const double dt = std::max(0.0, dtSec);
    if (!prevDeckPoseValid) {
        prevDeckPos = shipBody.pos;
        prevDeckOrient = shipBody.orientation;
        prevDeckPoseValid = true;
    }

    // Sync HUD accelerator/brake inputs smoothly with engine telegraph if pressed directly
    if (throttleInput01 > 0.15) {
        telegraph = (throttleInput01 > 0.65) ? ShipTelegraph::FULL_AHEAD : ShipTelegraph::HALF_AHEAD;
    } else if (brakeInput01 > 0.15) {
        const Vec3d fwdNow = shipBody.orientation.rotate({1.0, 0.0, 0.0});
        const double fwdSpd = shipBody.vel.x * fwdNow.x + shipBody.vel.z * fwdNow.z;
        telegraph = (fwdSpd > 0.8) ? ShipTelegraph::HALF_ASTERN : ShipTelegraph::STOP;
    }

    rudderAngleDeg = std::clamp(steerMinus1To1, -1.0, 1.0) * kMaxRudderDeg;

    // Update Archimedes multi-pontoon buoyancy
    BuoyancySystem::update(shipBody, prof, hydro, world, simTimeSec, camX, camZ, dt);

    const Vec3d fwd = shipBody.orientation.rotate({1.0, 0.0, 0.0});
    const Vec3d rgt = shipBody.orientation.rotate({0.0, 0.0, 1.0});
    const double fwdSpeed = shipBody.vel.x * fwd.x + shipBody.vel.z * fwd.z;
    const double latSpeed = shipBody.vel.x * rgt.x + shipBody.vel.z * rgt.z;

    // Propeller thrust & bow thruster lateral harbor control
    double thrustScale = 0.0;
    switch (telegraph) {
        case ShipTelegraph::FULL_ASTERN: thrustScale = -0.75; break;
        case ShipTelegraph::HALF_ASTERN: thrustScale = -0.38; break;
        case ShipTelegraph::STOP:        thrustScale =  0.00; break;
        case ShipTelegraph::HALF_AHEAD:  thrustScale =  0.52; break;
        case ShipTelegraph::FULL_AHEAD:  thrustScale =  1.00; break;
    }
    if (anchorDropped) {
        thrustScale = 0.0;
    }

    const double maxThrustN = 5200000.0; // Twin Ro-Ro marine diesels
    const double propForceN = thrustScale * maxThrustN;
    const double bowForceN  = std::clamp(bowThrusterCmd, -1.0, 1.0) * 620000.0;

    // Hydrodynamic hull drag + keel directional resistance
    const double longDragN = -fwdSpeed * (36000.0 + std::abs(fwdSpeed) * 14500.0);
    const double latDragN  = -latSpeed * 420000.0;

    shipBody.forceAccum.x += fwd.x * (propForceN + longDragN) + rgt.x * (bowForceN + latDragN);
    shipBody.forceAccum.z += fwd.z * (propForceN + longDragN) + rgt.z * (bowForceN + latDragN);

    // Rudder yaw moment proportional to flow past rudder + bow thruster swing
    const double flowSpd = std::max(2.0, std::abs(fwdSpeed));
    const double rudderRad = rudderAngleDeg * (kPi / 180.0);
    const double yawTorque = (-rudderRad * flowSpd * 3400000.0) + (bowThrusterCmd * 1600000.0);
    shipBody.torqueAccum.y += yawTorque;

    // Anchor holding drag
    if (anchorDropped) {
        shipBody.vel.x *= std::max(0.0, 1.0 - dt * 2.5);
        shipBody.vel.z *= std::max(0.0, 1.0 - dt * 2.5);
    }

    // Integrate ferry rigid body cleanly
    shipBody.vel.x += (shipBody.forceAccum.x * shipBody.invMass) * dt;
    shipBody.vel.y += (shipBody.forceAccum.y * shipBody.invMass - RigidBodyWorld::kGravityMps2) * dt;
    shipBody.vel.z += (shipBody.forceAccum.z * shipBody.invMass) * dt;

    double invI[9];
    shipBody.computeWorldInvInertia(invI);
    shipBody.angVel.x += (invI[0] * shipBody.torqueAccum.x + invI[1] * shipBody.torqueAccum.y + invI[2] * shipBody.torqueAccum.z) * dt;
    shipBody.angVel.y += (invI[3] * shipBody.torqueAccum.x + invI[4] * shipBody.torqueAccum.y + invI[5] * shipBody.torqueAccum.z) * dt;
    shipBody.angVel.z += (invI[6] * shipBody.torqueAccum.x + invI[7] * shipBody.torqueAccum.y + invI[8] * shipBody.torqueAccum.z) * dt;
    shipBody.angVel.y *= std::max(0.0, 1.0 - dt * 1.4);

    // Prevent excessive roll/pitch while retaining realistic ocean swell response
    const Vec3d shipUp = shipBody.orientation.rotate({0.0, 1.0, 0.0});
    shipBody.angVel.x = shipBody.angVel.x * (1.0 - std::min(1.0, dt * 3.5)) + shipUp.z * (-1.8) * dt;
    shipBody.angVel.z = shipBody.angVel.z * (1.0 - std::min(1.0, dt * 3.5)) - shipUp.x * (-1.8) * dt;

    const Vec3d deltaPos{shipBody.vel.x * dt, shipBody.vel.y * dt, shipBody.vel.z * dt};
    shipBody.pos.x += deltaPos.x;
    shipBody.pos.y += deltaPos.y;
    shipBody.pos.z += deltaPos.z;

    // Ground/seabed hull support guard so a beached or shoal-grazing ferry cannot fall into void
    GroundHit hullGround{};
    if (world.sampleGroundSurface(shipBody.pos.x, shipBody.pos.z, shipBody.pos.y + 4.0, GroundLayerMask::ALL_SOLID, hullGround) && hullGround.hit) {
        const double hullBottomY = shipBody.pos.y - shipBody.halfExtents.y;
        if (hullBottomY < hullGround.hitY) {
            shipBody.pos.y = hullGround.hitY + shipBody.halfExtents.y;
            if (shipBody.vel.y < 0.0) shipBody.vel.y = 0.0;
            shipBody.vel.x *= std::max(0.0, 1.0 - dt * 3.5);
            shipBody.vel.z *= std::max(0.0, 1.0 - dt * 3.5);
        }
    }

    const double wx = shipBody.angVel.x, wy = shipBody.angVel.y, wz = shipBody.angVel.z;
    const Quatd q = shipBody.orientation;
    const Quatd newQ = Quatd{
        q.x + 0.5 * (wx * q.w + wy * q.z - wz * q.y) * dt,
        q.y + 0.5 * (wy * q.w + wz * q.x - wx * q.z) * dt,
        q.z + 0.5 * (wz * q.w + wx * q.y - wy * q.x) * dt,
        q.w + 0.5 * (-wx * q.x - wy * q.y - wz * q.z) * dt
    }.normalized();
    shipBody.orientation = newQ;
    shipBody.forceAccum = {};
    shipBody.torqueAccum = {};

    // Carry docked semi-truck / vehicle on moving ferry car deck (`platformVel * dt` + hull frame delta rotation) with ZERO sliding
    if (optionalCarriedVehicle != nullptr && vehicleChockedOnDeck) {
        const Quatd invPrev{-prevDeckOrient.x, -prevDeckOrient.y, -prevDeckOrient.z, prevDeckOrient.w};
        const Vec3d relWorld{
            optionalCarriedVehicle->pos.x - prevDeckPos.x,
            optionalCarriedVehicle->pos.y - prevDeckPos.y,
            optionalCarriedVehicle->pos.z - prevDeckPos.z
        };
        const Vec3d localOnDeck = invPrev.rotate(relWorld);
        const Vec3d rotatedOffset = shipBody.orientation.rotate(localOnDeck);
        optionalCarriedVehicle->pos = {
            shipBody.pos.x + rotatedOffset.x,
            shipBody.pos.y + rotatedOffset.y,
            shipBody.pos.z + rotatedOffset.z
        };
        optionalCarriedVehicle->vel = shipBody.vel;
        optionalCarriedVehicle->angVel = {};
    }

    prevDeckPos = shipBody.pos;
    prevDeckOrient = shipBody.orientation;
}

} // namespace gwts
