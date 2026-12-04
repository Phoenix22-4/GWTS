#include "gwts_entry_exit.hpp"
#include <algorithm>
#include <cmath>

namespace gwts {

EntryAnchorSpec VehicleEntryExitController::getAnchorSpec(FleetVehicleClass cls) {
    EntryAnchorSpec s{};
    s.vehicleClass = cls;
    switch (cls) {
        case FleetVehicleClass::SEMI_TRUCK:
            s.leftGroundStand  = {2.80, 0.00, -2.10};
            s.leftStepRung     = {2.85, 1.15, -1.32};
            s.rightGroundStand = {2.80, 0.00,  2.10};
            s.rightStepRung    = {2.85, 1.15,  1.32};
            s.driverSeatEye    = {2.95, 2.55, -0.62};
            s.leftDoorId       = "door_fl";
            s.rightDoorId      = "door_fr";
            break;
        case FleetVehicleClass::DELIVERY_VAN:
            s.leftGroundStand  = {1.45, 0.00, -1.85};
            s.leftStepRung     = {1.48, 0.72, -1.12};
            s.rightGroundStand = {1.45, 0.00,  1.85};
            s.rightStepRung    = {1.48, 0.72,  1.12};
            s.driverSeatEye    = {1.50, 1.75, -0.52};
            s.leftDoorId       = "door_fl";
            s.rightDoorId      = "door_fr";
            break;
        case FleetVehicleClass::MINIVAN:
            s.leftGroundStand  = {1.05, 0.00, -1.75};
            s.leftStepRung     = {1.05, 0.56, -1.04};
            s.rightGroundStand = {1.05, 0.00,  1.75};
            s.rightStepRung    = {1.05, 0.56,  1.04};
            s.driverSeatEye    = {0.98, 1.48, -0.48};
            s.leftDoorId       = "door_fl";
            s.rightDoorId      = "door_fr";
            break;
        case FleetVehicleClass::EXECUTIVE_SEDAN:
            s.leftGroundStand  = {0.30, 0.00, -1.72};
            s.leftStepRung     = {0.30, 0.42, -0.98};
            s.rightGroundStand = {0.30, 0.00,  1.72};
            s.rightStepRung    = {0.30, 0.42,  0.98};
            s.driverSeatEye    = {0.22, 1.14, -0.42};
            s.leftDoorId       = "door_fl";
            s.rightDoorId      = "door_fr";
            break;
        case FleetVehicleClass::CITY_BUS:
            s.leftGroundStand  = {4.65, 0.00,  2.15}; // Curbside passenger front door (+Z)
            s.leftStepRung     = {4.65, 0.58,  1.32};
            s.rightGroundStand = {4.65, 0.00, -2.15};
            s.rightStepRung    = {4.65, 0.58, -1.32};
            s.driverSeatEye    = {4.45, 2.12, -0.72};
            s.leftDoorId       = "door_pass_front";
            s.rightDoorId      = "door_pass_front";
            break;
        case FleetVehicleClass::MOTORCYCLE:
            s.leftGroundStand  = {-0.15, 0.00, -1.15};
            s.leftStepRung     = {-0.15, 0.85, -0.35};
            s.rightGroundStand = {-0.15, 0.00,  1.15};
            s.rightStepRung    = {-0.15, 0.85,  0.35};
            s.driverSeatEye    = {-0.12, 1.32,  0.00};
            s.leftDoorId       = "pannier_l";
            s.rightDoorId      = "pannier_r";
            break;
        case FleetVehicleClass::RAIL_TRAIN:
            s.leftGroundStand  = {7.75, 0.00, -2.35};
            s.leftStepRung     = {7.75, 1.45, -1.55};
            s.rightGroundStand = {7.75, 0.00,  2.35};
            s.rightStepRung    = {7.75, 1.45,  1.55};
            s.driverSeatEye    = {7.80, 3.05, -0.60};
            s.leftDoorId       = "door_fl";
            s.rightDoorId      = "door_fr";
            break;
        case FleetVehicleClass::FERRY_SHIP:
            s.leftGroundStand  = {-36.0, 2.40, -7.2};
            s.leftStepRung     = {-16.0, 9.50, -6.5};
            s.rightGroundStand = {-36.0, 2.40,  7.2};
            s.rightStepRung    = {-16.0, 9.50,  6.5};
            s.driverSeatEye    = {-12.0, 18.2,  0.0};
            s.leftDoorId       = "ramp_stern";
            s.rightDoorId      = "ramp_bow";
            break;
        case FleetVehicleClass::AIRPLANE:
            s.leftGroundStand  = {6.20, 0.00, -2.65};
            s.leftStepRung     = {6.20, 1.55, -1.25};
            s.rightGroundStand = {6.20, 0.00,  2.65};
            s.rightStepRung    = {6.20, 1.55,  1.25};
            s.driverSeatEye    = {7.60, 2.45, -0.45};
            s.leftDoorId       = "door_airstair";
            s.rightDoorId      = "door_airstair";
            break;
        case FleetVehicleClass::BOX_TRAILER:
            s.leftGroundStand  = {-6.80, 0.00, -1.80};
            s.rightGroundStand = {-6.80, 0.00,  1.80};
            s.leftDoorId       = "door_rear_l";
            s.rightDoorId      = "door_rear_r";
            break;
    }
    return s;
}

Vec3d VehicleEntryExitController::toWorld(const RigidBody& body, const Vec3d& localPt) {
    // Rig baseline sits at (body.pos - bodyUp * halfExtents.y)
    const Vec3d bodyUp = body.orientation.rotate({0.0, 1.0, 0.0});
    const Vec3d rigOrigin{
        body.pos.x - bodyUp.x * body.halfExtents.y,
        body.pos.y - bodyUp.y * body.halfExtents.y,
        body.pos.z - bodyUp.z * body.halfExtents.y
    };
    const Vec3d r = body.orientation.rotate(localPt);
    return {rigOrigin.x + r.x, rigOrigin.y + r.y, rigOrigin.z + r.z};
}

Vec3d VehicleEntryExitController::hermiteBlend(const Vec3d& a, const Vec3d& b, double t01) {
    const double t = std::clamp(t01, 0.0, 1.0);
    const double h = t * t * (3.0 - 2.0 * t);
    return {
        a.x + (b.x - a.x) * h,
        a.y + (b.y - a.y) * h,
        a.z + (b.z - a.z) * h
    };
}

bool VehicleEntryExitController::isSpotSafe(const ContinentalTerrainWorld& world,
                                            const ObstacleBlockedFn& isBlocked,
                                            double wx, double refY, double wz,
                                            double& outGroundY) {
    GroundHit hit{};
    world.sampleGroundSurface(wx, wz, refY + 2.5, GroundLayerMask::ALL_WITH_WATER, hit);
    if (!std::isfinite(hit.hitY)) return false;
    // Do not drop player into deep water if opposite side has solid quay/road
    if (hit.waterDepthM > 1.15) return false;
    if (hit.surfaceType == SurfaceType::WATER) return false;
    if (isBlocked && isBlocked(wx, hit.hitY, wz, 0.45)) return false;
    outGroundY = hit.hitY;
    return true;
}

void VehicleEntryExitController::resetOnFoot(double worldX, double worldY, double worldZ, double yawRad) {
    phase_ = EntryExitPhase::ON_FOOT;
    stageTimerSec_ = 0.0;
    charPos_ = {worldX, worldY, worldZ};
    camEyePos_ = {worldX, worldY + 1.68, worldZ};
    charYawRad_ = yawRad;
}

void VehicleEntryExitController::resetSeated(FleetVehicleClass cls, const RigidBody& vehicleBody) {
    phase_ = EntryExitPhase::SEATED;
    activeClass_ = cls;
    anchor_ = getAnchorSpec(cls);
    stageTimerSec_ = 0.0;
    charPos_ = toWorld(vehicleBody, {anchor_.driverSeatEye.x, anchor_.driverSeatEye.y - 0.65, anchor_.driverSeatEye.z});
    camEyePos_ = toWorld(vehicleBody, anchor_.driverSeatEye);
}

bool VehicleEntryExitController::isBusy() const {
    return phase_ != EntryExitPhase::ON_FOOT && phase_ != EntryExitPhase::SEATED;
}

bool VehicleEntryExitController::beginClimbIn(FleetVehicleClass cls,
                                              const RigidBody& vehicleBody,
                                              VehicleDoorAnimator& doors,
                                              double playerX, double playerY, double playerZ) {
    // Debounce lock: ignore repeated taps while mid-sequence or already seated
    if (phase_ != EntryExitPhase::ON_FOOT) return false;

    activeClass_ = cls;
    anchor_ = getAnchorSpec(cls);
    startWorldPos_ = {playerX, playerY, playerZ};

    const Vec3d leftPt  = toWorld(vehicleBody, anchor_.leftGroundStand);
    const Vec3d rightPt = toWorld(vehicleBody, anchor_.rightGroundStand);
    const double dL = std::hypot(leftPt.x - playerX, leftPt.z - playerZ);
    const double dR = std::hypot(rightPt.x - playerX, rightPt.z - playerZ);
    enterUseRightSide_ = (dR + 0.25 < dL);

    if (cls != FleetVehicleClass::MOTORCYCLE) {
        doors.setDoorOpen(enterUseRightSide_ ? anchor_.rightDoorId : anchor_.leftDoorId, true);
    }
    phase_ = EntryExitPhase::WALK_TO_DOOR;
    stageTimerSec_ = 0.0;
    return true;
}

bool VehicleEntryExitController::beginDisembark(FleetVehicleClass cls,
                                                RigidBody& vehicleBody,
                                                VehicleDoorAnimator& doors,
                                                const ContinentalTerrainWorld& world,
                                                const ObstacleBlockedFn& isBlocked) {
    if (phase_ != EntryExitPhase::SEATED) return false;

    activeClass_ = cls;
    anchor_ = getAnchorSpec(cls);

    // Hold vehicle completely steady during disembark so parked chassis NEVER spins or slides
    vehicleBody.angVel = {};
    if (std::hypot(vehicleBody.vel.x, vehicleBody.vel.z) < 0.8) {
        vehicleBody.vel.x = 0.0;
        vehicleBody.vel.z = 0.0;
    }

    const Vec3d candLeft  = toWorld(vehicleBody, anchor_.leftGroundStand);
    const Vec3d candRight = toWorld(vehicleBody, anchor_.rightGroundStand);

    double gy = vehicleBody.pos.y - vehicleBody.halfExtents.y;
    exitUsedFallbackSide_ = false;

    if (isSpotSafe(world, isBlocked, candLeft.x, vehicleBody.pos.y, candLeft.z, gy)) {
        exitTargetGroundPos_ = {candLeft.x, gy, candLeft.z};
    } else if (isSpotSafe(world, isBlocked, candRight.x, vehicleBody.pos.y, candRight.z, gy)) {
        exitTargetGroundPos_ = {candRight.x, gy, candRight.z};
        exitUsedFallbackSide_ = true;
    } else {
        // Fallback further outward behind or alongside vehicle on confirmed solid terrain
        const Vec3d candWide = toWorld(vehicleBody, {anchor_.rightGroundStand.x, 0.0, anchor_.rightGroundStand.z * 1.45});
        GroundHit gh{};
        world.sampleGroundSurface(candWide.x, candWide.z, vehicleBody.pos.y + 2.0, GroundLayerMask::ALL_SOLID, gh);
        exitTargetGroundPos_ = {candWide.x, std::isfinite(gh.hitY) ? gh.hitY : gy, candWide.z};
        exitUsedFallbackSide_ = true;
    }

    if (cls != FleetVehicleClass::MOTORCYCLE) {
        doors.setDoorOpen(exitUsedFallbackSide_ ? anchor_.rightDoorId : anchor_.leftDoorId, true);
    }
    phase_ = EntryExitPhase::OPEN_AND_STEP_OUT;
    stageTimerSec_ = 0.0;
    return true;
}

void VehicleEntryExitController::update(double dtSec,
                                        const RigidBody& vehicleBody,
                                        VehicleDoorAnimator& doors) {
    const double dt = std::max(0.0, dtSec);
    const Vec3d groundStand = toWorld(vehicleBody, enterUseRightSide_ ? anchor_.rightGroundStand : anchor_.leftGroundStand);
    const Vec3d stepRung    = toWorld(vehicleBody, enterUseRightSide_ ? anchor_.rightStepRung    : anchor_.leftStepRung);
    const Vec3d seatEye     = toWorld(vehicleBody, anchor_.driverSeatEye);
    const Vec3d seatFoot    = {seatEye.x, seatEye.y - 0.85, seatEye.z};

    const Vec3d fwd = vehicleBody.orientation.rotate({1.0, 0.0, 0.0});
    charYawRad_ = std::atan2(-fwd.z, fwd.x);

    switch (phase_) {
        case EntryExitPhase::ON_FOOT:
            camEyePos_ = {charPos_.x, charPos_.y + 1.68, charPos_.z};
            break;

        case EntryExitPhase::WALK_TO_DOOR: {
            stageTimerSec_ += dt;
            const double t = std::min(1.0, stageTimerSec_ / kStage1DurationSec);
            charPos_ = hermiteBlend(startWorldPos_, groundStand, t);
            camEyePos_ = {charPos_.x, charPos_.y + 1.68, charPos_.z};
            if (stageTimerSec_ >= kStage1DurationSec) {
                phase_ = EntryExitPhase::STEP_UP_GRAB;
                stageTimerSec_ = 0.0;
            }
            break;
        }

        case EntryExitPhase::STEP_UP_GRAB: {
            stageTimerSec_ += dt;
            const double t = std::min(1.0, stageTimerSec_ / kStage2DurationSec);
            charPos_ = hermiteBlend(groundStand, stepRung, t);
            const Vec3d eyeStart{groundStand.x, groundStand.y + 1.68, groundStand.z};
            const Vec3d eyeStep{stepRung.x, stepRung.y + 1.25, stepRung.z};
            camEyePos_ = hermiteBlend(eyeStart, eyeStep, t);
            if (stageTimerSec_ >= kStage2DurationSec) {
                phase_ = EntryExitPhase::SIT_AND_CLOSE;
                stageTimerSec_ = 0.0;
                if (activeClass_ != FleetVehicleClass::MOTORCYCLE) {
                    doors.setDoorOpen(enterUseRightSide_ ? anchor_.rightDoorId : anchor_.leftDoorId, false);
                }
            }
            break;
        }

        case EntryExitPhase::SIT_AND_CLOSE: {
            stageTimerSec_ += dt;
            const double t = std::min(1.0, stageTimerSec_ / kStage3DurationSec);
            charPos_ = hermiteBlend(stepRung, seatFoot, t);
            const Vec3d eyeStep{stepRung.x, stepRung.y + 1.25, stepRung.z};
            camEyePos_ = hermiteBlend(eyeStep, seatEye, t);
            if (stageTimerSec_ >= kStage3DurationSec) {
                phase_ = EntryExitPhase::SEATED;
                stageTimerSec_ = 0.0;
                charPos_ = seatFoot;
                camEyePos_ = seatEye;
            }
            break;
        }

        case EntryExitPhase::SEATED:
            charPos_ = seatFoot;
            camEyePos_ = seatEye;
            break;

        case EntryExitPhase::OPEN_AND_STEP_OUT: {
            stageTimerSec_ += dt;
            const double t = std::min(1.0, stageTimerSec_ / kExitDurationSec);
            charPos_ = hermiteBlend(seatFoot, exitTargetGroundPos_, t);
            const Vec3d exitEye{exitTargetGroundPos_.x, exitTargetGroundPos_.y + 1.68, exitTargetGroundPos_.z};
            camEyePos_ = hermiteBlend(seatEye, exitEye, t);
            if (stageTimerSec_ >= kExitDurationSec) {
                phase_ = EntryExitPhase::ON_FOOT;
                stageTimerSec_ = 0.0;
                charPos_ = exitTargetGroundPos_;
                camEyePos_ = exitEye;
                if (activeClass_ != FleetVehicleClass::MOTORCYCLE) {
                    doors.closeAllDoors();
                }
            }
            break;
        }
    }
}

} // namespace gwts
