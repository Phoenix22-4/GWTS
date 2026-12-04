#pragma once

#include "gwts_door_animator.hpp"
#include "gwts_physics_rb.hpp"
#include "gwts_world.hpp"
#include <cstdint>
#include <functional>
#include <string>

namespace gwts {

enum class EntryExitPhase : int32_t {
    ON_FOOT = 0,
    WALK_TO_DOOR = 1,
    STEP_UP_GRAB = 2,
    SIT_AND_CLOSE = 3,
    SEATED = 4,
    OPEN_AND_STEP_OUT = 5
};

struct EntryAnchorSpec {
    FleetVehicleClass vehicleClass = FleetVehicleClass::SEMI_TRUCK;
    Vec3d leftGroundStand{ 2.6, 0.0, -2.15 };
    Vec3d leftStepRung{    2.7, 1.0, -1.45 };
    Vec3d rightGroundStand{2.6, 0.0,  2.15 };
    Vec3d rightStepRung{   2.7, 1.0,  1.45 };
    Vec3d driverSeatEye{   2.8, 2.35, -0.62 };
    std::string leftDoorId = "door_fl";
    std::string rightDoorId = "door_fr";
};

using ObstacleBlockedFn = std::function<bool(double worldX, double worldY, double worldZ, double radiusM)>;

class VehicleEntryExitController {
public:
    static constexpr double kStage1DurationSec = 0.45; // WalkToDoorPoint
    static constexpr double kStage2DurationSec = 0.50; // StepUpGrabHandle
    static constexpr double kStage3DurationSec = 0.45; // SitAndCloseDoor (total = 1.40 s)
    static constexpr double kExitDurationSec   = 0.70; // Open door + step out smoothly

    static EntryAnchorSpec getAnchorSpec(FleetVehicleClass cls);

    void resetOnFoot(double worldX, double worldY, double worldZ, double yawRad);
    void resetSeated(FleetVehicleClass cls, const RigidBody& vehicleBody);

    bool isBusy() const;
    bool isSeated() const { return phase_ == EntryExitPhase::SEATED; }
    bool isOnFoot() const { return phase_ == EntryExitPhase::ON_FOOT; }
    EntryExitPhase phase() const { return phase_; }
    bool usedFallbackRightSide() const { return exitUsedFallbackSide_; }

    // Debounce-locked triggers: returns false if transition already running
    bool beginClimbIn(FleetVehicleClass cls,
                      const RigidBody& vehicleBody,
                      VehicleDoorAnimator& doors,
                      double playerX, double playerY, double playerZ);

    bool beginDisembark(FleetVehicleClass cls,
                        RigidBody& vehicleBody,
                        VehicleDoorAnimator& doors,
                        const ContinentalTerrainWorld& world,
                        const ObstacleBlockedFn& isBlocked = nullptr);

    void update(double dtSec,
                const RigidBody& vehicleBody,
                VehicleDoorAnimator& doors);

    Vec3d characterWorldPos() const { return charPos_; }
    Vec3d cameraEyeWorldPos() const { return camEyePos_; }
    double characterYawRad() const { return charYawRad_; }

private:
    EntryExitPhase phase_ = EntryExitPhase::SEATED;
    FleetVehicleClass activeClass_ = FleetVehicleClass::SEMI_TRUCK;
    EntryAnchorSpec anchor_{};
    double stageTimerSec_ = 0.0;
    Vec3d startWorldPos_{0.0, 0.0, 0.0};
    Vec3d charPos_{0.0, 0.0, 0.0};
    Vec3d camEyePos_{0.0, 0.0, 0.0};
    double charYawRad_ = 0.0;
    bool enterUseRightSide_ = false;
    bool exitUsedFallbackSide_ = false;
    Vec3d exitTargetGroundPos_{0.0, 0.0, 0.0};

    static Vec3d toWorld(const RigidBody& body, const Vec3d& localPt);
    static Vec3d hermiteBlend(const Vec3d& a, const Vec3d& b, double t01);
    static bool isSpotSafe(const ContinentalTerrainWorld& world,
                           const ObstacleBlockedFn& isBlocked,
                           double wx, double refY, double wz,
                           double& outGroundY);
};

} // namespace gwts
