#pragma once

#include "gwts_interactive_props.hpp"
#include "gwts_math.hpp"
#include "gwts_physics_rb.hpp"
#include "gwts_urban_builder.hpp"
#include "gwts_world.hpp"

namespace gwts {

enum class PlayerGaitMode : int32_t {
    WALK = 0,
    JOG = 1,
    SPRINT = 2
};

struct MoverObstacleContext {
    const UrbanBuilder* urban = nullptr;
    const InteractivePropsSystem* props = nullptr;
    const RigidBody* parkedVehicle = nullptr;
};

struct PlayerMoverState {
    double posX = 0.0;
    double posY = 0.0;
    double posZ = 0.0;
    double velX = 0.0;
    double velY = 0.0;
    double velZ = 0.0;
    double facingYawRad = 0.0;
    float gaitPhase01 = 0.0f;
    float horizSpeedMps = 0.0f;
    bool grounded = true;
    bool slidingSlope = false;
    bool steppedUpCurb = false;
    SurfaceType groundSurface = SurfaceType::ASPHALT_DRY;
    float groundNormal[3] = {0.0f, 1.0f, 0.0f};
};

class GwtsPlayerMover {
public:
    static constexpr double kCapsuleRadiusM = 0.32;
    static constexpr double kCapsuleHeightM = 1.78;
    static constexpr double kMaxStepUpM = 0.36;
    static constexpr double kSlopeLimitDeg = 48.0;
    static constexpr double kWalkSpeedMps = 1.6;
    static constexpr double kJogSpeedMps = 3.4;
    static constexpr double kSprintSpeedMps = 5.6;

    PlayerMoverState state{};

    void resetAt(double x, double y, double z, double yawRad);

    // Strictly camera-decoupled grounded movement; looking around (orbitYawRad) NEVER spins vehicles!
    void step(double dtSec,
              double inputForward,
              double inputStrafe,
              double cameraOrbitYawRad,
              PlayerGaitMode gait,
              bool jumpPressed,
              const ContinentalTerrainWorld& world,
              const MoverObstacleContext* obstacles = nullptr);

private:
    static void pushOutBoxXZ(double& px, double& pz, double py,
                             const RigidBody& veh, double capsuleRadius);
};

} // namespace gwts
