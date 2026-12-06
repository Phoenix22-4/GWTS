#include "gwts_player_mover.hpp"
#include <algorithm>
#include <cmath>

namespace gwts {

void GwtsPlayerMover::resetAt(double x, double y, double z, double yawRad) {
    state.posX = x;
    state.posY = y;
    state.posZ = z;
    state.velX = 0.0;
    state.velY = 0.0;
    state.velZ = 0.0;
    state.facingYawRad = yawRad;
    state.gaitPhase01 = 0.0f;
    state.horizSpeedMps = 0.0f;
    state.grounded = true;
    state.slidingSlope = false;
    state.steppedUpCurb = false;
}

void GwtsPlayerMover::pushOutBoxXZ(double& px, double& pz, double py,
                                   const RigidBody& veh, double capsuleRadius) {
    if (veh.invMass <= 0.0 && veh.halfExtents.x < 0.1) return;
    if (py > veh.pos.y + veh.halfExtents.y + 0.1 ||
        py + kCapsuleHeightM < veh.pos.y - veh.halfExtents.y - 0.1) {
        return;
    }
    const Quatd invQ{-veh.orientation.x, -veh.orientation.y, -veh.orientation.z, veh.orientation.w};
    const Vec3d loc = invQ.rotate({px - veh.pos.x, 0.0, pz - veh.pos.z});
    const double hx = veh.halfExtents.x + capsuleRadius;
    const double hz = veh.halfExtents.z + capsuleRadius;
    if (std::abs(loc.x) < hx && std::abs(loc.z) < hz) {
        const double penX = hx - std::abs(loc.x);
        const double penZ = hz - std::abs(loc.z);
        Vec3d pushLoc{};
        if (penX < penZ) {
            pushLoc.x = (loc.x >= 0.0 ? 1.0 : -1.0) * penX;
        } else {
            pushLoc.z = (loc.z >= 0.0 ? 1.0 : -1.0) * penZ;
        }
        const Vec3d pushWorld = veh.orientation.rotate(pushLoc);
        px += pushWorld.x;
        pz += pushWorld.z;
    }
}

void GwtsPlayerMover::step(double dtSec,
                           double inputForward,
                           double inputStrafe,
                           double cameraOrbitYawRad,
                           PlayerGaitMode gait,
                           bool jumpPressed,
                           const ContinentalTerrainWorld& world,
                           const MoverObstacleContext* obstacles) {
    if (dtSec <= 0.0) return;
    dtSec = std::min(dtSec, 0.05);
    state.steppedUpCurb = false;

    const double maxSpd = (gait == PlayerGaitMode::SPRINT) ? kSprintSpeedMps :
                          (gait == PlayerGaitMode::WALK ? kWalkSpeedMps : kJogSpeedMps);

    const double mag = std::hypot(inputForward, inputStrafe);
    double wishX = 0.0, wishZ = 0.0;
    if (mag > 0.04) {
        const double camFwdX = -std::cos(cameraOrbitYawRad);
        const double camFwdZ = -std::sin(cameraOrbitYawRad);
        const double camRgtX = std::sin(cameraOrbitYawRad);
        const double camRgtZ = -std::cos(cameraOrbitYawRad);
        const double normMag = std::min(1.0, mag);
        const double nx = (camFwdX * inputForward + camRgtX * inputStrafe) / mag;
        const double nz = (camFwdZ * inputForward + camRgtZ * inputStrafe) / mag;
        wishX = nx * maxSpd * normMag;
        wishZ = nz * maxSpd * normMag;

        const double targetYaw = std::atan2(-nz, nx);
        double dyaw = std::fmod(targetYaw - state.facingYawRad + kPi, 2.0 * kPi);
        if (dyaw < 0.0) dyaw += 2.0 * kPi;
        dyaw -= kPi;
        state.facingYawRad += dyaw * std::min(1.0, dtSec * 12.0);
    }

    // Grounded crisp velocity damping (zero ice sliding)
    const double accelRate = state.grounded ? (mag > 0.04 ? 14.0 : 18.0) : 3.5;
    const double blend = std::min(1.0, accelRate * dtSec);
    state.velX += (wishX - state.velX) * blend;
    state.velZ += (wishZ - state.velZ) * blend;
    if (mag <= 0.04 && std::hypot(state.velX, state.velZ) < 0.05) {
        state.velX = 0.0;
        state.velZ = 0.0;
    }

    if (jumpPressed && state.grounded && !state.slidingSlope) {
        state.velY = 4.6;
        state.grounded = false;
    }

    double candX = std::clamp(state.posX + state.velX * dtSec, -31800.0, 31800.0);
    double candZ = std::clamp(state.posZ + state.velZ * dtSec, -31800.0, 31800.0);

    // Collision slide vs buildings, interactive barriers, and parked vehicles (never rotates vehicle!)
    if (obstacles != nullptr) {
        if (obstacles->urban != nullptr) {
            double px = 0.0, pz = 0.0;
            if (obstacles->urban->checkBuildingCollision(candX, state.posY, candZ, kCapsuleRadiusM + 0.08, px, pz)) {
                candX += px;
                candZ += pz;
            }
        }
        if (obstacles->props != nullptr) {
            double px = 0.0, pz = 0.0;
            if (obstacles->props->checkBarrierCollision(candX, state.posY, candZ, kCapsuleRadiusM + 0.08, px, pz)) {
                candX += px;
                candZ += pz;
            }
        }
        if (obstacles->parkedVehicle != nullptr) {
            pushOutBoxXZ(candX, candZ, state.posY, *obstacles->parkedVehicle, kCapsuleRadiusM);
        }
    }

    // Ground surface & 48 deg slope + 0.36m curb step-up check
    GroundHit gh{};
    world.sampleGroundSurface(candX, candZ, state.posY + 2.2, GroundLayerMask::ALL_WITH_WATER, gh);
    const double minNormalY = std::cos(kSlopeLimitDeg * (kPi / 180.0));
    state.slidingSlope = false;

    if (gh.hit) {
        const double stepDeltaY = gh.hitY - state.posY;
        const bool tooDeepWater = (gh.surfaceType == SurfaceType::WATER && gh.waterDepthM > 1.05);
        const bool steepBlocked = (gh.normalY < minNormalY && stepDeltaY > kMaxStepUpM);

        if (tooDeepWater || steepBlocked) {
            // Slide / reject uphill climb beyond 48 deg or deep ocean
            candX = state.posX;
            candZ = state.posZ;
            state.velX *= 0.2;
            state.velZ *= 0.2;
            if (gh.normalY < minNormalY) state.slidingSlope = true;
            world.sampleGroundSurface(candX, candZ, state.posY + 2.0, GroundLayerMask::ALL_WITH_WATER, gh);
        } else if (stepDeltaY > 0.04 && stepDeltaY <= kMaxStepUpM && state.grounded) {
            state.steppedUpCurb = true;
            state.posY = gh.hitY;
            state.velY = 0.0;
        }
    }

    state.posX = candX;
    state.posZ = candZ;

    if (!state.grounded || (gh.hit && gh.hitY < state.posY - 0.12)) {
        state.velY -= 16.5 * dtSec;
        state.posY += state.velY * dtSec;
        if (gh.hit && state.posY <= gh.hitY) {
            state.posY = gh.hitY;
            state.velY = 0.0;
            state.grounded = true;
        }
    } else if (gh.hit) {
        state.posY = gh.hitY;
        state.velY = 0.0;
        state.grounded = true;
        state.groundSurface = gh.surfaceType;
        state.groundNormal[0] = gh.normalX;
        state.groundNormal[1] = gh.normalY;
        state.groundNormal[2] = gh.normalZ;
        if (gh.normalY < minNormalY) {
            state.slidingSlope = true;
            state.velX += static_cast<double>(gh.normalX) * 6.5 * dtSec;
            state.velZ += static_cast<double>(gh.normalZ) * 6.5 * dtSec;
        }
    }

    state.horizSpeedMps = static_cast<float>(std::hypot(state.velX, state.velZ));
    if (state.grounded && state.horizSpeedMps > 0.15f) {
        const float strideLen = (state.horizSpeedMps > 3.8f) ? 2.1f : 1.38f;
        state.gaitPhase01 = std::fmod(state.gaitPhase01 + (state.horizSpeedMps / strideLen) * static_cast<float>(dtSec), 1.0f);
    } else {
        state.gaitPhase01 = 0.0f;
    }
}

} // namespace gwts
