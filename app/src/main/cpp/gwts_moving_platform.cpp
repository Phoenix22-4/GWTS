#include "gwts_moving_platform.hpp"
#include <algorithm>
#include <cmath>

namespace gwts {

namespace {

void worldToLocalXZ(double wx, double wz,
                    double px, double pz, double pyaw,
                    double& outLx, double& outLz) {
    const double dx = wx - px;
    const double dz = wz - pz;
    const double c = std::cos(pyaw);
    const double s = std::sin(pyaw);
    // local right = (c, -s), local forward = (s, c)
    outLx =  dx * c - dz * s;
    outLz =  dx * s + dz * c;
}

void localToWorldXZ(double lx, double lz,
                    double px, double pz, double pyaw,
                    double& outWx, double& outWz) {
    const double c = std::cos(pyaw);
    const double s = std::sin(pyaw);
    outWx = px + lx * c + lz * s;
    outWz = pz - lx * s + lz * c;
}

} // namespace

void MovingPlatformTracker::reset() {
    baseBodyId_ = -1;
    prevPlatX_ = prevPlatY_ = prevPlatZ_ = prevPlatYawRad_ = 0.0;
}

MovingPlatformResult MovingPlatformTracker::update(double& inOutPosX,
                                                   double& inOutPosY,
                                                   double& inOutPosZ,
                                                   double& inOutYawRad,
                                                   float capsuleRadiusM,
                                                   const std::vector<WalkablePlatform>& platforms) {
    MovingPlatformResult res{};

    auto findById = [&](int32_t id) -> const WalkablePlatform* {
        for (const auto& p : platforms) {
            if (p.bodyId == id) return &p;
        }
        return nullptr;
    };

    // 1) If already on a moving platform, inherit its exact rigid-body transform delta first
    if (baseBodyId_ >= 0) {
        const WalkablePlatform* cur = findById(baseBodyId_);
        if (!cur) {
            baseBodyId_ = -1;
            res.detachedThisFrame = true;
            return res;
        }

        // Convert player's current world XY relative to platform's PREVIOUS frame so player local position
        // reflects any walking offset done this frame cleanly before transforming to NEW platform frame.
        double lx = 0.0, lz = 0.0;
        worldToLocalXZ(inOutPosX, inOutPosZ, prevPlatX_, prevPlatZ_, prevPlatYawRad_, lx, lz);

        const double margin = static_cast<double>(capsuleRadiusM) * 0.5;
        const bool insideXZ =
            std::abs(lx) <= static_cast<double>(cur->halfWidthX) + margin &&
            std::abs(lz) <= static_cast<double>(cur->halfLengthZ) + margin;
        const double newDeckY = cur->centerY + static_cast<double>(cur->deckTopOffsetY);
        const bool nearDeckY = std::abs(inOutPosY - newDeckY) <= static_cast<double>(cur->attachBandY);

        if (!insideXZ || !nearDeckY) {
            // Cleanly detach in 1 frame upon stepping off ramp onto solid quay
            baseBodyId_ = -1;
            res.detachedThisFrame = true;
            return res;
        }

        double nextWX = inOutPosX, nextWZ = inOutPosZ;
        localToWorldXZ(lx, lz, cur->centerX, cur->centerZ, cur->yawRad, nextWX, nextWZ);

        const double dYaw = cur->yawRad - prevPlatYawRad_;
        res.inheritedDeltaX = nextWX - inOutPosX;
        res.inheritedDeltaZ = nextWZ - inOutPosZ;
        res.inheritedDeltaYawRad = dYaw;

        inOutPosX = nextWX;
        inOutPosZ = nextWZ;
        inOutPosY = newDeckY;
        inOutYawRad += dYaw;

        prevPlatX_ = cur->centerX;
        prevPlatY_ = cur->centerY;
        prevPlatZ_ = cur->centerZ;
        prevPlatYawRad_ = cur->yawRad;

        res.isAttached = true;
        res.baseBodyId = baseBodyId_;
        res.deckWorldY = newDeckY;
        return res;
    }

    // 2) Not currently attached: check if stepping onto any WALKABLE_VEHICLE platform
    for (const auto& p : platforms) {
        if (p.bodyId < 0) continue;
        double lx = 0.0, lz = 0.0;
        worldToLocalXZ(inOutPosX, inOutPosZ, p.centerX, p.centerZ, p.yawRad, lx, lz);
        const double deckY = p.centerY + static_cast<double>(p.deckTopOffsetY);
        if (std::abs(lx) <= static_cast<double>(p.halfWidthX) &&
            std::abs(lz) <= static_cast<double>(p.halfLengthZ) &&
            inOutPosY >= deckY - 0.65 && inOutPosY <= deckY + static_cast<double>(p.attachBandY)) {
            baseBodyId_ = p.bodyId;
            prevPlatX_ = p.centerX;
            prevPlatY_ = p.centerY;
            prevPlatZ_ = p.centerZ;
            prevPlatYawRad_ = p.yawRad;
            inOutPosY = deckY;
            res.isAttached = true;
            res.baseBodyId = baseBodyId_;
            res.deckWorldY = deckY;
            return res;
        }
    }

    return res;
}

BumperPushResult depentrateCharacterVsMovingVehicles(double prevX, double prevZ,
                                                      double& inOutX, double& inOutY, double& inOutZ,
                                                      float capsuleRadiusM, float capsuleHeightM,
                                                      const std::vector<MovingVehicleBumper>& vehicles) {
    BumperPushResult push{};
    const double r = static_cast<double>(std::max(0.18f, capsuleRadiusM));

    // Sub-step continuous swept check (4 substeps) to prevent high-speed vehicle tunneling
    constexpr int kSubsteps = 4;
    double curX = prevX;
    double curZ = prevZ;
    const double stepDX = (inOutX - prevX) / kSubsteps;
    const double stepDZ = (inOutZ - prevZ) / kSubsteps;

    for (int s = 0; s < kSubsteps; ++s) {
        curX += stepDX;
        curZ += stepDZ;

        for (const auto& v : vehicles) {
            // Vertical overlap check against vehicle body
            const double vBottom = v.centerY - 0.15;
            const double vTop = v.centerY + static_cast<double>(v.halfHeightY) * 2.0;
            if (inOutY + static_cast<double>(capsuleHeightM) < vBottom || inOutY > vTop) {
                continue;
            }

            double lx = 0.0, lz = 0.0;
            worldToLocalXZ(curX, curZ, v.centerX, v.centerZ, v.yawRad, lx, lz);

            const double hx = static_cast<double>(v.halfWidthX);
            const double hz = static_cast<double>(v.halfLengthZ);
            const double cx = std::clamp(lx, -hx, hx);
            const double cz = std::clamp(lz, -hz, hz);
            double dlx = lx - cx;
            double dlz = lz - cz;
            double d2 = dlx * dlx + dlz * dlz;

            if (d2 >= r * r) continue;

            // Inside capsule overlap or deep inside vehicle OBB -> push out along nearest edge
            if (d2 < 1e-8) {
                const double penLeft = std::abs(lx + hx);
                const double penRight = std::abs(hx - lx);
                const double penBack = std::abs(lz + hz);
                const double penFront = std::abs(hz - lz);
                const double minPen = std::min({penLeft, penRight, penBack, penFront});
                if (minPen == penLeft) lx = -hx - r;
                else if (minPen == penRight) lx = hx + r;
                else if (minPen == penBack) lz = -hz - r;
                else lz = hz + r;
            } else {
                const double d = std::sqrt(d2);
                const double pushAmt = r - d;
                lx += (dlx / d) * pushAmt;
                lz += (dlz / d) * pushAmt;
            }

            localToWorldXZ(lx, lz, v.centerX, v.centerZ, v.yawRad, curX, curZ);
            push.collided = true;
            push.hitVehicleId = v.vehicleId;
            push.impulseVelX = v.velX;
            push.impulseVelZ = v.velZ;
        }
    }

    if (push.collided) {
        inOutX = curX;
        inOutZ = curZ;
    }
    return push;
}

} // namespace gwts
