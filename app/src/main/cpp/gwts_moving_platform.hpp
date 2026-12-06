#pragma once

#include <cstdint>
#include <vector>

namespace gwts {

struct WalkablePlatform {
    int32_t bodyId = -1;
    double centerX = 0.0;
    double centerY = 0.0;
    double centerZ = 0.0;
    double yawRad = 0.0;
    float halfWidthX = 4.0f;
    float halfLengthZ = 10.0f;
    float deckTopOffsetY = 0.5f;
    float attachBandY = 1.4f;
};

struct MovingVehicleBumper {
    int32_t vehicleId = -1;
    double centerX = 0.0;
    double centerY = 0.0;
    double centerZ = 0.0;
    double yawRad = 0.0;
    float halfWidthX = 1.05f;
    float halfHeightY = 1.25f;
    float halfLengthZ = 2.4f;
    double velX = 0.0;
    double velZ = 0.0;
};

struct MovingPlatformResult {
    bool isAttached = false;
    int32_t baseBodyId = -1;
    bool detachedThisFrame = false;
    double deckWorldY = 0.0;
    double inheritedDeltaX = 0.0;
    double inheritedDeltaZ = 0.0;
    double inheritedDeltaYawRad = 0.0;
};

struct BumperPushResult {
    bool collided = false;
    int32_t hitVehicleId = -1;
    double impulseVelX = 0.0;
    double impulseVelZ = 0.0;
};

class MovingPlatformTracker {
public:
    void reset();

    MovingPlatformResult update(double& inOutPosX,
                                double& inOutPosY,
                                double& inOutPosZ,
                                double& inOutYawRad,
                                float capsuleRadiusM,
                                const std::vector<WalkablePlatform>& platforms);

    int32_t attachedBodyId() const { return baseBodyId_; }

private:
    int32_t baseBodyId_ = -1;
    double prevPlatX_ = 0.0;
    double prevPlatY_ = 0.0;
    double prevPlatZ_ = 0.0;
    double prevPlatYawRad_ = 0.0;
};

BumperPushResult depentrateCharacterVsMovingVehicles(double prevX, double prevZ,
                                                      double& inOutX, double& inOutY, double& inOutZ,
                                                      float capsuleRadiusM, float capsuleHeightM,
                                                      const std::vector<MovingVehicleBumper>& vehicles);

} // namespace gwts
