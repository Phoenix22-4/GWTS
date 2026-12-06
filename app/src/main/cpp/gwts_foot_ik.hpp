#pragma once

#include "gwts_character_skin.hpp"
#include "gwts_world.hpp"

namespace gwts {

struct FootIkResult {
    bool active = false;
    double leftGroundY = 0.0;
    double rightGroundY = 0.0;
    double leftSoleWorldY = 0.0;
    double rightSoleWorldY = 0.0;
    float pelvisDeltaY = 0.0f;
    float hipLRad = 0.0f;
    float kneeLRad = 0.0f;
    float ankleLRad = 0.0f;
    float hipRRad = 0.0f;
    float kneeRRad = 0.0f;
    float ankleRRad = 0.0f;
};

class GwtsFootIK {
public:
    static constexpr float kThighLenM = 0.43f;
    static constexpr float kShinLenM = 0.42f;
    static constexpr float kSoleOffsetM = 0.085f;
    static constexpr double kMaxActiveDistM = 35.0;

    static FootIkResult solveStandingSlope(double charX, double charY, double charZ,
                                           double charYawRad, double cameraDistM,
                                           const ContinentalTerrainWorld& world,
                                           HumanBonePoseOverride& ioPose);

    static FootIkResult solveCockpitPedals(float accel01, float brake01, float clutch01,
                                           HumanBonePoseOverride& ioPose);
};

} // namespace gwts
