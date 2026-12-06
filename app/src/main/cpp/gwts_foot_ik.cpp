#include "gwts_foot_ik.hpp"
#include <algorithm>
#include <cmath>

namespace gwts {

namespace {

void solveTwoBoneLeg(float targetDropM, float groundPitchRad, float l1, float l2,
                     float& outHip, float& outKnee, float& outAnkle) {
    const float maxReach = l1 + l2 - 0.004f;
    const float minReach = 0.25f;
    const float d = std::clamp(targetDropM, minReach, maxReach);

    // Law of cosines for hip flexion & knee bend angle
    const float cosHip = std::clamp((l1 * l1 + d * d - l2 * l2) / (2.0f * l1 * d), -1.0f, 1.0f);
    const float cosKnee = std::clamp((l1 * l1 + l2 * l2 - d * d) / (2.0f * l1 * l2), -1.0f, 1.0f);
    const float hipFlex = std::acos(cosHip);
    const float interiorKnee = std::acos(cosKnee);

    outHip = hipFlex;
    outKnee = std::max(0.0f, 3.14159265f - interiorKnee);
    outAnkle = std::clamp(groundPitchRad - (outHip - outKnee * 0.5f) * 0.35f, -0.52f, 0.52f);
}

} // namespace

FootIkResult GwtsFootIK::solveStandingSlope(double charX, double charY, double charZ,
                                            double charYawRad, double cameraDistM,
                                            const ContinentalTerrainWorld& world,
                                            HumanBonePoseOverride& ioPose) {
    FootIkResult res{};
    if (cameraDistM >= kMaxActiveDistM) {
        res.active = false;
        return res;
    }
    res.active = true;

    const double fwdX = std::cos(charYawRad);
    const double fwdZ = -std::sin(charYawRad);
    const double rgtX = -fwdZ;
    const double rgtZ = fwdX;

    const double lx = charX - rgtX * 0.11;
    const double lz = charZ - rgtZ * 0.11;
    const double rx = charX + rgtX * 0.11;
    const double rz = charZ + rgtZ * 0.11;

    GroundHit ghL{}, ghR{};
    world.sampleGroundSurface(lx, lz, charY + 1.4, GroundLayerMask::ALL_SOLID, ghL);
    world.sampleGroundSurface(rx, rz, charY + 1.4, GroundLayerMask::ALL_SOLID, ghR);

    res.leftGroundY = ghL.hit ? ghL.hitY : charY;
    res.rightGroundY = ghR.hit ? ghR.hitY : charY;

    const double dL = std::clamp(res.leftGroundY - charY, -0.45, 0.45);
    const double dR = std::clamp(res.rightGroundY - charY, -0.45, 0.45);
    const double minDelta = std::min(dL, dR);

    res.pelvisDeltaY = static_cast<float>(minDelta);
    const float hipWorldBaseY = static_cast<float>(charY + minDelta) + 0.85f;
    const float targetDropL = hipWorldBaseY - static_cast<float>(res.leftGroundY + kSoleOffsetM);
    const float targetDropR = hipWorldBaseY - static_cast<float>(res.rightGroundY + kSoleOffsetM);

    const float slopeL = ghL.hit ? std::atan2(static_cast<float>(ghL.normalX * fwdX + ghL.normalZ * fwdZ),
                                              std::max(0.1f, ghL.normalY)) : 0.0f;
    const float slopeR = ghR.hit ? std::atan2(static_cast<float>(ghR.normalX * fwdX + ghR.normalZ * fwdZ),
                                              std::max(0.1f, ghR.normalY)) : 0.0f;

    solveTwoBoneLeg(targetDropL, -slopeL, kThighLenM, kShinLenM, res.hipLRad, res.kneeLRad, res.ankleLRad);
    solveTwoBoneLeg(targetDropR, -slopeR, kThighLenM, kShinLenM, res.hipRRad, res.kneeRRad, res.ankleRRad);

    // Exact planted sole world height calibrated to boot sole offset
    const float legReachL = std::sqrt(std::max(0.04f,
        kThighLenM * kThighLenM + kShinLenM * kShinLenM -
        2.0f * kThighLenM * kShinLenM * std::cos(3.14159265f - res.kneeLRad)));
    const float legReachR = std::sqrt(std::max(0.04f,
        kThighLenM * kThighLenM + kShinLenM * kShinLenM -
        2.0f * kThighLenM * kShinLenM * std::cos(3.14159265f - res.kneeRRad)));

    res.leftSoleWorldY = hipWorldBaseY - legReachL - kSoleOffsetM;
    res.rightSoleWorldY = hipWorldBaseY - legReachR - kSoleOffsetM;

    ioPose.pelvisOffsetY = res.pelvisDeltaY;
    ioPose.hipLRad = res.hipLRad;
    ioPose.kneeLRad = res.kneeLRad;
    ioPose.ankleLRad = res.ankleLRad;
    ioPose.hipRRad = res.hipRRad;
    ioPose.kneeRRad = res.kneeRRad;
    ioPose.ankleRRad = res.ankleRRad;
    return res;
}

FootIkResult GwtsFootIK::solveCockpitPedals(float accel01, float brake01, float clutch01,
                                            HumanBonePoseOverride& ioPose) {
    FootIkResult res{};
    res.active = true;
    const float thrAngle = std::clamp(accel01, 0.0f, 1.0f) * 0.24f;
    const float brkAngle = std::clamp(brake01, 0.0f, 1.0f) * 0.28f;
    const float cltAngle = std::clamp(clutch01, 0.0f, 1.0f) * 0.26f;

    res.hipLRad = 1.24f + cltAngle * 0.18f;
    res.kneeLRad = 1.22f - cltAngle * 0.15f;
    res.ankleLRad = 0.08f - cltAngle * 1.05f;

    res.hipRRad = 1.26f + (thrAngle - brkAngle) * 0.14f;
    res.kneeRRad = 1.20f - thrAngle * 0.14f + brkAngle * 0.18f;
    res.ankleRRad = 0.08f - thrAngle * 1.10f + brkAngle * 0.70f;

    ioPose.hipLRad = res.hipLRad;
    ioPose.kneeLRad = res.kneeLRad;
    ioPose.ankleLRad = res.ankleLRad;
    ioPose.hipRRad = res.hipRRad;
    ioPose.kneeRRad = res.kneeRRad;
    ioPose.ankleRRad = res.ankleRRad;
    return res;
}

} // namespace gwts
