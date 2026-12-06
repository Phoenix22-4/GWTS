#include "gwts_hand_ik.hpp"
#include <algorithm>
#include <cmath>

namespace gwts {

CockpitSockets GwtsHandIK::socketsForClass(FleetVehicleClass cls) {
    CockpitSockets s{};
    switch (cls) {
        case FleetVehicleClass::MOTORCYCLE:
            s.wheelCenter = {0.44f, 1.04f, 0.0f};
            s.wheelRadiusM = 0.36f;
            s.isMotorcycle = true;
            break;
        case FleetVehicleClass::EXECUTIVE_SEDAN:
        case FleetVehicleClass::MINIVAN:
            s.wheelCenter = {0.42f, 0.92f, -0.34f};
            s.wheelRadiusM = 0.185f;
            s.shifterKnob = {0.32f, 0.68f, 0.12f};
            break;
        case FleetVehicleClass::CITY_BUS:
            s.wheelCenter = {0.55f, 1.08f, -0.45f};
            s.wheelRadiusM = 0.25f;
            break;
        case FleetVehicleClass::SEMI_TRUCK:
        default:
            s.wheelCenter = {0.58f, 1.15f, -0.35f};
            s.wheelRadiusM = 0.23f;
            s.shifterKnob = {0.35f, 0.78f, 0.18f};
            break;
    }
    return s;
}

HandIkTargetState GwtsHandIK::evaluateDriverHands(FleetVehicleClass cls,
                                                  float steerWheelAngleDeg,
                                                  int32_t currentGear,
                                                  float leanAngleRad,
                                                  double distToCamM,
                                                  double dtSec,
                                                  HumanBonePoseOverride& ioPose) {
    HandIkTargetState out{};
    if (distToCamM >= kMaxActiveDistM) {
        out.active = false;
        return out;
    }
    out.active = true;

    if (lastGear_ == -99) {
        lastGear_ = currentGear;
    } else if (currentGear != lastGear_) {
        lastGear_ = currentGear;
        shiftTimerSec_ = std::max(0.0f, kGearShiftDurationSec - static_cast<float>(dtSec));
    } else if (shiftTimerSec_ > 0.0f) {
        shiftTimerSec_ = std::max(0.0f, shiftTimerSec_ - static_cast<float>(dtSec));
    }

    const CockpitSockets sock = socketsForClass(cls);
    const float steerRad = steerWheelAngleDeg * (3.14159265f / 180.0f);

    if (sock.isMotorcycle) {
        // Attach both hands rigidly to rotated handlebar grips while leaning body inward
        const float barYaw = std::clamp(steerRad * 0.45f, -0.48f, 0.48f);
        const float halfW = sock.wheelRadiusM;
        out.leftHandLocal = {
            sock.wheelCenter.x + std::sin(barYaw) * halfW,
            sock.wheelCenter.y,
            sock.wheelCenter.z - std::cos(barYaw) * halfW
        };
        out.rightHandLocal = {
            sock.wheelCenter.x - std::sin(barYaw) * halfW,
            sock.wheelCenter.y,
            sock.wheelCenter.z + std::cos(barYaw) * halfW
        };
        ioPose.spinePitchRad = 0.28f;
        ioPose.shoulderPitchLRad = 1.05f - barYaw * 0.4f;
        ioPose.shoulderRollLRad = leanAngleRad * 0.55f;
        ioPose.elbowLRad = -0.45f;
        ioPose.shoulderPitchRRad = 1.05f + barYaw * 0.4f;
        ioPose.shoulderRollRRad = leanAngleRad * 0.55f;
        ioPose.elbowRRad = -0.45f;
        return out;
    }

    // 10 o'clock & 2 o'clock rim angles rotated by steerWheelAngleDeg
    float angL = -0.5236f + steerRad;
    float angR =  0.5236f + steerRad;
    if (std::abs(steerWheelAngleDeg) > 135.0f) {
        out.crossoverHandOverHand = true;
        // Hand-over-hand crossover wrap back near upper rim sector
        const float wrap = (steerWheelAngleDeg > 0.0f) ? -2.3562f : 2.3562f;
        if (steerWheelAngleDeg > 135.0f) angR = std::fmod(angR + wrap, 3.14159f);
        else angL = std::fmod(angL + wrap, 3.14159f);
    }

    out.leftHandLocal = {
        sock.wheelCenter.x,
        sock.wheelCenter.y + std::cos(angL) * sock.wheelRadiusM,
        sock.wheelCenter.z + std::sin(angL) * sock.wheelRadiusM
    };
    out.rightHandLocal = {
        sock.wheelCenter.x,
        sock.wheelCenter.y + std::cos(angR) * sock.wheelRadiusM,
        sock.wheelCenter.z + std::sin(angR) * sock.wheelRadiusM
    };

    const float rimLiftL = std::cos(angL) * 0.25f;
    const float rimLiftR = std::cos(angR) * 0.25f;
    ioPose.shoulderPitchLRad = 0.86f + rimLiftL;
    ioPose.shoulderRollLRad = std::sin(angL) * 0.22f;
    ioPose.elbowLRad = -0.62f;

    float shR = 0.86f + rimLiftR;
    float rollR = std::sin(angR) * 0.22f;
    float elbR = -0.62f;

    if (shiftTimerSec_ > 0.0f) {
        out.shiftingGear = true;
        const float u = 1.0f - (shiftTimerSec_ / kGearShiftDurationSec);
        const float bell = std::sin(u * 3.14159265f);
        out.shiftBlend01 = bell;
        out.rightHandLocal = {
            out.rightHandLocal.x * (1.0f - bell) + sock.shifterKnob.x * bell,
            out.rightHandLocal.y * (1.0f - bell) + sock.shifterKnob.y * bell,
            out.rightHandLocal.z * (1.0f - bell) + sock.shifterKnob.z * bell
        };
        shR = shR * (1.0f - bell) + 0.58f * bell;
        rollR = rollR * (1.0f - bell) + 0.28f * bell;
        elbR = elbR * (1.0f - bell) + (-0.35f) * bell;
    }

    ioPose.shoulderPitchRRad = shR;
    ioPose.shoulderRollRRad = rollR;
    ioPose.elbowRRad = elbR;
    return out;
}

void GwtsHandIK::evaluateNozzleOrHandle(bool holdingNozzle, float reachBlend01, HumanBonePoseOverride& ioPose) const {
    if (!holdingNozzle && reachBlend01 <= 0.01f) return;
    const float b = std::clamp(holdingNozzle ? 1.0f : reachBlend01, 0.0f, 1.0f);
    ioPose.shoulderPitchRRad = ioPose.shoulderPitchRRad * (1.0f - b) + 1.05f * b;
    ioPose.elbowRRad = ioPose.elbowRRad * (1.0f - b) + (-0.52f) * b;
}

} // namespace gwts
