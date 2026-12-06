#pragma once

#include "gwts_character_skin.hpp"
#include "gwts_door_animator.hpp"
#include "gwts_vehicle_registry.hpp"

namespace gwts {

struct CockpitSockets {
    Vec3f wheelCenter{0.58f, 1.15f, -0.35f};
    float wheelRadiusM = 0.22f;
    Vec3f shifterKnob{0.35f, 0.78f, 0.18f};
    Vec3f doorHandle{0.32f, 0.96f, -0.78f};
    Vec3f grabRail{0.48f, 1.22f, -0.75f};
    bool isMotorcycle = false;
};

struct HandIkTargetState {
    bool active = false;
    Vec3f leftHandLocal{};
    Vec3f rightHandLocal{};
    bool shiftingGear = false;
    bool crossoverHandOverHand = false;
    float shiftBlend01 = 0.0f;
};

class GwtsHandIK {
public:
    static constexpr float kGearShiftDurationSec = 0.35f;
    static constexpr double kMaxActiveDistM = 30.0;

    int32_t lastGear_ = -99;
    float shiftTimerSec_ = 0.0f;

    static CockpitSockets socketsForClass(FleetVehicleClass cls);

    HandIkTargetState evaluateDriverHands(FleetVehicleClass cls,
                                          float steerWheelAngleDeg,
                                          int32_t currentGear,
                                          float leanAngleRad,
                                          double distToCamM,
                                          double dtSec,
                                          HumanBonePoseOverride& ioPose);

    void evaluateNozzleOrHandle(bool holdingNozzle, float reachBlend01, HumanBonePoseOverride& ioPose) const;
};

} // namespace gwts
