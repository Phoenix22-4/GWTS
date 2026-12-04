#pragma once

#include "gwts_moto_damage.hpp"
#include <cstdint>

namespace gwts {

class TourerMotoController {
public:
    static constexpr double kParkTiltDeg = -7.0; // -7 deg left kickstand lean when dismounted

    MotorcycleState motoState{};
    bool hazardLights = false;
    bool highBeam = false;
    double frontBrakeBias = 0.70;
    double rearBrakeBias = 0.30;
    double frontBrakeCommand01 = 0.0;
    double rearBrakeCommand01 = 0.0;
    double riderTorsoShiftRad = 0.0; // Counter-weight torso lean in cockpit/chase
    double forkSteerRad = 0.0;

    float visorDroplets01 = 0.0f;
    double visorWipeCooldownSec = 0.0;

    void setMounted(bool mounted);
    void toggleKickstand(double speedMps);
    void triggerVisorWipe(); // Manual glove wipe

    // Evaluates counter-steer lean, rider IK torso counter-weight shift, kickstand auto-retract on roll-out,
    // front/rear brake split, and helmet rain droplet accumulation.
    void stepMoto(double throttle01,
                  double serviceBrake01,
                  double steerMinus1To1,
                  double speedMps,
                  double yawRateRadS,
                  float rainIntensity,
                  bool inTunnel,
                  double dtSec);
};

} // namespace gwts
