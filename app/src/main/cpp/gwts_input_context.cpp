#include "gwts_input_context.hpp"
#include <algorithm>
#include <cmath>

namespace gwts {

void ControlSettings::clamp() {
    steeringSensitivity    = std::clamp(steeringSensitivity, 0.2, 2.5);
    steeringNonLinearity   = std::clamp(steeringNonLinearity, 1.0, 3.0);
    deadzone               = std::clamp(deadzone, 0.0, 0.25);
    autoCenterSpeed        = std::clamp(autoCenterSpeed, 0.5, 3.0);
    walkCamLookSensitivity = std::clamp(walkCamLookSensitivity, 0.2, 2.5);
    tiltMaxAngleRad        = std::clamp(tiltMaxAngleRad, 0.15, 1.05);
}

double InputMapper::evaluateSteeringCurve(double rawSigned, const ControlSettings& s) {
    ControlSettings clamped = s;
    clamped.clamp();

    const double absRaw = std::abs(rawSigned);
    if (absRaw <= clamped.deadzone) {
        return 0.0;
    }

    const double span = std::max(1e-4, 1.0 - clamped.deadzone);
    const double u = std::clamp((absRaw - clamped.deadzone) / span, 0.0, 1.0);
    const double nonLin = std::pow(u, clamped.steeringNonLinearity);
    const double signedVal = (rawSigned >= 0.0 ? 1.0 : -1.0) * nonLin * clamped.steeringSensitivity;
    return std::clamp(signedVal, -1.0, 1.0);
}

void InputMapper::cycleSteeringMode() {
    if (settings_.steeringInputMode == SteeringInputMode::TILT) {
        settings_.steeringInputMode = SteeringInputMode::BUTTONS;
    } else if (settings_.steeringInputMode == SteeringInputMode::BUTTONS) {
        settings_.steeringInputMode = SteeringInputMode::JOYSTICK;
    } else {
        settings_.steeringInputMode = SteeringInputMode::TILT;
    }
    buttonSteerRamp_ = 0.0;
}

void InputMapper::setSteeringMode(SteeringInputMode mode) {
    settings_.steeringInputMode = mode;
    buttonSteerRamp_ = 0.0;
}

void InputMapper::calibrateTiltZero(double currentRollRad) {
    settings_.tiltCalibrationOffsetRad = std::clamp(currentRollRad, -0.8, 0.8);
}

MappedControlOutput InputMapper::update(const RawInputFrame& raw, double dtSec) {
    settings_.clamp();
    const double dt = std::max(0.0, dtSec);

    MappedControlOutput out{};
    out.activeContext = context_;
    out.activeSteerMode = settings_.steeringInputMode;

    // 1. Resolve raw steering axis from active SteeringInputMode
    double rawSteer = 0.0;
    if (context_ == InputContextKind::ON_FOOT) {
        rawSteer = std::clamp(raw.joystickX, -1.0, 1.0);
    } else {
        switch (settings_.steeringInputMode) {
            case SteeringInputMode::TILT: {
                const double relRoll = raw.tiltRollRad - settings_.tiltCalibrationOffsetRad;
                rawSteer = std::clamp(relRoll / settings_.tiltMaxAngleRad, -1.0, 1.0);
                break;
            }
            case SteeringInputMode::BUTTONS: {
                const double btnDir = (raw.rightSteerBtnHeld ? 1.0 : 0.0) - (raw.leftSteerBtnHeld ? 1.0 : 0.0);
                if (btnDir != 0.0) {
                    buttonSteerRamp_ = std::clamp(buttonSteerRamp_ + btnDir * dt * 5.5, -1.0, 1.0);
                } else {
                    const double decay = settings_.autoCenterSpeed * 2.0 * dt;
                    if (std::abs(buttonSteerRamp_) <= decay) buttonSteerRamp_ = 0.0;
                    else buttonSteerRamp_ -= (buttonSteerRamp_ > 0.0 ? decay : -decay);
                }
                rawSteer = buttonSteerRamp_;
                break;
            }
            case SteeringInputMode::JOYSTICK:
                rawSteer = std::clamp(raw.joystickX, -1.0, 1.0);
                break;
            case SteeringInputMode::WHEEL:
                rawSteer = std::clamp(raw.wheelNormX, -1.0, 1.0);
                break;
            case SteeringInputMode::GAMEPAD:
                rawSteer = std::clamp(raw.gamepadSteerX, -1.0, 1.0);
                break;
        }
    }

    // Also allow explicit Left/Right steer buttons as manual override in Joystick mode if pressed simultaneously
    if (context_ != InputContextKind::ON_FOOT && settings_.steeringInputMode == SteeringInputMode::JOYSTICK &&
        (raw.leftSteerBtnHeld || raw.rightSteerBtnHeld) && std::abs(raw.joystickX) < 0.05) {
        rawSteer = (raw.rightSteerBtnHeld ? 1.0 : 0.0) - (raw.leftSteerBtnHeld ? 1.0 : 0.0);
    }

    // 2. Apply ETS2 deadzone + non-linearity + sensitivity + auto-center return
    const double targetSteer = evaluateSteeringCurve(rawSteer, settings_);
    if (std::abs(rawSteer) <= settings_.deadzone) {
        const double centerStep = settings_.autoCenterSpeed * dt;
        if (std::abs(filteredSteer_) <= centerStep) filteredSteer_ = 0.0;
        else filteredSteer_ -= (filteredSteer_ > 0.0 ? centerStep : -centerStep);
    } else {
        const double trackAlpha = std::min(1.0, dt * (12.0 + settings_.steeringSensitivity * 6.0));
        filteredSteer_ = filteredSteer_ + (targetSteer - filteredSteer_) * trackAlpha;
    }
    out.steerNormalized = std::clamp(filteredSteer_, -1.0, 1.0);

    // 3. Strictly isolated Accelerator & Brake pedal channels (pressing Brake NEVER sets throttle, and vice versa)
    const double reqAccel = std::clamp(raw.accelPedalHeld ? 1.0 : raw.accelAnalog01, 0.0, 1.0);
    const double reqBrake = std::clamp(raw.brakePedalHeld ? 1.0 : raw.brakeAnalog01, 0.0, 1.0);

    const double pedalUpRate   = dt * 6.5;
    const double pedalDownRate = dt * 10.0;
    if (reqAccel > filteredAccel_) filteredAccel_ = std::min(reqAccel, filteredAccel_ + pedalUpRate);
    else                           filteredAccel_ = std::max(reqAccel, filteredAccel_ - pedalDownRate);

    if (reqBrake > filteredBrake_) filteredBrake_ = std::min(reqBrake, filteredBrake_ + pedalUpRate);
    else                           filteredBrake_ = std::max(reqBrake, filteredBrake_ - pedalDownRate);

    if (context_ == InputContextKind::ON_FOOT) {
        out.walkForward = std::clamp(raw.joystickY, -1.0, 1.0);
        out.walkStrafe  = std::clamp(raw.joystickX, -1.0, 1.0);
        out.throttle01 = 0.0;
        out.brake01 = 0.0;
    } else {
        out.throttle01 = filteredAccel_;
        out.brake01    = filteredBrake_;
    }

    // 4. Camera Look sensitivity & Invert Y
    out.camLookYawDelta   = raw.lookDeltaX * settings_.walkCamLookSensitivity;
    out.camLookPitchDelta = raw.lookDeltaY * settings_.walkCamLookSensitivity * (settings_.invertYAxis ? -1.0 : 1.0);

    return out;
}

const char* steeringModeShortLabel(SteeringInputMode mode) {
    switch (mode) {
        case SteeringInputMode::TILT:     return "TILT";
        case SteeringInputMode::BUTTONS:  return "BUTTONS";
        case SteeringInputMode::JOYSTICK: return "JOYSTICK";
        case SteeringInputMode::WHEEL:    return "WHEEL";
        case SteeringInputMode::GAMEPAD:  return "GAMEPAD";
    }
    return "JOYSTICK";
}

const char* inputContextLabel(InputContextKind ctx) {
    switch (ctx) {
        case InputContextKind::ON_FOOT:    return "ON FOOT";
        case InputContextKind::TRUCK:      return "SEMI TRUCK";
        case InputContextKind::CAR_VAN:    return "CAR / VAN";
        case InputContextKind::BUS:        return "CITY BUS";
        case InputContextKind::MOTORCYCLE: return "MOTO";
        case InputContextKind::TRAIN:      return "RAIL TRAIN";
        case InputContextKind::SHIP:       return "FERRY SHIP";
        case InputContextKind::AIRPLANE:   return "TURBOPROP";
    }
    return "SEMI TRUCK";
}

} // namespace gwts
