#pragma once

#include <cstdint>

namespace gwts {

enum class SteeringInputMode : int32_t {
    TILT = 0,
    BUTTONS = 1,
    JOYSTICK = 2,
    WHEEL = 3,
    GAMEPAD = 4
};

enum class InputContextKind : int32_t {
    ON_FOOT = 0,
    TRUCK = 1,
    CAR_VAN = 2,
    BUS = 3,
    MOTORCYCLE = 4,
    TRAIN = 5,
    SHIP = 6,
    AIRPLANE = 7
};

struct ControlSettings {
    SteeringInputMode steeringInputMode = SteeringInputMode::JOYSTICK;
    double steeringSensitivity = 1.0;    // [0.2 .. 2.5]
    double steeringNonLinearity = 1.22;  // [1.0 .. 3.0]
    double deadzone = 0.08;              // [0.0 .. 0.25]
    double autoCenterSpeed = 2.2;        // [0.5 .. 3.0]
    double walkCamLookSensitivity = 1.0; // [0.2 .. 2.5]
    bool invertYAxis = false;
    bool pedalSwapLeftRight = false;     // Default: steering on left, Throttle+Brake pedals on right; swapped puts pedals left
    double tiltMaxAngleRad = 0.45;       // ~26 deg phone roll for 100% steer
    double tiltCalibrationOffsetRad = 0.0;

    void clamp();
};

struct RawInputFrame {
    // Hardware / Touch raw channels
    bool accelPedalHeld = false;
    double accelAnalog01 = 0.0;      // [0..1] for analog pedal/trigger
    bool brakePedalHeld = false;
    double brakeAnalog01 = 0.0;      // [0..1]
    bool leftSteerBtnHeld = false;
    bool rightSteerBtnHeld = false;
    double joystickX = 0.0;          // [-1..+1] (+right)
    double joystickY = 0.0;          // [-1..+1] (+forward)
    double tiltRollRad = 0.0;        // from Android sensor (positive = tilt right)
    double wheelNormX = 0.0;         // [-1..+1] touch wheel angle
    double gamepadSteerX = 0.0;      // [-1..+1] BT controller stick
    double lookDeltaX = 0.0;
    double lookDeltaY = 0.0;
};

struct MappedControlOutput {
    double steerNormalized = 0.0;    // [-1..+1] (+right turn, -left turn) after deadzone/nonLin/sensitivity/autoCenter
    double throttle01 = 0.0;         // [0..1] STRICTLY from Accelerator (or forward-only walk stick), NEVER brake pedal
    double brake01 = 0.0;            // [0..1] STRICTLY from Brake pedal, NEVER accelerator
    double walkForward = 0.0;        // [-1..+1] On-foot walk forward/back
    double walkStrafe = 0.0;         // [-1..+1] On-foot strafe
    double camLookYawDelta = 0.0;
    double camLookPitchDelta = 0.0;
    InputContextKind activeContext = InputContextKind::TRUCK;
    SteeringInputMode activeSteerMode = SteeringInputMode::JOYSTICK;
};

class InputMapper {
public:
    static double evaluateSteeringCurve(double rawSigned, const ControlSettings& s);

    void setContext(InputContextKind ctx) { context_ = ctx; }
    InputContextKind context() const { return context_; }

    ControlSettings& settingsMutable() { return settings_; }
    const ControlSettings& settings() const { return settings_; }

    void cycleSteeringMode(); // Cycles TILT -> BUTTONS -> JOYSTICK -> TILT
    void setSteeringMode(SteeringInputMode mode);
    void calibrateTiltZero(double currentRollRad);

    MappedControlOutput update(const RawInputFrame& raw, double dtSec);

private:
    ControlSettings settings_{};
    InputContextKind context_ = InputContextKind::TRUCK;
    double filteredSteer_ = 0.0;
    double buttonSteerRamp_ = 0.0;
    double filteredAccel_ = 0.0;
    double filteredBrake_ = 0.0;
};

const char* steeringModeShortLabel(SteeringInputMode mode);
const char* inputContextLabel(InputContextKind ctx);

} // namespace gwts
