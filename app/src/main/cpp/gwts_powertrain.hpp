#pragma once

#include <array>
#include <cstdint>

namespace gwts {

enum class PowertrainClass : int32_t {
    SCANIA_V8_730HP = 0,
    VAN_DIESEL_150HP = 1,
    SEDAN_TURBO_260HP = 2,
    BUS_360HP = 3,
    MOTO_140HP = 4
};

enum class TransmissionMode : int32_t {
    REAL_AUTO = 0,
    SIMPLE_AUTO = 1,
    SEQUENTIAL = 2,
    MANUAL_12_SPLITTER = 3
};

enum class GearSelector : int32_t {
    PARK = 0,
    REVERSE = 1,
    NEUTRAL = 2,
    DRIVE = 3
};

struct PowertrainProfile {
    PowertrainClass klass = PowertrainClass::SCANIA_V8_730HP;
    double idleRpm = 600.0;
    double redlineRpm = 2200.0;
    double peakTorqueNm = 3500.0;
    double peakTorqueRpmLow = 1000.0;
    double peakTorqueRpmHigh = 1450.0;
    double finalDriveRatio = 3.08;
    double reverseRatio = -10.78;
    double engineInertiaKgM2 = 2.8;
    double engineBrakeFactor = 0.24;
    int32_t forwardGearCount = 12;
    std::array<double, 12> gearRatios{};
    double upshiftRpm = 1750.0;
    double downshiftRpm = 1050.0;
    bool hasTurbo = true;
};

struct PowertrainState {
    GearSelector selector = GearSelector::DRIVE;
    TransmissionMode mode = TransmissionMode::REAL_AUTO;
    int32_t currentGear = 1; // 1..forwardGearCount when DRIVE, -1 when REVERSE, 0 when NEUTRAL/PARK
    double engineRpm = 600.0;
    double turboBoostBar = 0.0;
    double clutchEngagement = 1.0; // 0..1
    double wheelDriveTorqueNm = 0.0;
    double engineBrakeTorqueNm = 0.0;
    double shiftCooldownSec = 0.0;
    bool reverseInterlockBlocked = false;
};

class PowertrainSystem {
public:
    static PowertrainProfile getProfile(PowertrainClass klass);
    static double sampleEngineTorqueNm(const PowertrainProfile& prof, double rpm, double turboBoost01);

    // Transmission rules:
    //  - Truck/Lorry & Bus: REAL_AUTO, SEQUENTIAL, MANUAL_12_SPLITTER
    //  - Car, Van/Minivan, Moto: all 4 modes including SIMPLE_AUTO
    static bool isTransmissionAllowed(PowertrainClass klass, TransmissionMode mode);
    static TransmissionMode sanitizeModeForClass(PowertrainClass klass, TransmissionMode mode);
    static TransmissionMode cycleModeForClass(PowertrainClass klass, TransmissionMode current);
    static const char* modeShortLabel(TransmissionMode mode);

    // Requests P/R/N/D switch enforcing |speedMps| < 1.2 m/s interlock for D <-> R transitions.
    static bool requestSelector(PowertrainState& state, GearSelector target, double vehicleSpeedMps);
    static void shiftUp(PowertrainState& state, const PowertrainProfile& prof);
    static void shiftDown(PowertrainState& state, const PowertrainProfile& prof);

    static void update(const PowertrainProfile& prof,
                       PowertrainState& state,
                       double throttle01,
                       double avgDrivenWheelOmega,
                       double vehicleSpeedMps,
                       double dtSec,
                       double roadGradeSin = 0.0,
                       double vehicleMassKg = 0.0);
};

} // namespace gwts
