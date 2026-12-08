#include "gwts_powertrain.hpp"
#include <algorithm>
#include <cmath>

namespace gwts {

PowertrainProfile PowertrainSystem::getProfile(PowertrainClass klass) {
    PowertrainProfile p{};
    p.klass = klass;
    switch (klass) {
        case PowertrainClass::SCANIA_V8_730HP:
            p.idleRpm = 600.0; p.redlineRpm = 2200.0;
            p.peakTorqueNm = 3600.0; p.peakTorqueRpmLow = 1000.0; p.peakTorqueRpmHigh = 1480.0;
            p.finalDriveRatio = 3.02; p.reverseRatio = -10.78;
            p.engineInertiaKgM2 = 3.2; p.engineBrakeFactor = 0.22;
            p.forwardGearCount = 12;
            p.gearRatios = {11.32, 9.16, 7.19, 5.82, 4.63, 3.75, 3.02, 2.44, 1.92, 1.52, 1.21, 0.96};
            p.upshiftRpm = 1750.0; p.downshiftRpm = 1080.0; p.hasTurbo = true;
            break;
        case PowertrainClass::VAN_DIESEL_150HP:
            p.idleRpm = 750.0; p.redlineRpm = 4500.0;
            p.peakTorqueNm = 460.0; p.peakTorqueRpmLow = 1550.0; p.peakTorqueRpmHigh = 2850.0;
            p.finalDriveRatio = 3.73; p.reverseRatio = -4.20;
            p.engineInertiaKgM2 = 0.65; p.engineBrakeFactor = 0.16;
            p.forwardGearCount = 6;
            p.gearRatios = {4.72, 2.78, 1.82, 1.32, 1.00, 0.79, 0.79, 0.79, 0.79, 0.79, 0.79, 0.79};
            p.upshiftRpm = 3500.0; p.downshiftRpm = 1600.0; p.hasTurbo = true;
            break;
        case PowertrainClass::SEDAN_TURBO_260HP:
            p.idleRpm = 800.0; p.redlineRpm = 6500.0;
            p.peakTorqueNm = 420.0; p.peakTorqueRpmLow = 2000.0; p.peakTorqueRpmHigh = 4400.0;
            p.finalDriveRatio = 3.42; p.reverseRatio = -3.80;
            p.engineInertiaKgM2 = 0.35; p.engineBrakeFactor = 0.14;
            p.forwardGearCount = 7;
            p.gearRatios = {4.38, 2.86, 1.92, 1.37, 1.00, 0.82, 0.68, 0.68, 0.68, 0.68, 0.68, 0.68};
            p.upshiftRpm = 5300.0; p.downshiftRpm = 1900.0; p.hasTurbo = true;
            break;
        case PowertrainClass::BUS_360HP:
            p.idleRpm = 600.0; p.redlineRpm = 2400.0;
            p.peakTorqueNm = 1980.0; p.peakTorqueRpmLow = 1050.0; p.peakTorqueRpmHigh = 1600.0;
            p.finalDriveRatio = 3.90; p.reverseRatio = -6.20;
            p.engineInertiaKgM2 = 2.4; p.engineBrakeFactor = 0.20;
            p.forwardGearCount = 6;
            p.gearRatios = {5.95, 3.88, 2.58, 1.74, 1.20, 0.85, 0.85, 0.85, 0.85, 0.85, 0.85, 0.85};
            p.upshiftRpm = 2020.0; p.downshiftRpm = 1220.0; p.hasTurbo = true;
            break;
        case PowertrainClass::MOTO_140HP:
            p.idleRpm = 1150.0; p.redlineRpm = 11500.0;
            p.peakTorqueNm = 128.0; p.peakTorqueRpmLow = 5800.0; p.peakTorqueRpmHigh = 9200.0;
            p.finalDriveRatio = 2.45; p.reverseRatio = 0.0;
            p.engineInertiaKgM2 = 0.12; p.engineBrakeFactor = 0.12;
            p.forwardGearCount = 6;
            p.gearRatios = {2.75, 2.05, 1.64, 1.38, 1.21, 1.08, 1.08, 1.08, 1.08, 1.08, 1.08, 1.08};
            p.upshiftRpm = 9400.0; p.downshiftRpm = 3800.0; p.hasTurbo = false;
            break;
    }
    return p;
}

double PowertrainSystem::sampleEngineTorqueNm(const PowertrainProfile& prof, double rpm, double turboBoost01) {
    if (rpm > prof.redlineRpm) return 0.0;
    const double r = std::clamp(rpm, prof.idleRpm * 0.7, prof.redlineRpm);
    double normCurve = 1.0;
    if (r < prof.peakTorqueRpmLow) {
        const double t = std::clamp((r - prof.idleRpm) / std::max(1.0, prof.peakTorqueRpmLow - prof.idleRpm), 0.0, 1.0);
        normCurve = 0.45 + 0.55 * t;
    } else if (r > prof.peakTorqueRpmHigh) {
        const double t = std::clamp((r - prof.peakTorqueRpmHigh) / std::max(1.0, prof.redlineRpm - prof.peakTorqueRpmHigh), 0.0, 1.0);
        normCurve = 1.0 - 0.34 * t * t;
    }
    const double boostMul = prof.hasTurbo ? (0.76 + 0.24 * std::clamp(turboBoost01, 0.0, 1.0)) : 1.0;
    return prof.peakTorqueNm * normCurve * boostMul;
}

bool PowertrainSystem::isTransmissionAllowed(PowertrainClass klass, TransmissionMode mode) {
    if (klass == PowertrainClass::SCANIA_V8_730HP || klass == PowertrainClass::BUS_360HP) {
        return mode != TransmissionMode::SIMPLE_AUTO;
    }
    return true;
}

TransmissionMode PowertrainSystem::sanitizeModeForClass(PowertrainClass klass, TransmissionMode mode) {
    if (isTransmissionAllowed(klass, mode)) return mode;
    return TransmissionMode::REAL_AUTO;
}

TransmissionMode PowertrainSystem::cycleModeForClass(PowertrainClass klass, TransmissionMode current) {
    int idx = static_cast<int>(sanitizeModeForClass(klass, current));
    for (int step = 1; step <= 4; ++step) {
        const TransmissionMode cand = static_cast<TransmissionMode>((idx + step) % 4);
        if (isTransmissionAllowed(klass, cand)) return cand;
    }
    return TransmissionMode::REAL_AUTO;
}

const char* PowertrainSystem::modeShortLabel(TransmissionMode mode) {
    switch (mode) {
        case TransmissionMode::REAL_AUTO:          return "R-AUTO";
        case TransmissionMode::SIMPLE_AUTO:        return "AUTO";
        case TransmissionMode::SEQUENTIAL:         return "SEQ";
        case TransmissionMode::MANUAL_12_SPLITTER: return "MANUAL";
    }
    return "R-AUTO";
}

bool PowertrainSystem::requestSelector(PowertrainState& state, GearSelector target, double vehicleSpeedMps) {
    state.reverseInterlockBlocked = false;
    if ((state.selector == GearSelector::DRIVE && target == GearSelector::REVERSE) ||
        (state.selector == GearSelector::REVERSE && target == GearSelector::DRIVE)) {
        if (std::abs(vehicleSpeedMps) >= 1.2) {
            state.reverseInterlockBlocked = true;
            return false;
        }
    }
    state.selector = target;
    if (target == GearSelector::DRIVE && state.currentGear <= 0) state.currentGear = 1;
    else if (target == GearSelector::REVERSE) state.currentGear = -1;
    else if (target == GearSelector::NEUTRAL || target == GearSelector::PARK) state.currentGear = 0;
    return true;
}

void PowertrainSystem::shiftUp(PowertrainState& state, const PowertrainProfile& prof) {
    if (state.selector != GearSelector::DRIVE) return;
    if (state.currentGear < prof.forwardGearCount) state.currentGear++;
}

void PowertrainSystem::shiftDown(PowertrainState& state, const PowertrainProfile& prof) {
    (void)prof;
    if (state.selector != GearSelector::DRIVE) return;
    if (state.currentGear > 1) state.currentGear--;
}

void PowertrainSystem::update(const PowertrainProfile& prof,
                              PowertrainState& state,
                              double throttle01,
                              double avgDrivenWheelOmega,
                              double vehicleSpeedMps,
                              double dtSec,
                              double roadGradeSin,
                              double vehicleMassKg) {
    state.mode = sanitizeModeForClass(prof.klass, state.mode);
    const double thr = std::clamp(throttle01, 0.0, 1.0);
    state.shiftCooldownSec = std::max(0.0, state.shiftCooldownSec - dtSec);

    // Turbo boost spool dynamics
    const double targetBoost = (prof.hasTurbo && state.engineRpm > prof.idleRpm * 1.25) ? thr : 0.0;
    state.turboBoostBar += (targetBoost * 1.8 - state.turboBoostBar) * std::min(1.0, dtSec * 3.8);

    // Neutral or Park: Engine revs freely against internal flywheel inertia with strictly ZERO wheel torque!
    if (state.selector == GearSelector::NEUTRAL || state.selector == GearSelector::PARK || state.currentGear == 0) {
        state.clutchEngagement = 0.0;
        state.wheelDriveTorqueNm = 0.0;
        state.engineBrakeTorqueNm = 0.0;
        const double freeAccel = (thr * 3200.0 - (state.engineRpm - prof.idleRpm) * 0.45);
        state.engineRpm = std::clamp(state.engineRpm + freeAccel * dtSec, prof.idleRpm, prof.redlineRpm);
        return;
    }

    const double gearRatio = (state.selector == GearSelector::REVERSE)
        ? prof.reverseRatio
        : prof.gearRatios[std::clamp(state.currentGear - 1, 0, prof.forwardGearCount - 1)];
    const double totalRatio = gearRatio * prof.finalDriveRatio;

    // Wheel-coupled engine RPM & torque-converter/heavy-clutch launch assist (prevents uphill 0 km/h stalls)
    const double speedAbs = std::abs(vehicleSpeedMps);
    const double wheelSideRpm = std::abs(avgDrivenWheelOmega * totalRatio) * (60.0 / 6.283185307179586);
    const double launchBlend = std::clamp(0.78 + 0.22 * (speedAbs / 3.5), 0.78, 1.0);
    const double hillGrade = std::clamp(roadGradeSin, -0.15, 0.25);
    const bool heavyOrHill = (hillGrade > 0.020) || (vehicleMassKg > 22000.0);
    const double converterTorqueMul = (thr > 0.04)
        ? (1.0 + (0.50 + std::max(0.0, hillGrade) * 1.4) * (1.0 - std::clamp(speedAbs / 6.5, 0.0, 1.0)))
        : 1.0;
    if (state.mode == TransmissionMode::MANUAL_12_SPLITTER && thr < 0.04 && wheelSideRpm < prof.idleRpm * 0.72) {
        // Auto-clutch slip near idle so manual gearbox stays in user-selected gear without stalling
        state.clutchEngagement = 0.14;
    } else {
        state.clutchEngagement = (thr > 0.02 || speedAbs > 2.0) ? launchBlend : 0.42;
    }

    const double rpmSpan = std::max(800.0, prof.redlineRpm - prof.idleRpm);
    const double launchSpoolBoost = (1.0 - std::clamp(speedAbs / 6.0, 0.0, 1.0)) * (rpmSpan * 0.28);
    const double targetRpm = std::max(prof.idleRpm + thr * (rpmSpan * 0.65 + launchSpoolBoost), wheelSideRpm);
    state.engineRpm += (std::clamp(targetRpm, prof.idleRpm, prof.redlineRpm) - state.engineRpm) * std::min(1.0, dtSec * 8.5);

    const double gradeBoostFrac = std::clamp(hillGrade * 1.45 + (vehicleMassKg > 22000.0 ? std::clamp((vehicleMassKg - 22000.0) / 22000.0, 0.0, 1.0) * 0.06 : 0.0), 0.0, 0.24);
    const double effUpshiftCap = prof.redlineRpm * 0.94;
    const double hillUpshiftRpm = std::min(effUpshiftCap, prof.upshiftRpm * (1.0 + gradeBoostFrac));
    const double hillDownshiftRpm = std::min(hillUpshiftRpm * 0.80, prof.downshiftRpm * (1.0 + gradeBoostFrac * 1.15));

    if (state.selector == GearSelector::DRIVE && state.shiftCooldownSec <= 0.0) {
        if (state.mode == TransmissionMode::REAL_AUTO) {
            // Load-aware real automatic truck/bus/car transmission (holds lower gears on climbs, skip-shifts only when flat/light)
            const double dynUpshift = std::min(effUpshiftCap, hillUpshiftRpm * (0.88 + 0.14 * thr));
            const double dynDownshift = hillDownshiftRpm * (0.94 + 0.14 * thr);
            if (state.engineRpm > dynUpshift && state.currentGear < prof.forwardGearCount && speedAbs > 2.2) {
                const int32_t step = (!heavyOrHill && prof.forwardGearCount >= 10 && thr < 0.44 && state.currentGear <= prof.forwardGearCount - 3) ? 2 : 1;
                state.currentGear = std::min(prof.forwardGearCount, state.currentGear + step);
                state.shiftCooldownSec = 0.42;
            } else if ((state.engineRpm < dynDownshift && thr > 0.16 && state.currentGear > 1) ||
                       (speedAbs < 2.2 && thr > 0.10 && state.currentGear > 1)) {
                state.currentGear--;
                state.shiftCooldownSec = 0.32;
            } else if (wheelSideRpm < prof.idleRpm * 0.95 && state.currentGear > 1 && thr < 0.10) {
                state.currentGear--;
                state.shiftCooldownSec = 0.30;
            }
        } else if (state.mode == TransmissionMode::SIMPLE_AUTO) {
            if (state.engineRpm > hillUpshiftRpm && state.currentGear < prof.forwardGearCount && speedAbs > 2.2) {
                state.currentGear++;
                state.shiftCooldownSec = 0.35;
            } else if ((state.engineRpm < hillDownshiftRpm && thr > 0.16 && state.currentGear > 1) ||
                       (speedAbs < 2.2 && thr > 0.10 && state.currentGear > 1)) {
                state.currentGear--;
                state.shiftCooldownSec = 0.30;
            } else if (wheelSideRpm < prof.idleRpm * 0.95 && state.currentGear > 1 && thr < 0.10) {
                state.currentGear--;
                state.shiftCooldownSec = 0.28;
            }
        } else if (state.mode == TransmissionMode::SEQUENTIAL) {
            // Sequential: never auto-upshifts; only protects from low-speed coasting stall
            if (wheelSideRpm < prof.idleRpm * 0.78 && state.currentGear > 1 && thr < 0.12) {
                state.currentGear--;
                state.shiftCooldownSec = 0.35;
            }
        }
        // MANUAL_12_SPLITTER: strictly manual +/- via driver input
    }

    const double engTq = sampleEngineTorqueNm(prof, state.engineRpm, state.turboBoostBar / 1.8);
    // Realistic automatic idle-creep when off-throttle below ~2 m/s (disabled in Manual/Sequential)
    double effThr = thr;
    if ((state.mode == TransmissionMode::REAL_AUTO || state.mode == TransmissionMode::SIMPLE_AUTO) &&
        effThr < 0.01 && speedAbs < 2.2) {
        effThr = 0.12;
    }
    // Apply driveline mechanical efficiency (90%) + torque-converter launch multiplication
    state.wheelDriveTorqueNm = engTq * effThr * totalRatio * state.clutchEngagement * converterTorqueMul * 0.90;
    // Closed-throttle engine compression braking torque
    state.engineBrakeTorqueNm = (thr < 0.03)
        ? prof.peakTorqueNm * prof.engineBrakeFactor * std::abs(totalRatio) * ((state.engineRpm - prof.idleRpm) / std::max(1.0, prof.redlineRpm - prof.idleRpm))
        : 0.0;
}

} // namespace gwts
