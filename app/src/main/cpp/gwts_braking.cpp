#include "gwts_braking.hpp"
#include <algorithm>
#include <cmath>

namespace gwts {

void BrakingSystem::setRetarderStage(BrakeSystemState& state, int32_t stage) {
    state.retarderStage = std::clamp(stage, 0, 3);
}

double BrakingSystem::computeWheelOpposingTorqueNm(BrakeSystemState& state,
                                                   const WheelSpec& spec,
                                                   WheelState& wState,
                                                   double serviceBrake01,
                                                   double vehicleSpeedMps,
                                                   bool engineRunning,
                                                   double dtSec,
                                                   bool isPrimaryReservoirTick) {
    const double brk = std::clamp(serviceBrake01, 0.0, 1.0);

    if (isPrimaryReservoirTick) {
        state.absActive = false;
        state.appliedBrakeForceTotalN = 0.0;
        if (brk > 0.15) {
            state.airPressureBar = std::max(0.0f, state.airPressureBar - static_cast<float>(brk * 0.24 * dtSec));
        }
        if (engineRunning) {
            state.airPressureBar = std::min(10.0f, state.airPressureBar + static_cast<float>(0.45 * dtSec));
        }
        state.lowAirWarning = (state.airPressureBar < 5.5f);
        if (state.airPressureBar < 4.5f) {
            state.lowAirEmergencyLock = true;
        } else if (state.airPressureBar >= 5.2f) {
            state.lowAirEmergencyLock = false;
        }
    }

    double torqueCapNm = 0.0;
    const double pressureScale = std::clamp(static_cast<double>(state.airPressureBar) / 7.0, 0.35, 1.0);

    if (brk > 0.01) {
        double absMod = 1.0;
        if (wState.slipRatioKappa < -0.18 && std::abs(vehicleSpeedMps) > 3.0) {
            state.absActive = true;
            absMod = 0.35; // Pulsing release to prevent wheel lockup
        }
        torqueCapNm += state.maxServiceTorqueNm * brk * pressureScale * absMod;
    }

    if ((state.parkingBrake || state.lowAirEmergencyLock) && spec.hasHandbrake) {
        torqueCapNm += state.maxParkingTorqueNm;
    }

    if (state.retarderStage > 0 && spec.isDriven && std::abs(vehicleSpeedMps) > 3.5) {
        const double stageFrac = static_cast<double>(state.retarderStage) / 3.0;
        torqueCapNm += 3200.0 * stageFrac;
    }

    if (torqueCapNm <= 1e-4) return 0.0;

    // Strict directional opposition ONLY — brake NEVER reverses wheel or chassis velocity!
    const double effectiveOmega = (std::abs(wState.wheelOmegaRadS) > 0.02)
        ? wState.wheelOmegaRadS
        : (vehicleSpeedMps / std::max(0.2, spec.radiusM));

    if (std::abs(effectiveOmega) <= 0.005) {
        // Static hold magnitude applied strictly up to zero-velocity rest
        state.appliedBrakeForceTotalN += torqueCapNm / std::max(0.2, spec.radiusM);
        return -std::clamp(effectiveOmega * 2000.0, -torqueCapNm, torqueCapNm);
    }

    // Torque strictly opposes effectiveOmega direction
    const double signedOppTorque = (effectiveOmega > 0.0) ? -torqueCapNm : torqueCapNm;
    state.appliedBrakeForceTotalN += torqueCapNm / std::max(0.2, spec.radiusM);
    return signedOppTorque;
}

} // namespace gwts
