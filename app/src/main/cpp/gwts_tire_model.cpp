#include "gwts_tire_model.hpp"
#include <algorithm>
#include <cmath>

namespace gwts {

float PacejkaTireModel::effectiveSurfaceMu(SurfaceType surface, TireCompound compound, float blackIceMask) {
    float baseMu = 1.0f;
    switch (surface) {
        case SurfaceType::ASPHALT_DRY:
        case SurfaceType::CONCRETE:
        case SurfaceType::STEEL_DECK:
            baseMu = 1.00f;
            break;
        case SurfaceType::ASPHALT_WET:
        case SurfaceType::COBBLESTONE:
            baseMu = 0.68f;
            break;
        case SurfaceType::GRAVEL:
        case SurfaceType::DIRT:
        case SurfaceType::SOIL:
        case SurfaceType::GRASS:
        case SurfaceType::ROCK:
        case SurfaceType::SEABED:
            baseMu = 0.55f;
            break;
        case SurfaceType::SNOW:
            baseMu = 0.32f;
            break;
        case SurfaceType::BLACK_ICE:
            baseMu = 0.18f;
            break;
        case SurfaceType::WATER:
            baseMu = 0.12f;
            break;
    }

    if (blackIceMask > 0.15f && (surface == SurfaceType::ASPHALT_DRY || surface == SurfaceType::ASPHALT_WET)) {
        const float blend = std::clamp((blackIceMask - 0.15f) / 0.85f, 0.0f, 1.0f);
        baseMu = baseMu * (1.0f - blend) + 0.18f * blend;
    }

    switch (compound) {
        case TireCompound::WINTER_CHAIN:
            if (surface == SurfaceType::SNOW || surface == SurfaceType::BLACK_ICE || blackIceMask > 0.4f) {
                baseMu = std::min(0.65f, baseMu + 0.16f);
            }
            break;
        case TireCompound::ALL_TERRAIN:
            if (surface == SurfaceType::DIRT || surface == SurfaceType::GRAVEL || surface == SurfaceType::GRASS) {
                baseMu = std::min(0.85f, baseMu + 0.08f);
            }
            break;
        case TireCompound::MOTORCYCLE:
            if (surface == SurfaceType::ASPHALT_DRY) baseMu = 1.08f;
            break;
        case TireCompound::PASSENGER:
        case TireCompound::HEAVY_COMMERCIAL:
        case TireCompound::AERO_GEAR:
            break;
    }
    return baseMu;
}

double PacejkaTireModel::magicFormula(double slip, double peakD, double shapeC, double stiffB, double curvE) {
    const double bx = stiffB * slip;
    const double inner = bx - curvE * (bx - std::atan(bx));
    return peakD * std::sin(shapeC * std::atan(inner));
}

TireForceResult PacejkaTireModel::evaluateWheel(const WheelSpec& spec,
                                                WheelState& state,
                                                double wheelSpeedForwardMps,
                                                double wheelSpeedLatMps,
                                                float blackIceMask,
                                                bool parkingBrakeHeld) {
    TireForceResult res{};
    if (!state.inContact || state.normalForceN <= 1.0) {
        state.dustIntensity = 0.0;
        state.snowSprayIntensity = 0.0;
        return res;
    }

    const float mu = effectiveSurfaceMu(state.surfaceType, spec.compound, blackIceMask);
    res.combinedMu = static_cast<double>(mu);
    state.frictionMu = mu;

    const double Fz = state.normalForceN;
    const double maxGripN = mu * Fz;
    const double wheelLinVel = state.wheelOmegaRadS * spec.radiusM;
    const double absV = std::abs(wheelSpeedForwardMps);

    // Slip ratio kappa & slip angle alpha (regularized at low speed)
    const double denomKappa = std::max(1.0, std::max(absV, std::abs(wheelLinVel)));
    const double kappa = std::clamp((wheelLinVel - wheelSpeedForwardMps) / denomKappa, -1.5, 1.5);
    const double alpha = std::atan2(wheelSpeedLatMps, std::max(0.8, absV));
    res.slipRatioKappa = kappa;
    res.slipAngleAlpha = alpha;
    state.slipRatioKappa = kappa;
    state.slipAngleAlpha = alpha;

    // Pacejka coefficients tuned by tire class (crisp steerable cornering without high-speed understeer push)
    const double B_long = (spec.compound == TireCompound::HEAVY_COMMERCIAL) ? 9.5 : 11.5;
    const double B_lat  = (spec.compound == TireCompound::HEAVY_COMMERCIAL) ? 9.2 : 11.4;
    constexpr double C_long = 1.65;
    constexpr double C_lat  = 1.42;
    constexpr double E_val  = 0.92;

    double fLong = magicFormula(kappa, maxGripN, C_long, B_long, E_val);
    double fLat  = -magicFormula(alpha, maxGripN, C_lat, B_lat, E_val) * (spec.isSteerable ? 1.16 : 1.0);

    // Regularized Coulomb static parking blend below < 1.5 m/s so parked vehicles hold still on dry hills,
    // while genuinely sliding on Black-Ice (mu <= 0.20) if parking brake is off!
    if (absV < 1.5) {
        const double staticWeight = 1.0 - std::clamp(absV / 1.5, 0.0, 1.0);
        const double latStatic = std::clamp(-wheelSpeedLatMps * Fz * 0.45, -maxGripN, maxGripN);
        fLat = fLat * (1.0 - staticWeight) + latStatic * staticWeight;
        if (parkingBrakeHeld && spec.hasHandbrake) {
            const double hold = std::clamp(-wheelSpeedForwardMps * Fz * 0.55, -maxGripN, maxGripN);
            fLong = fLong * (1.0 - staticWeight) + hold * staticWeight;
        }
    }

    // Combined slip friction ellipse scaling
    const double totalSq = fLong * fLong + fLat * fLat;
    if (totalSq > maxGripN * maxGripN && totalSq > 1e-6) {
        const double scale = maxGripN / std::sqrt(totalSq);
        fLong *= scale;
        fLat  *= scale;
    }

    res.longForceN = fLong;
    res.latForceN = fLat;

    // Physical Surface FX Triggers: dirt-road dust & snow spray
    const double speedMag = std::sqrt(wheelSpeedForwardMps * wheelSpeedForwardMps + wheelSpeedLatMps * wheelSpeedLatMps);
    const bool isDustySurface = (state.surfaceType == SurfaceType::DIRT ||
                                 state.surfaceType == SurfaceType::GRAVEL ||
                                 state.surfaceType == SurfaceType::SOIL);
    if (isDustySurface && speedMag > 2.5) {
        res.dustIntensity = static_cast<float>(std::clamp((speedMag - 2.5) / 14.0, 0.0, 1.0));
    }
    if (state.surfaceType == SurfaceType::SNOW && speedMag > 2.0) {
        res.snowSprayIntensity = static_cast<float>(std::clamp((speedMag - 2.0) / 12.0, 0.0, 1.0));
    }
    state.dustIntensity = res.dustIntensity;
    state.snowSprayIntensity = res.snowSprayIntensity;

    return res;
}

} // namespace gwts
