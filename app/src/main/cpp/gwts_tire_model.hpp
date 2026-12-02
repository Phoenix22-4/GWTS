#pragma once

#include "gwts_suspension.hpp"
#include "gwts_world.hpp"

namespace gwts {

struct TireForceResult {
    double longForceN = 0.0;
    double latForceN = 0.0;
    double combinedMu = 1.0;
    double slipRatioKappa = 0.0;
    double slipAngleAlpha = 0.0;
    float dustIntensity = 0.0f;
    float snowSprayIntensity = 0.0f;
};

class PacejkaTireModel {
public:
    static float effectiveSurfaceMu(SurfaceType surface, TireCompound compound, float blackIceMask = 0.0f);

    static double magicFormula(double slip, double peakD, double shapeC, double stiffB, double curvE);

    // Evaluates longitudinal/lateral Pacejka tire forces with low-speed (< 1.5 m/s) static parking friction blend
    // and emits dirt-dust & snow-spray intensity triggers.
    static TireForceResult evaluateWheel(const WheelSpec& spec,
                                         WheelState& state,
                                         double wheelSpeedForwardMps,
                                         double wheelSpeedLatMps,
                                         float blackIceMask,
                                         bool parkingBrakeHeld);
};

} // namespace gwts
