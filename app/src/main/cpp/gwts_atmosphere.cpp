#include "gwts_atmosphere.hpp"
#include <algorithm>
#include <cmath>

namespace gwts {

HeightFogProfile HeightFogSolver::profileForWeather(WeatherPreset preset, float sunElevDeg, const float sunColor[3]) {
    HeightFogProfile p;
    const float dayT = std::clamp((sunElevDeg + 4.0f) / 30.0f, 0.0f, 1.0f);
    const float twilight = std::clamp(1.0f - std::abs(sunElevDeg - 2.0f) / 10.0f, 0.0f, 1.0f);

    float baseR = 0.04f + dayT * 0.54f + twilight * 0.16f * sunColor[0];
    float baseG = 0.06f + dayT * 0.66f + twilight * 0.08f * sunColor[1];
    float baseB = 0.12f + dayT * 0.76f;

    switch (preset) {
        case WeatherPreset::CLEAR:
            p.visibilityKm = 18.0f;
            p.baseDensity = 0.00016f;
            p.heightFalloff = 0.0022f;
            p.mieInscatter = 0.35f;
            break;
        case WeatherPreset::OVERCAST:
            p.visibilityKm = 9.0f;
            p.baseDensity = 0.00038f;
            p.heightFalloff = 0.0018f;
            baseR *= 0.84f; baseG *= 0.86f; baseB *= 0.90f;
            p.mieInscatter = 0.18f;
            break;
        case WeatherPreset::RAIN:
            p.visibilityKm = 4.2f;
            p.baseDensity = 0.00085f;
            p.heightFalloff = 0.0016f;
            baseR = 0.04f + dayT * 0.36f;
            baseG = 0.06f + dayT * 0.42f;
            baseB = 0.10f + dayT * 0.48f;
            p.mieInscatter = 0.14f;
            break;
        case WeatherPreset::DENSE_FOG:
            p.visibilityKm = 0.18f;
            p.baseDensity = 0.00720f;
            p.heightFalloff = 0.0026f;
            baseR = 0.06f + dayT * 0.62f;
            baseG = 0.08f + dayT * 0.66f;
            baseB = 0.12f + dayT * 0.70f;
            p.mieInscatter = 0.45f;
            break;
        case WeatherPreset::ALPINE_SNOW:
            p.visibilityKm = 2.4f;
            p.baseDensity = 0.00125f;
            p.heightFalloff = 0.0011f;
            baseR = 0.07f + dayT * 0.68f;
            baseG = 0.09f + dayT * 0.72f;
            baseB = 0.14f + dayT * 0.78f;
            p.mieInscatter = 0.25f;
            break;
        case WeatherPreset::STORM:
            p.visibilityKm = 1.8f;
            p.baseDensity = 0.00190f;
            p.heightFalloff = 0.0014f;
            baseR = 0.03f + dayT * 0.25f;
            baseG = 0.04f + dayT * 0.29f;
            baseB = 0.07f + dayT * 0.36f;
            p.mieInscatter = 0.10f;
            break;
    }

    p.fogColor[0] = std::clamp(baseR, 0.02f, 0.96f);
    p.fogColor[1] = std::clamp(baseG, 0.03f, 0.96f);
    p.fogColor[2] = std::clamp(baseB, 0.06f, 0.98f);
    return p;
}

float HeightFogSolver::computeHeightFogFactor(double camX, double camY, double camZ,
                                              double worldX, double worldY, double worldZ,
                                              float baseDensity, float heightFalloff) {
    const double dx = worldX - camX;
    const double dy = worldY - camY;
    const double dz = worldZ - camZ;
    const double dist = std::sqrt(dx * dx + dy * dy + dz * dz);
    if (dist < 1e-3) return 0.0f;

    // Valley mist clears cleanly above ~400m altitude
    const double h0 = std::max(0.0, camY);
    const double falloff = std::max(1e-5, static_cast<double>(heightFalloff));
    const double startDens = static_cast<double>(baseDensity) * std::exp(-falloff * h0);
    const double dyFalloff = falloff * dy;
    double fogInt = startDens * dist;
    if (std::abs(dyFalloff) > 1e-4) {
        const double t = (1.0 - std::exp(-dyFalloff)) / dyFalloff;
        fogInt *= std::clamp(t, 0.05, 4.0);
    }
    return static_cast<float>(std::clamp(1.0 - std::exp(-fogInt), 0.0, 0.96));
}

float HeightFogSolver::effectiveDensityAtAltitude(double camAltM, float baseDensity, float heightFalloff) {
    // Keep high-altitude Alpine summits crisp while retaining horizon blend
    const double valleyMask = 0.35 + 0.65 * std::exp(-std::max(0.0, camAltM) * static_cast<double>(heightFalloff) * 0.85);
    return static_cast<float>(static_cast<double>(baseDensity) * valleyMask);
}

} // namespace gwts
