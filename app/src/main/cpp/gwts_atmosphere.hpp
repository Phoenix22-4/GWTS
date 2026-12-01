#pragma once

#include <cstdint>

namespace gwts {

enum class WeatherPreset : int32_t {
    CLEAR = 0,
    OVERCAST = 1,
    RAIN = 2,
    DENSE_FOG = 3,
    ALPINE_SNOW = 4,
    STORM = 5
};

struct HeightFogProfile {
    float visibilityKm = 18.0f;
    float baseDensity = 0.00018f;
    float heightFalloff = 0.0022f;
    float fogColor[3] = {0.58f, 0.72f, 0.88f};
    float mieInscatter = 0.38f;
};

class HeightFogSolver {
public:
    static HeightFogProfile profileForWeather(WeatherPreset preset, float sunElevDeg, const float sunColor[3]);

    // Analytic exponential height fog ray integral
    static float computeHeightFogFactor(double camX, double camY, double camZ,
                                        double worldX, double worldY, double worldZ,
                                        float baseDensity, float heightFalloff);

    // Horizon aerial perspective density factor for RHI shader UBO
    static float effectiveDensityAtAltitude(double camAltM, float baseDensity, float heightFalloff);
};

} // namespace gwts
