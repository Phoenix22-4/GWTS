#pragma once

#include <GLES3/gl3.h>
#include <cstdint>
#include <vector>

namespace gwts {

class SkyAtmosphereLut {
public:
    static constexpr int kLutW = 128;
    static constexpr int kLutH = 64;

    SkyAtmosphereLut();
    ~SkyAtmosphereLut();

    void init();
    void release();

    // Recomputes CPU 128x64 LUT only when sun direction moves > 0.1 deg or turbidity changes
    bool updateIfNeeded(const float sunDir[3], float turbidity = 1.0f);
    void bindLut(GLuint textureUnit) const;

    // CPU sampling & testing helper (rayDir normalized, returns linear HDR RGB)
    void sampleSkyView(const float rayDir[3], float outRgb[3]) const;
    static void evaluateScattering(const float rayDir[3], const float sunDir[3],
                                   float turbidity, float outRgb[3]);

    GLuint lutTexId() const { return lutTexId_; }
    const std::vector<float>& cpuLutRgba() const { return cpuLut_; }

private:
    GLuint lutTexId_ = 0;
    std::vector<float> cpuLut_;
    float lastSunDir_[3] = {0.0f, 0.0f, 0.0f};
    float lastTurbidity_ = -1.0f;
    bool hasValidLut_ = false;
};

} // namespace gwts
