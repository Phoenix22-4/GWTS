#pragma once

#include <GLES3/gl3.h>
#include <cstdint>

namespace gwts {

enum class WiperMode : int32_t {
    OFF = 0,
    INTERMITTENT = 1,
    FAST = 2
};

class WetnessAndWiperSystem {
public:
    static constexpr int kTexSize = 128;

    WetnessAndWiperSystem() = default;
    ~WetnessAndWiperSystem();

    void init();
    void release();

    void setWiperMode(WiperMode m) { wiperMode_ = m; }
    WiperMode wiperMode() const { return wiperMode_; }

    void update(double dtSec, float rainIntensity, float wetness);
    void bindRippleTexture(GLuint textureUnit) const;

    // Clears droplet accumulation inside radial wiper blade sweep [0..1]
    float windshieldDropletMask(float u, float v) const;

    float wiperAngleRad() const { return wiperAngleRad_; }
    float puddleStrength() const { return puddleStrength_; }
    float ripplePhase() const { return ripplePhase_; }
    GLuint rippleTexId() const { return rippleTexId_; }

private:
    GLuint rippleTexId_ = 0;
    WiperMode wiperMode_ = WiperMode::INTERMITTENT;
    double wiperClock_ = 0.0;
    float wiperAngleRad_ = 0.0f;
    float wiperClearBand_ = 0.0f;
    float puddleStrength_ = 0.0f;
    float ripplePhase_ = 0.0f;
};

} // namespace gwts
