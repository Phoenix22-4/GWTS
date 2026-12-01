#pragma once

#include "gwts_math.hpp"
#include <GLES3/gl3.h>
#include <cstdint>

namespace gwts {

class CascadedShadowMap {
public:
    static constexpr int kCascadeCount = 2;
    static constexpr int kCascadeSize = 1024;
    static constexpr int kAtlasWidth = kCascadeSize * kCascadeCount; // 2048
    static constexpr int kAtlasHeight = kCascadeSize;                // 1024

    static constexpr float kCascade0RadiusM = 42.0f;
    static constexpr float kCascade1RadiusM = 210.0f;

    CascadedShadowMap() = default;
    ~CascadedShadowMap();

    void init();
    void release();

    // Computes texel-snapped orthographic light view-projection matrices centered at floating-origin (0,0,0)
    void updateLightMatrices(const float sunDir[3], double camWorldX, double camWorldY, double camWorldZ,
                             float sunElevDeg);

    void beginShadowPass(int cascadeIdx);
    void endShadowPass();
    void bindShadowAtlas(GLuint textureUnit) const;

    const float* cascadeViewProj(int idx) const { return viewProj_[idx]; }
    float shadowStrength() const { return shadowStrength_; }
    GLuint depthTexId() const { return depthTexId_; }

    // Helper exposed for unit tests verifying zero shadow swimming under rotation/translation
    static void computeTexelSnappedOrtho(const float lightDir[3], double centerX, double centerY, double centerZ,
                                         float radiusM, int texSize, float outViewProj[16], float* outTexelWorldSize = nullptr);

private:
    GLuint fboId_ = 0;
    GLuint depthTexId_ = 0;
    float viewProj_[kCascadeCount][16]{};
    float shadowStrength_ = 1.0f;
};

} // namespace gwts
