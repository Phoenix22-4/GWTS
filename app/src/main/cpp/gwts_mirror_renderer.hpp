#pragma once

#include "gwts_math.hpp"
#include <GLES3/gl3.h>
#include <cstdint>

namespace gwts {

// Task 03.11 — Real-Time Alternate-Frame Planar Wing Mirror Renderer (256x384 per side mirror)
class SideMirrorRenderer {
public:
    static constexpr int kMirrorW = 256;
    static constexpr int kMirrorH = 384;

    SideMirrorRenderer() = default;
    ~SideMirrorRenderer();

    void init();
    void release();

    void setQualityMode(int32_t mode) { qualityMode_ = (mode < 0) ? 0 : ((mode > 2) ? 2 : mode); }
    int32_t qualityMode() const { return qualityMode_; } // 0=Off, 1=30Hz alternating, 2=60Hz alternating

    void setDrivingMode(bool driving) { isDriving_ = driving; }
    bool isActive() const { return isDriving_ && qualityMode_ > 0; }

    // Returns side (-1 = left, +1 = right, or -2 = skip this frame)
    int selectMirrorSideForFrame(int64_t frameIdx) const;
    void computeMirrorViewProj(int side, double playerX, double playerY, double playerZ,
                               double playerYawRad, float outViewProj[16]) const;

    void beginMirrorCapture(int side);
    void invalidateDepthAndEndCapture();

    GLuint colorTexId(int side) const { return (side == 0) ? leftColorTex_ : rightColorTex_; }

private:
    GLuint fboId_ = 0;
    GLuint leftColorTex_ = 0;
    GLuint rightColorTex_ = 0;
    GLuint depthRboId_ = 0;
    int32_t qualityMode_ = 1; // Default 30Hz alternating
    bool isDriving_ = true;
};

} // namespace gwts
