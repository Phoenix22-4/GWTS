#pragma once

#include <GLES3/gl3.h>
#include <cstdint>
#include <vector>

namespace gwts {

struct NativeSlateVertex {
    float x, y;
    float u, v;
    float r, g, b, a;
    float mode;              // 0.0 = solid rect, 1.0 = circle/ring, 2.0 = textured glyph
    float innerRadiusRatio;  // inner/outer radius ratio for rings
};

struct HudRect {
    float x = 0.0f;
    float y = 0.0f;
    float w = 0.0f;
    float h = 0.0f;

    bool contains(float px, float py) const {
        return px >= x && px <= (x + w) && py >= y && py <= (y + h);
    }
    float cx() const { return x + w * 0.5f; }
    float cy() const { return y + h * 0.5f; }
};

struct SlateHudLayout {
    float vpW = 2400.0f;
    float vpH = 1080.0f;
    float scale = 2.75f; // dp-to-px effective scale

    float safeLeft = 0.0f;
    float safeTop = 0.0f;
    float safeRight = 0.0f;
    float safeBottom = 0.0f;

    HudRect topLeftBadge;
    HudRect compassTape;

    HudRect pauseBtn;
    HudRect fpsBtn;
    HudRect camBtn;
    HudRect envBtn;
    HudRect statsBtn;
    HudRect mapBtn;

    HudRect profilerCard;
    HudRect fastTravelPanel;
    static constexpr int kFastTravelCount = 7;
    HudRect fastTravelItems[kFastTravelCount];

    HudRect envPanel;
    HudRect envTimeMinusBtn;
    HudRect envTimePlusBtn;
    HudRect envWeatherBtn;
    HudRect envLightsBtn;
    HudRect envMirrorBtn;
    HudRect envWiperBtn;
    HudRect envGradeMinusBtn[4];
    HudRect envGradePlusBtn[4];

    float stickRestX = 240.0f;
    float stickRestY = 840.0f;
    float stickOuterRadius = 180.0f;
    float stickKnobRadius = 76.0f;
    float stickTravelRadius = 150.0f;
    float stickCaptureMaxX = 960.0f;

    HudRect turnLeftBtn;
    HudRect turnRightBtn;
    HudRect zoomBtn;
    HudRect parkingBrakeBtn;
    HudRect retarderBtn;
    HudRect towRecoveryBtn;

    static SlateHudLayout compute(float viewportW, float viewportH, float density,
                                  float insetL, float insetT, float insetR, float insetB);
};

class NativeSlateBatcher {
public:
    static constexpr int kMaxVertices = 16384;

    NativeSlateBatcher();
    ~NativeSlateBatcher();

    void init();
    void release();
    void begin(int32_t viewportW, int32_t viewportH);

    void addRect(float x, float y, float w, float h, float r, float g, float b, float a);
    void addTri(float x0, float y0, float x1, float y1, float x2, float y2, float r, float g, float b, float a);
    void addRoundedRect(float x, float y, float w, float h, float cornerRadius, float r, float g, float b, float a);
    void addCircle(float cx, float cy, float radius, float r, float g, float b, float a, float innerRadius = 0.0f);
    void addLine(float x0, float y0, float x1, float y1, float thickness, float r, float g, float b, float a);
    void addText(float x, float y, float charHeightPx, const char* text,
                 float r, float g, float b, float a, bool centered = false, float boxW = 0.0f);

    void flush(GLuint prog, GLint locViewportSize, GLint locFontTex);

    int32_t vertexCount() const { return static_cast<int32_t>(vertices_.size()); }
    GLuint fontTexId() const { return fontTexId_; }

private:
    GLuint vaoId_ = 0;
    GLuint vboId_ = 0;
    GLuint fontTexId_ = 0;
    int32_t viewportW_ = 1920;
    int32_t viewportH_ = 1080;
    std::vector<NativeSlateVertex> vertices_;

    void createFontAtlasTexture();
    void pushTri(const NativeSlateVertex& v0, const NativeSlateVertex& v1, const NativeSlateVertex& v2);
    void pushQuad(const NativeSlateVertex& v0, const NativeSlateVertex& v1, const NativeSlateVertex& v2, const NativeSlateVertex& v3);
};

} // namespace gwts
