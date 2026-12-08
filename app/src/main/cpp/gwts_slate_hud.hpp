#pragma once

#include "gwts_input_context.hpp"
#include <GLES3/gl3.h>
#include <cstdint>
#include <vector>

namespace gwts {

struct NativeSlateVertex {
    float x, y;
    float u, v;
    float r, g, b, a;
    float mode;              // 0.0 = solid rect, 1.0 = circle/ring, 2.0 = SDF glyph, 3.0 = RGBA splash, 4.0 = AA font atlas
    float innerRadiusRatio;  // inner/outer radius ratio for rings
};

struct SlateDrawRun {
    GLuint texId = 0;
    int32_t offset = 0;
    int32_t count = 0;
};

struct HudRect {
    float x = 0.0f;
    float y = 0.0f;
    float w = 0.0f;
    float h = 0.0f;

    bool contains(float px, float py) const {
        return w > 0.0f && h > 0.0f && px >= x && px <= (x + w) && py >= y && py <= (y + h);
    }
    float cx() const { return x + w * 0.5f; }
    float cy() const { return y + h * 0.5f; }

    bool overlaps(const HudRect& o, float marginPx = 0.0f) const {
        if (w <= 0.0f || h <= 0.0f || o.w <= 0.0f || o.h <= 0.0f) return false;
        return (x + marginPx) < (o.x + o.w) && (x + w - marginPx) > o.x &&
               (y + marginPx) < (o.y + o.h) && (y + h - marginPx) > o.y;
    }
};

struct SlateHudLayout {
    float vpW = 2400.0f;
    float vpH = 1080.0f;
    float scale = 2.75f; // dp-to-px effective scale

    float safeLeft = 0.0f;
    float safeTop = 0.0f;
    float safeRight = 0.0f;
    float safeBottom = 0.0f;

    SteeringInputMode activeSteerMode = SteeringInputMode::JOYSTICK;
    bool pedalSwapLeftRight = false;

    HudRect topLeftBadge;
    HudRect compassTape;

    // Top-Right Action Strip (all >= 48dp touch height)
    HudRect pauseBtn;
    HudRect fpsBtn;
    HudRect camBtn;
    HudRect settingsBtn;
    HudRect envBtn;
    HudRect statsBtn;
    HudRect mapBtn;
    HudRect hubExitBtn;

    // Top-Left Fleet / Climb-In / Door strip (positioned cleanly beside Career Home button)
    HudRect fleetSwitchBtn;
    HudRect enterExitBtn;
    HudRect doorToggleBtn;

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

    // Phase 06 Tabbed ETS2 Settings Modal (CTRL / GFX / WORLD / CLOUD)
    HudRect settingsPanel;
    HudRect settingsCloseBtn;
    HudRect settingsTabBtn[4];
    HudRect settingsSteerTiltBtn;
    HudRect settingsSteerBtnsBtn;
    HudRect settingsSteerJoyBtn;
    HudRect settingsPedalSwapBtn;
    HudRect settingsInvertYBtn;
    HudRect settingsMinusBtn[4]; // Sens, NonLin, Deadzone, AutoCenter (shared row bounds across GFX/WORLD tabs)
    HudRect settingsPlusBtn[4];
    HudRect settingsCloudSignInBtn;
    HudRect settingsCloudSyncBtn;
    HudRect settingsOffensesBtn;
    HudRect settingsResetBtn;

    // Active Steering Zone (Joystick OR Left/Right Buttons OR Tilt Calibration Bar)
    float stickRestX = 240.0f;
    float stickRestY = 840.0f;
    float stickOuterRadius = 180.0f;
    float stickKnobRadius = 76.0f;
    float stickTravelRadius = 150.0f;
    float stickCaptureMinX = 0.0f;
    float stickCaptureMaxX = 960.0f;

    HudRect steerLeftBtn;
    HudRect steerRightBtn;
    HudRect tiltCalibBtn;

    // Primary Driving Pedals (>= 56 dp!) & Gear / Aux Deck
    HudRect accelPedalBtn;
    HudRect brakePedalBtn;
    HudRect gearBtn;
    HudRect transModeBtn;
    HudRect gearUpBtn;
    HudRect gearDownBtn;
    HudRect parkingBrakeBtn;
    HudRect retarderBtn;
    HudRect auxContextBtn1;
    HudRect zoomBtn;
    HudRect interactBtn;
    HudRect sprintBtn;
    HudRect towRecoveryBtn;
    HudRect gaugeClusterRect;
    HudRect gpsMiniMapRect;

    static SlateHudLayout compute(float viewportW, float viewportH, float density,
                                  float insetL, float insetT, float insetR, float insetB,
                                  SteeringInputMode steerMode = SteeringInputMode::JOYSTICK,
                                  bool pedalSwapLeftRight = false);
};

class NativeSlateBatcher {
public:
    static constexpr int kMaxVertices = 65536;

    NativeSlateBatcher();
    ~NativeSlateBatcher();

    void init();
    void release();
    void begin(int32_t viewportW, int32_t viewportH);

    void uploadSplashTextureRgba(const uint8_t* rgba, int32_t width, int32_t height);
    bool hasSplashTexture() const { return splashTexId_ != 0 && splashW_ > 0 && splashH_ > 0; }
    int32_t splashWidth() const { return splashW_; }
    int32_t splashHeight() const { return splashH_; }
    void addSplashQuad(float x, float y, float w, float h,
                       float u0, float v0, float u1, float v1,
                       float r = 1.0f, float g = 1.0f, float b = 1.0f, float a = 1.0f);

    void uploadCustomFontAtlasRgba(const uint8_t* rgba, int32_t width, int32_t height,
                                   const float* advances95, float capHeightRatio = 31.0f / 64.0f,
                                   float padLeftRatio = 8.0f / 64.0f, float padTopRatio = 15.0f / 64.0f);
    bool hasCustomFontAtlas() const { return customFontTexId_ != 0; }
    float measureTextWidth(float charHeightPx, const char* text) const;

    void addRect(float x, float y, float w, float h, float r, float g, float b, float a);
    void addGradientRect(float x, float y, float w, float h,
                         float rL, float gL, float bL, float aL,
                         float rR, float gR, float bR, float aR, bool vertical = false);
    void addTri(float x0, float y0, float x1, float y1, float x2, float y2, float r, float g, float b, float a);
    void addRoundedRect(float x, float y, float w, float h, float cornerRadius, float r, float g, float b, float a);
    void addRoundedRectOutline(float x, float y, float w, float h, float cornerRadius, float thickness, float r, float g, float b, float a);
    void addEtsCard(float x, float y, float w, float h, float cornerRadius, bool active, float accR, float accG, float accB);
    void addArc(float cx, float cy, float radius, float thickness, float startAngRad, float endAngRad, int segments, float r, float g, float b, float a);
    void addBevelPedal(float x, float y, float w, float h, float cornerRadius, bool pressed, bool isAccel);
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
    GLuint customFontTexId_ = 0;
    float customAdvances_[95]{};
    float customCapRatio_ = 31.0f / 64.0f;
    float customPadLeftRatio_ = 8.0f / 64.0f;
    float customPadTopRatio_ = 15.0f / 64.0f;
    GLuint splashTexId_ = 0;
    int32_t splashW_ = 0;
    int32_t splashH_ = 0;
    int32_t viewportW_ = 1920;
    int32_t viewportH_ = 1080;
    std::vector<NativeSlateVertex> vertices_;
    std::vector<SlateDrawRun> drawRuns_;

    void createFontAtlasTexture();
    void pushTri(const NativeSlateVertex& v0, const NativeSlateVertex& v1, const NativeSlateVertex& v2, GLuint texId = 0);
    void pushQuad(const NativeSlateVertex& v0, const NativeSlateVertex& v1, const NativeSlateVertex& v2, const NativeSlateVertex& v3, GLuint texId = 0);
};

} // namespace gwts
