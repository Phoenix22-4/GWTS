#include "gwts_slate_hud.hpp"
#include <algorithm>
#include <cmath>
#include <cstring>

namespace gwts {

namespace {

// Crisp public-domain style 8x8 monochrome bitmap font for ASCII 32..126
// Bit 7 (0x80) = leftmost pixel, Bit 0 (0x01) = rightmost pixel, row 0 = top.
static const uint8_t kFont8x8[95][8] = {
    {0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00}, // ' ' (32)
    {0x18,0x18,0x18,0x18,0x18,0x00,0x18,0x00}, // '!' (33)
    {0x6C,0x6C,0x24,0x00,0x00,0x00,0x00,0x00}, // '"' (34)
    {0x24,0x7E,0x24,0x24,0x7E,0x24,0x00,0x00}, // '#' (35)
    {0x18,0x3E,0x50,0x3C,0x12,0x7C,0x18,0x00}, // '$' (36)
    {0x62,0x64,0x08,0x10,0x26,0x46,0x00,0x00}, // '%' (37)
    {0x30,0x48,0x30,0x4A,0x44,0x3A,0x00,0x00}, // '&' (38)
    {0x18,0x18,0x10,0x00,0x00,0x00,0x00,0x00}, // '\'' (39)
    {0x0C,0x18,0x30,0x30,0x30,0x18,0x0C,0x00}, // '(' (40)
    {0x30,0x18,0x0C,0x0C,0x0C,0x18,0x30,0x00}, // ')' (41)
    {0x00,0x24,0x18,0x7E,0x18,0x24,0x00,0x00}, // '*' (42)
    {0x00,0x18,0x18,0x7E,0x18,0x18,0x00,0x00}, // '+' (43)
    {0x00,0x00,0x00,0x00,0x00,0x18,0x18,0x30}, // ',' (44)
    {0x00,0x00,0x00,0x7E,0x00,0x00,0x00,0x00}, // '-' (45)
    {0x00,0x00,0x00,0x00,0x00,0x18,0x18,0x00}, // '.' (46)
    {0x02,0x04,0x08,0x10,0x20,0x40,0x00,0x00}, // '/' (47)
    {0x3C,0x66,0x6E,0x76,0x66,0x66,0x3C,0x00}, // '0' (48)
    {0x18,0x38,0x18,0x18,0x18,0x18,0x7E,0x00}, // '1' (49)
    {0x3C,0x66,0x06,0x1C,0x30,0x60,0x7E,0x00}, // '2' (50)
    {0x3C,0x66,0x06,0x1C,0x06,0x66,0x3C,0x00}, // '3' (51)
    {0x0C,0x1C,0x3C,0x6C,0x7E,0x0C,0x0C,0x00}, // '4' (52)
    {0x7E,0x60,0x7C,0x06,0x06,0x66,0x3C,0x00}, // '5' (53)
    {0x3C,0x60,0x7C,0x66,0x66,0x66,0x3C,0x00}, // '6' (54)
    {0x7E,0x66,0x0C,0x18,0x18,0x18,0x18,0x00}, // '7' (55)
    {0x3C,0x66,0x66,0x3C,0x66,0x66,0x3C,0x00}, // '8' (56)
    {0x3C,0x66,0x66,0x3E,0x06,0x0C,0x38,0x00}, // '9' (57)
    {0x00,0x18,0x18,0x00,0x18,0x18,0x00,0x00}, // ':' (58)
    {0x00,0x18,0x18,0x00,0x18,0x18,0x30,0x00}, // ';' (59)
    {0x06,0x0C,0x18,0x30,0x18,0x0C,0x06,0x00}, // '<' (60)
    {0x00,0x00,0x7E,0x00,0x7E,0x00,0x00,0x00}, // '=' (61)
    {0x60,0x30,0x18,0x0C,0x18,0x30,0x60,0x00}, // '>' (62)
    {0x3C,0x66,0x0C,0x18,0x18,0x00,0x18,0x00}, // '?' (63)
    {0x3C,0x66,0x6E,0x6A,0x6E,0x60,0x3C,0x00}, // '@' (64)
    {0x18,0x3C,0x66,0x7E,0x66,0x66,0x66,0x00}, // 'A' (65)
    {0x7C,0x66,0x66,0x7C,0x66,0x66,0x7C,0x00}, // 'B' (66)
    {0x3C,0x66,0x60,0x60,0x60,0x66,0x3C,0x00}, // 'C' (67)
    {0x78,0x6C,0x66,0x66,0x66,0x6C,0x78,0x00}, // 'D' (68)
    {0x7E,0x60,0x60,0x7C,0x60,0x60,0x7E,0x00}, // 'E' (69)
    {0x7E,0x60,0x60,0x7C,0x60,0x60,0x60,0x00}, // 'F' (70)
    {0x3C,0x66,0x60,0x6E,0x66,0x66,0x3E,0x00}, // 'G' (71)
    {0x66,0x66,0x66,0x7E,0x66,0x66,0x66,0x00}, // 'H' (72)
    {0x3C,0x18,0x18,0x18,0x18,0x18,0x3C,0x00}, // 'I' (73)
    {0x1E,0x0C,0x0C,0x0C,0x6C,0x6C,0x38,0x00}, // 'J' (74)
    {0x66,0x6C,0x78,0x70,0x78,0x6C,0x66,0x00}, // 'K' (75)
    {0x60,0x60,0x60,0x60,0x60,0x60,0x7E,0x00}, // 'L' (76)
    {0x63,0x77,0x7F,0x6B,0x63,0x63,0x63,0x00}, // 'M' (77)
    {0x66,0x76,0x7E,0x7E,0x6E,0x66,0x66,0x00}, // 'N' (78)
    {0x3C,0x66,0x66,0x66,0x66,0x66,0x3C,0x00}, // 'O' (79)
    {0x7C,0x66,0x66,0x7C,0x60,0x60,0x60,0x00}, // 'P' (80)
    {0x3C,0x66,0x66,0x66,0x6A,0x6C,0x36,0x00}, // 'Q' (81)
    {0x7C,0x66,0x66,0x7C,0x6C,0x66,0x66,0x00}, // 'R' (82)
    {0x3C,0x66,0x60,0x3C,0x06,0x66,0x3C,0x00}, // 'S' (83)
    {0x7E,0x18,0x18,0x18,0x18,0x18,0x18,0x00}, // 'T' (84)
    {0x66,0x66,0x66,0x66,0x66,0x66,0x3C,0x00}, // 'U' (85)
    {0x66,0x66,0x66,0x66,0x66,0x3C,0x18,0x00}, // 'V' (86)
    {0x63,0x63,0x63,0x6B,0x7F,0x77,0x63,0x00}, // 'W' (87)
    {0x66,0x66,0x3C,0x18,0x3C,0x66,0x66,0x00}, // 'X' (88)
    {0x66,0x66,0x66,0x3C,0x18,0x18,0x18,0x00}, // 'Y' (89)
    {0x7E,0x06,0x0C,0x18,0x30,0x60,0x7E,0x00}, // 'Z' (90)
    {0x3C,0x30,0x30,0x30,0x30,0x30,0x3C,0x00}, // '[' (91)
    {0x40,0x20,0x10,0x08,0x04,0x02,0x00,0x00}, // '\' (92)
    {0x3C,0x0C,0x0C,0x0C,0x0C,0x0C,0x3C,0x00}, // ']' (93)
    {0x18,0x3C,0x66,0x00,0x00,0x00,0x00,0x00}, // '^' (94)
    {0x00,0x00,0x00,0x00,0x00,0x00,0x7E,0x00}, // '_' (95)
    {0x30,0x18,0x0C,0x00,0x00,0x00,0x00,0x00}, // '`' (96)
    {0x00,0x00,0x3C,0x06,0x3E,0x66,0x3E,0x00}, // 'a' (97)
    {0x60,0x60,0x7C,0x66,0x66,0x66,0x7C,0x00}, // 'b' (98)
    {0x00,0x00,0x3C,0x66,0x60,0x66,0x3C,0x00}, // 'c' (99)
    {0x06,0x06,0x3E,0x66,0x66,0x66,0x3E,0x00}, // 'd' (100)
    {0x00,0x00,0x3C,0x66,0x7E,0x60,0x3C,0x00}, // 'e' (101)
    {0x1C,0x30,0x7C,0x30,0x30,0x30,0x30,0x00}, // 'f' (102)
    {0x00,0x00,0x3E,0x66,0x66,0x3E,0x06,0x3C}, // 'g' (103)
    {0x60,0x60,0x7C,0x66,0x66,0x66,0x66,0x00}, // 'h' (104)
    {0x18,0x00,0x38,0x18,0x18,0x18,0x3C,0x00}, // 'i' (105)
    {0x0C,0x00,0x1C,0x0C,0x0C,0x6C,0x38,0x00}, // 'j' (106)
    {0x60,0x60,0x66,0x6C,0x78,0x6C,0x66,0x00}, // 'k' (107)
    {0x38,0x18,0x18,0x18,0x18,0x18,0x3C,0x00}, // 'l' (108)
    {0x00,0x00,0x6C,0xFE,0xD6,0xC6,0xC6,0x00}, // 'm' (109)
    {0x00,0x00,0x7C,0x66,0x66,0x66,0x66,0x00}, // 'n' (110)
    {0x00,0x00,0x3C,0x66,0x66,0x66,0x3C,0x00}, // 'o' (111)
    {0x00,0x00,0x7C,0x66,0x66,0x7C,0x60,0x60}, // 'p' (112)
    {0x00,0x00,0x3E,0x66,0x66,0x3E,0x06,0x06}, // 'q' (113)
    {0x00,0x00,0x7C,0x66,0x60,0x60,0x60,0x00}, // 'r' (114)
    {0x00,0x00,0x3E,0x60,0x3C,0x06,0x7C,0x00}, // 's' (115)
    {0x30,0x30,0x7C,0x30,0x30,0x34,0x18,0x00}, // 't' (116)
    {0x00,0x00,0x66,0x66,0x66,0x66,0x3E,0x00}, // 'u' (117)
    {0x00,0x00,0x66,0x66,0x66,0x3C,0x18,0x00}, // 'v' (118)
    {0x00,0x00,0xC6,0xC6,0xD6,0xFE,0x6C,0x00}, // 'w' (119)
    {0x00,0x00,0x66,0x3C,0x18,0x3C,0x66,0x00}, // 'x' (120)
    {0x00,0x00,0x66,0x66,0x66,0x3E,0x06,0x3C}, // 'y' (121)
    {0x00,0x00,0x7E,0x0C,0x18,0x30,0x7E,0x00}, // 'z' (122)
    {0x0E,0x18,0x18,0x70,0x18,0x18,0x0E,0x00}, // '{' (123)
    {0x18,0x18,0x18,0x18,0x18,0x18,0x18,0x00}, // '|' (124)
    {0x70,0x18,0x18,0x0E,0x18,0x18,0x70,0x00}, // '}' (125)
    {0x32,0x4C,0x00,0x00,0x00,0x00,0x00,0x00}  // '~' (126)
};

} // namespace

// =========================================================================
// SlateHudLayout — 1:1 shared geometry for draw and hit testing
// =========================================================================
SlateHudLayout SlateHudLayout::compute(float viewportW, float viewportH, float density,
                                       float insetL, float insetT, float insetR, float insetB) {
    SlateHudLayout l;
    l.vpW = std::max(320.0f, viewportW);
    l.vpH = std::max(240.0f, viewportH);

    const float clampedDensity = std::clamp(density > 0.5f ? density : 2.75f, 1.0f, 4.5f);
    // Keep UI crisp and comfortably sized without exceeding narrow viewports
    const float maxFitScale = std::min(l.vpW / 500.0f, l.vpH / 320.0f);
    const float s = std::clamp(std::min(clampedDensity, maxFitScale), 1.0f, 4.5f);
    l.scale = s;

    l.safeLeft = std::max(0.0f, insetL);
    l.safeTop = std::max(0.0f, insetT);
    l.safeRight = std::max(0.0f, insetR);
    l.safeBottom = std::max(0.0f, insetB);

    auto dp = [s](float v) { return v * s; };

    const float mL = l.safeLeft + dp(12.0f);
    const float mT = l.safeTop + dp(10.0f);
    const float mR = l.vpW - l.safeRight - dp(12.0f);
    const float mB = l.vpH - l.safeBottom - dp(12.0f);
    const float usableW = std::max(dp(300.0f), mR - mL);

    const float btnH = dp(48.0f);
    const float gap = dp(7.0f);
    const float pauseW = dp(48.0f);
    const float fpsW   = dp(48.0f);
    const float camW   = dp(48.0f);
    const float envW   = dp(48.0f);
    const float statW  = dp(48.0f);
    const float mapW   = dp(48.0f);
    const float totalBtnsW = pauseW + fpsW + camW + envW + statW + mapW + gap * 5.0f;

    const float badgeW = dp(188.0f);
    const float badgeH = dp(54.0f);
    const float compassW = dp(124.0f);
    const float compassH = dp(44.0f);

    l.topLeftBadge = {mL, mT, std::min(badgeW, usableW * 0.54f), badgeH};

    const bool wideTopBar = usableW >= (badgeW + compassW + totalBtnsW + dp(20.0f));
    const float btnRowY = wideTopBar ? mT : (mT + badgeH + dp(8.0f));

    // Right-aligned action strip (shared 1:1 bounds for rendering & touch hits)
    float bx = mR;
    bx -= mapW;          l.mapBtn   = {bx, btnRowY, mapW, btnH};
    bx -= (statW + gap); l.statsBtn = {bx, btnRowY, statW, btnH};
    bx -= (envW + gap);  l.envBtn   = {bx, btnRowY, envW, btnH};
    bx -= (camW + gap);  l.camBtn   = {bx, btnRowY, camW, btnH};
    bx -= (fpsW + gap);  l.fpsBtn   = {bx, btnRowY, fpsW, btnH};
    bx -= (pauseW + gap); l.pauseBtn = {bx, btnRowY, pauseW, btnH};

    if (wideTopBar) {
        const float minCx = l.topLeftBadge.x + l.topLeftBadge.w + dp(10.0f);
        const float maxCx = l.pauseBtn.x - dp(10.0f) - compassW;
        const float centeredX = mL + (usableW - compassW) * 0.5f;
        const float compX = std::clamp(centeredX, minCx, std::max(minCx, maxCx));
        l.compassTape = {compX, mT, compassW, compassH};
    } else {
        const float remW = std::max(dp(96.0f), usableW - l.topLeftBadge.w - dp(8.0f));
        l.compassTape = {l.topLeftBadge.x + l.topLeftBadge.w + dp(8.0f), mT, remW, compassH};
    }

    // Bottom-left large ergonomic virtual thumbstick (156 dp ring, 68 dp knob)
    l.stickOuterRadius = dp(78.0f);
    l.stickKnobRadius = dp(34.0f);
    l.stickTravelRadius = dp(64.0f);
    l.stickRestX = mL + l.stickOuterRadius + dp(12.0f);
    l.stickRestY = mB - l.stickOuterRadius - dp(8.0f);
    l.stickCaptureMaxX = std::min(l.vpW * 0.44f, mL + dp(280.0f));

    // Bottom-right dedicated directional Turn Left / Turn Right / Zoom controls (58x54 dp)
    const float ctrlW = dp(58.0f);
    const float ctrlH = dp(54.0f);
    const float ctrlGap = dp(10.0f);
    const float ctrlY = mB - ctrlH - dp(6.0f);
    l.zoomBtn      = {mR - ctrlW, ctrlY, ctrlW, ctrlH};
    l.turnRightBtn = {l.zoomBtn.x - ctrlGap - ctrlW, ctrlY, ctrlW, ctrlH};
    l.turnLeftBtn  = {l.turnRightBtn.x - ctrlGap - ctrlW, ctrlY, ctrlW, ctrlH};

    const float auxCtrlY = ctrlY - ctrlGap - dp(50.0f);
    l.parkingBrakeBtn = {l.zoomBtn.x, auxCtrlY, ctrlW, dp(50.0f)};
    l.retarderBtn     = {l.turnRightBtn.x, auxCtrlY, ctrlW, dp(50.0f)};

    const float towW = std::min(dp(236.0f), usableW * 0.65f);
    const float towH = dp(48.0f);
    l.towRecoveryBtn = {mL + (usableW - towW) * 0.5f, l.compassTape.y + l.compassTape.h + dp(14.0f), towW, towH};

    // Profiler card below top-left badge
    const float profTop = wideTopBar ? (mT + badgeH + dp(10.0f)) : (btnRowY + btnH + dp(10.0f));
    const float profW = std::min(dp(304.0f), usableW);
    const float profH = std::min(dp(232.0f), std::max(dp(140.0f), mB - profTop - dp(16.0f)));
    l.profilerCard = {mL, profTop, profW, profH};

    // Fast travel drawer below action strip
    const float ftTop = btnRowY + btnH + dp(8.0f);
    const float ftW = std::min(dp(248.0f), usableW);
    const float ftX = mR - ftW;
    const float availH = std::max(dp(210.0f), ctrlY - ftTop - dp(12.0f));
    const float rowStride = std::min(dp(49.0f), availH / static_cast<float>(kFastTravelCount));
    const float rowH = std::max(dp(36.0f), rowStride - dp(4.0f));
    const float ftH = rowStride * static_cast<float>(kFastTravelCount) + dp(12.0f);
    l.fastTravelPanel = {ftX, ftTop, ftW, ftH};

    for (int i = 0; i < kFastTravelCount; ++i) {
        l.fastTravelItems[i] = {
            ftX + dp(6.0f),
            ftTop + dp(6.0f) + i * rowStride,
            ftW - dp(12.0f),
            rowH
        };
    }

    // Environment & Live Shader Control Panel (time, weather, mirrors, lights, wipers, EV/Cont/Sat/Gamma)
    const float epW = std::min(dp(282.0f), usableW);
    const float epX = mR - epW;
    const float epTop = btnRowY + btnH + dp(8.0f);
    const float epAvailH = std::max(dp(240.0f), ctrlY - epTop - dp(10.0f));
    const float epH = std::min(dp(312.0f), epAvailH);
    l.envPanel = {epX, epTop, epW, epH};

    const float pad = dp(8.0f);
    const float rowUnit = (epH - pad * 2.0f) / 7.0f;
    const float pillH = std::max(dp(28.0f), rowUnit - dp(5.0f));
    const float innerW = epW - pad * 2.0f;
    const float halfW = (innerW - dp(6.0f)) * 0.5f;

    // Row 0: Time [-2h] and [+2h]
    l.envTimeMinusBtn = {epX + pad, epTop + pad, dp(42.0f), pillH};
    l.envTimePlusBtn  = {epX + epW - pad - dp(42.0f), epTop + pad, dp(42.0f), pillH};
    // Row 1: Weather preset & Lights toggle
    l.envWeatherBtn = {epX + pad, epTop + pad + rowUnit * 1.0f, halfW, pillH};
    l.envLightsBtn  = {epX + pad + halfW + dp(6.0f), epTop + pad + rowUnit * 1.0f, halfW, pillH};
    // Row 2: Side Mirrors & Wipers toggle
    l.envMirrorBtn = {epX + pad, epTop + pad + rowUnit * 2.0f, halfW, pillH};
    l.envWiperBtn  = {epX + pad + halfW + dp(6.0f), epTop + pad + rowUnit * 2.0f, halfW, pillH};
    // Rows 3..6: Exposure, Contrast, Saturation, Gamma [- / +]
    const float stepBtnW = dp(38.0f);
    for (int g = 0; g < 4; ++g) {
        const float ry = epTop + pad + rowUnit * static_cast<float>(3 + g);
        l.envGradeMinusBtn[g] = {epX + epW - pad - stepBtnW * 2.0f - dp(4.0f), ry, stepBtnW, pillH};
        l.envGradePlusBtn[g]  = {epX + epW - pad - stepBtnW, ry, stepBtnW, pillH};
    }

    return l;
}

// =========================================================================
// NativeSlateBatcher
// =========================================================================
NativeSlateBatcher::NativeSlateBatcher() {
    vertices_.reserve(kMaxVertices);
}

NativeSlateBatcher::~NativeSlateBatcher() {
    release();
}

void NativeSlateBatcher::createFontAtlasTexture() {
    // 16 columns x 8 rows of 8x8 pixels -> 128 x 64 RGBA8 texture (alpha carries crisp glyph mask)
    constexpr int kTexW = 128;
    constexpr int kTexH = 64;
    std::vector<uint8_t> pixels(kTexW * kTexH * 4, 0);

    for (int ch = 32; ch <= 126; ++ch) {
        const int idx = ch - 32;
        const int cellCol = idx % 16;
        const int cellRow = idx / 16;
        const uint8_t* glyph = kFont8x8[idx];
        for (int py = 0; py < 8; ++py) {
            const uint8_t rowBits = glyph[py];
            for (int px = 0; px < 8; ++px) {
                const bool on = ((rowBits >> (7 - px)) & 1) != 0;
                const int tx = cellCol * 8 + px;
                const int ty = cellRow * 8 + py;
                const int pBase = (ty * kTexW + tx) * 4;
                pixels[pBase + 0] = 255;
                pixels[pBase + 1] = 255;
                pixels[pBase + 2] = 255;
                pixels[pBase + 3] = on ? 255 : 0;
            }
        }
    }

    glGenTextures(1, &fontTexId_);
    glBindTexture(GL_TEXTURE_2D, fontTexId_);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, kTexW, kTexH, 0, GL_RGBA, GL_UNSIGNED_BYTE, pixels.data());
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glBindTexture(GL_TEXTURE_2D, 0);
}

void NativeSlateBatcher::init() {
    release();
    glGenVertexArrays(1, &vaoId_);
    glGenBuffers(1, &vboId_);

    glBindVertexArray(vaoId_);
    glBindBuffer(GL_ARRAY_BUFFER, vboId_);
    glBufferData(GL_ARRAY_BUFFER, kMaxVertices * sizeof(NativeSlateVertex), nullptr, GL_DYNAMIC_DRAW);

    const GLsizei stride = sizeof(NativeSlateVertex);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, stride, reinterpret_cast<void*>(0));
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 2, GL_FLOAT, GL_FALSE, stride, reinterpret_cast<void*>(2 * sizeof(float)));
    glEnableVertexAttribArray(2);
    glVertexAttribPointer(2, 4, GL_FLOAT, GL_FALSE, stride, reinterpret_cast<void*>(4 * sizeof(float)));
    glEnableVertexAttribArray(3);
    glVertexAttribPointer(3, 2, GL_FLOAT, GL_FALSE, stride, reinterpret_cast<void*>(8 * sizeof(float)));

    glBindVertexArray(0);
    glBindBuffer(GL_ARRAY_BUFFER, 0);

    createFontAtlasTexture();
}

void NativeSlateBatcher::release() {
    if (vaoId_) { glDeleteVertexArrays(1, &vaoId_); vaoId_ = 0; }
    if (vboId_) { glDeleteBuffers(1, &vboId_); vboId_ = 0; }
    if (fontTexId_) { glDeleteTextures(1, &fontTexId_); fontTexId_ = 0; }
    vertices_.clear();
}

void NativeSlateBatcher::begin(int32_t viewportW, int32_t viewportH) {
    viewportW_ = std::max(1, viewportW);
    viewportH_ = std::max(1, viewportH);
    vertices_.clear();
}

void NativeSlateBatcher::pushTri(const NativeSlateVertex& v0, const NativeSlateVertex& v1, const NativeSlateVertex& v2) {
    if (vertices_.size() + 3 > kMaxVertices) return;
    vertices_.push_back(v0);
    vertices_.push_back(v1);
    vertices_.push_back(v2);
}

void NativeSlateBatcher::pushQuad(const NativeSlateVertex& v0, const NativeSlateVertex& v1, const NativeSlateVertex& v2, const NativeSlateVertex& v3) {
    if (vertices_.size() + 6 > kMaxVertices) return;
    pushTri(v0, v1, v2);
    pushTri(v0, v2, v3);
}

void NativeSlateBatcher::addRect(float x, float y, float w, float h, float r, float g, float b, float a) {
    const NativeSlateVertex v0 = {x, y, 0.0f, 0.0f, r, g, b, a, 0.0f, 0.0f};
    const NativeSlateVertex v1 = {x + w, y, 0.0f, 0.0f, r, g, b, a, 0.0f, 0.0f};
    const NativeSlateVertex v2 = {x + w, y + h, 0.0f, 0.0f, r, g, b, a, 0.0f, 0.0f};
    const NativeSlateVertex v3 = {x, y + h, 0.0f, 0.0f, r, g, b, a, 0.0f, 0.0f};
    pushQuad(v0, v1, v2, v3);
}

void NativeSlateBatcher::addTri(float x0, float y0, float x1, float y1, float x2, float y2, float r, float g, float b, float a) {
    const NativeSlateVertex v0 = {x0, y0, 0.0f, 0.0f, r, g, b, a, 0.0f, 0.0f};
    const NativeSlateVertex v1 = {x1, y1, 0.0f, 0.0f, r, g, b, a, 0.0f, 0.0f};
    const NativeSlateVertex v2 = {x2, y2, 0.0f, 0.0f, r, g, b, a, 0.0f, 0.0f};
    pushTri(v0, v1, v2);
}

void NativeSlateBatcher::addRoundedRect(float x, float y, float w, float h, float cornerRadius, float r, float g, float b, float a) {
    const float cr = std::clamp(cornerRadius, 0.0f, std::min(w, h) * 0.5f);
    if (cr <= 1.0f) {
        addRect(x, y, w, h, r, g, b, a);
        return;
    }
    // Zero-overdraw 3-rect body + 4 quarter-circle triangle fans
    addRect(x + cr, y, w - 2.0f * cr, h, r, g, b, a);
    addRect(x, y + cr, cr, h - 2.0f * cr, r, g, b, a);
    addRect(x + w - cr, y + cr, cr, h - 2.0f * cr, r, g, b, a);

    constexpr int kSegs = 6;
    constexpr float kHalfPi = 1.57079632679f;
    auto addQuarterFan = [&](float cx, float cy, float startAng) {
        for (int i = 0; i < kSegs; ++i) {
            const float a0 = startAng + (static_cast<float>(i) / kSegs) * kHalfPi;
            const float a1 = startAng + (static_cast<float>(i + 1) / kSegs) * kHalfPi;
            addTri(cx, cy,
                   cx + std::cos(a0) * cr, cy + std::sin(a0) * cr,
                   cx + std::cos(a1) * cr, cy + std::sin(a1) * cr,
                   r, g, b, a);
        }
    };
    addQuarterFan(x + cr,     y + cr,     2.0f * kHalfPi); // Top-Left (180..270 deg)
    addQuarterFan(x + w - cr, y + cr,     3.0f * kHalfPi); // Top-Right (270..360 deg)
    addQuarterFan(x + w - cr, y + h - cr, 0.0f);           // Bottom-Right (0..90 deg)
    addQuarterFan(x + cr,     y + h - cr, 1.0f * kHalfPi); // Bottom-Left (90..180 deg)
}

void NativeSlateBatcher::addCircle(float cx, float cy, float radius, float r, float g, float b, float a, float innerRadius) {
    const float innerRatio = (innerRadius > 0.0f && innerRadius < radius) ? (innerRadius / radius) : 0.0f;
    const NativeSlateVertex v0 = {cx - radius, cy - radius, -1.0f, -1.0f, r, g, b, a, 1.0f, innerRatio};
    const NativeSlateVertex v1 = {cx + radius, cy - radius,  1.0f, -1.0f, r, g, b, a, 1.0f, innerRatio};
    const NativeSlateVertex v2 = {cx + radius, cy + radius,  1.0f,  1.0f, r, g, b, a, 1.0f, innerRatio};
    const NativeSlateVertex v3 = {cx - radius, cy + radius, -1.0f,  1.0f, r, g, b, a, 1.0f, innerRatio};
    pushQuad(v0, v1, v2, v3);
}

void NativeSlateBatcher::addLine(float x0, float y0, float x1, float y1, float thickness, float r, float g, float b, float a) {
    const float dx = x1 - x0;
    const float dy = y1 - y0;
    const float len = std::sqrt(dx * dx + dy * dy);
    if (len < 1e-4f) return;
    const float nx = -dy / len * (thickness * 0.5f);
    const float ny =  dx / len * (thickness * 0.5f);

    const NativeSlateVertex v0 = {x0 + nx, y0 + ny, 0.0f, 0.0f, r, g, b, a, 0.0f, 0.0f};
    const NativeSlateVertex v1 = {x1 + nx, y1 + ny, 0.0f, 0.0f, r, g, b, a, 0.0f, 0.0f};
    const NativeSlateVertex v2 = {x1 - nx, y1 - ny, 0.0f, 0.0f, r, g, b, a, 0.0f, 0.0f};
    const NativeSlateVertex v3 = {x0 - nx, y0 - ny, 0.0f, 0.0f, r, g, b, a, 0.0f, 0.0f};
    pushQuad(v0, v1, v2, v3);
}

void NativeSlateBatcher::addText(float x, float y, float charHeightPx, const char* text,
                                 float r, float g, float b, float a, bool centered, float boxW) {
    if (!text || !text[0] || charHeightPx <= 1.0f) return;
    const size_t len = std::strlen(text);
    const float advance = charHeightPx * 0.88f;
    const float totalW = (len > 0) ? (static_cast<float>(len - 1) * advance + charHeightPx) : 0.0f;
    const float startX = centered ? (x + (boxW - totalW) * 0.5f) : x;
    const float shadowOff = std::max(1.0f, charHeightPx * 0.07f);

    constexpr float du = 1.0f / 16.0f;
    constexpr float dv = 1.0f / 8.0f;

    for (size_t i = 0; i < len; ++i) {
        const unsigned char rawCh = static_cast<unsigned char>(text[i]);
        const int idx = (rawCh >= 32 && rawCh <= 126) ? (rawCh - 32) : 0;
        if (idx == 0) continue; // skip space quad
        const float u0 = (idx % 16) * du;
        const float v0 = (idx / 16) * dv;
        const float u1 = u0 + du;
        const float v1 = v0 + dv;

        const float gx = startX + static_cast<float>(i) * advance;
        const float gy = y;

        // Subtle dark drop shadow
        const NativeSlateVertex s0 = {gx + shadowOff, gy + shadowOff, u0, v0, 0.02f, 0.03f, 0.05f, a * 0.72f, 2.0f, 0.0f};
        const NativeSlateVertex s1 = {gx + charHeightPx + shadowOff, gy + shadowOff, u1, v0, 0.02f, 0.03f, 0.05f, a * 0.72f, 2.0f, 0.0f};
        const NativeSlateVertex s2 = {gx + charHeightPx + shadowOff, gy + charHeightPx + shadowOff, u1, v1, 0.02f, 0.03f, 0.05f, a * 0.72f, 2.0f, 0.0f};
        const NativeSlateVertex s3 = {gx + shadowOff, gy + charHeightPx + shadowOff, u0, v1, 0.02f, 0.03f, 0.05f, a * 0.72f, 2.0f, 0.0f};
        pushQuad(s0, s1, s2, s3);

        // Foreground glyph
        const NativeSlateVertex q0 = {gx, gy, u0, v0, r, g, b, a, 2.0f, 0.0f};
        const NativeSlateVertex q1 = {gx + charHeightPx, gy, u1, v0, r, g, b, a, 2.0f, 0.0f};
        const NativeSlateVertex q2 = {gx + charHeightPx, gy + charHeightPx, u1, v1, r, g, b, a, 2.0f, 0.0f};
        const NativeSlateVertex q3 = {gx, gy + charHeightPx, u0, v1, r, g, b, a, 2.0f, 0.0f};
        pushQuad(q0, q1, q2, q3);
    }
}

void NativeSlateBatcher::flush(GLuint prog, GLint locViewportSize, GLint locFontTex) {
    if (!vaoId_ || vertices_.empty()) return;

    glUseProgram(prog);
    if (locViewportSize >= 0) {
        glUniform2f(locViewportSize, static_cast<float>(viewportW_), static_cast<float>(viewportH_));
    }
    if (locFontTex >= 0 && fontTexId_ != 0) {
        glActiveTexture(GL_TEXTURE0);
        glBindTexture(GL_TEXTURE_2D, fontTexId_);
        glUniform1i(locFontTex, 0);
    }

    glBindBuffer(GL_ARRAY_BUFFER, vboId_);
    glBufferSubData(GL_ARRAY_BUFFER, 0, vertices_.size() * sizeof(NativeSlateVertex), vertices_.data());
    glBindBuffer(GL_ARRAY_BUFFER, 0);

    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glDisable(GL_DEPTH_TEST);
    glDisable(GL_CULL_FACE);

    glBindVertexArray(vaoId_);
    glDrawArrays(GL_TRIANGLES, 0, static_cast<GLsizei>(vertices_.size()));
    glBindVertexArray(0);

    glEnable(GL_CULL_FACE);
    glEnable(GL_DEPTH_TEST);
    glDisable(GL_BLEND);
}

} // namespace gwts
