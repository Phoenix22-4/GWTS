#include "gwts_slate_hud.hpp"
#include <algorithm>
#include <cmath>
#include <cstring>

namespace gwts {

namespace {

// Crisp 8x8 SDF fallback font for ASCII 32..126 when custom Android font atlas hasn't uploaded yet (or headless C++ tests)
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
                                       float insetL, float insetT, float insetR, float insetB,
                                       SteeringInputMode steerMode,
                                       bool pedalSwapLeftRight) {
    SlateHudLayout l;
    l.vpW = std::max(320.0f, viewportW);
    l.vpH = std::max(240.0f, viewportH);
    l.activeSteerMode = steerMode;
    l.pedalSwapLeftRight = pedalSwapLeftRight;

    const float clampedDensity = std::clamp(density > 0.5f ? density : 2.75f, 1.0f, 4.5f);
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
    const float mB = l.vpH - l.safeBottom - dp(10.0f);
    const float usableW = std::max(dp(300.0f), mR - mL);
    const float usableH = std::max(dp(200.0f), mB - mT);

    const float btnH = dp(48.0f);
    const float gap = dp(4.5f);
    const float topBtnW = dp(46.0f);
    const float totalBtnsW = topBtnW * 7.0f + gap * 6.0f;

    const float badgeW = dp(224.0f);
    const float badgeH = dp(56.0f);
    const float compassW = dp(112.0f);
    const float compassH = dp(44.0f);

    l.topLeftBadge = {mL, mT, std::min(badgeW, usableW * 0.46f), badgeH};

    const bool wideTopBar = usableW >= (badgeW + compassW + totalBtnsW + dp(16.0f));
    const float btnRowY = wideTopBar ? mT : (mT + badgeH + dp(6.0f));

    // Top-Right Action Strip: Game-first order from right edge (Map, Settings, Pause, then optional Dev buttons)
    // so hiding Dev buttons keeps Map | Settings | Pause tightly grouped in the top-right corner!
    float bx = mR;
    bx -= topBtnW;          l.mapBtn      = {bx, btnRowY, topBtnW, btnH};
    bx -= (topBtnW + gap);  l.settingsBtn = {bx, btnRowY, topBtnW, btnH};
    bx -= (topBtnW + gap);  l.pauseBtn    = {bx, btnRowY, topBtnW, btnH};
    bx -= (topBtnW + gap);  l.statsBtn    = {bx, btnRowY, topBtnW, btnH};
    bx -= (topBtnW + gap);  l.envBtn      = {bx, btnRowY, topBtnW, btnH};
    bx -= (topBtnW + gap);  l.camBtn      = {bx, btnRowY, topBtnW, btnH};
    bx -= (topBtnW + gap);  l.fpsBtn      = {bx, btnRowY, topBtnW, btnH};

    if (wideTopBar) {
        const float minCx = l.topLeftBadge.x + l.topLeftBadge.w + dp(8.0f);
        const float maxCx = l.fpsBtn.x - dp(8.0f) - compassW;
        const float centeredX = mL + (usableW - compassW) * 0.5f;
        const float compX = std::clamp(centeredX, minCx, std::max(minCx, maxCx));
        l.compassTape = {compX, mT, compassW, compassH};
    } else {
        const float remW = std::min(dp(180.0f), std::max(dp(92.0f), usableW - l.topLeftBadge.w - dp(8.0f)));
        l.compassTape = {l.topLeftBadge.x + l.topLeftBadge.w + dp(8.0f), mT, remW, compassH};
    }

    // Upper-left second row: Career Home Hub badge sits at [mL .. mL + dp(110)],
    // followed seamlessly by Fleet Switcher / Enter-Exit / Door Toggle with ZERO overlap!
    const float fleetRowY = wideTopBar ? (mT + badgeH + dp(8.0f)) : (btnRowY + btnH + dp(6.0f));
    const float fGap = dp(5.0f);
    const float fleetStartX = mL + dp(116.0f);
    l.fleetSwitchBtn = {fleetStartX, fleetRowY, dp(90.0f), dp(48.0f)};
    l.enterExitBtn   = {l.fleetSwitchBtn.x + l.fleetSwitchBtn.w + fGap, fleetRowY, dp(54.0f), dp(48.0f)};
    l.doorToggleBtn  = {l.enterExitBtn.x + l.enterExitBtn.w + fGap, fleetRowY, dp(52.0f), dp(48.0f)};

    // Bottom Steering vs Pedal sides (swaps cleanly when pedalSwapLeftRight == true)
    const float pedalW = dp(64.0f);
    const float accelH = dp(94.0f);
    const float brakeH = dp(78.0f);
    const float gearW  = dp(52.0f);
    const float gearH  = dp(78.0f);
    const float auxW   = dp(52.0f);
    const float auxH   = dp(48.0f);
    const float cGap   = dp(7.0f);

    if (!pedalSwapLeftRight) {
        // Pedals on Right, Steering on Left
        l.accelPedalBtn = {mR - pedalW, mB - accelH, pedalW, accelH};
        l.brakePedalBtn = {l.accelPedalBtn.x - cGap - pedalW, mB - brakeH, pedalW, brakeH};
        l.gearBtn       = {l.brakePedalBtn.x - cGap - gearW, mB - gearH, gearW, gearH};

        const float auxY = l.accelPedalBtn.y - dp(8.0f) - auxH;
        l.parkingBrakeBtn = {mR - auxW, auxY, auxW, auxH};
        l.retarderBtn     = {l.parkingBrakeBtn.x - cGap - auxW, auxY, auxW, auxH};
        l.auxContextBtn1  = {l.retarderBtn.x - cGap - auxW, auxY, auxW, auxH};
        l.zoomBtn         = {l.auxContextBtn1.x - cGap - dp(50.0f), auxY, dp(50.0f), auxH};

        l.stickOuterRadius  = dp(68.0f);
        l.stickKnobRadius   = dp(30.0f);
        l.stickTravelRadius = dp(54.0f);
        l.stickRestX = mL + l.stickOuterRadius + dp(8.0f);
        l.stickRestY = mB - l.stickOuterRadius - dp(6.0f);
        l.stickCaptureMinX = mL;
        l.stickCaptureMaxX = std::min(l.gearBtn.x - dp(12.0f), mL + dp(248.0f));

        const float sbW = dp(74.0f), sbH = dp(68.0f);
        l.steerLeftBtn  = {mL + dp(4.0f), mB - sbH - dp(4.0f), sbW, sbH};
        l.steerRightBtn = {l.steerLeftBtn.x + sbW + dp(10.0f), mB - sbH - dp(4.0f), sbW, sbH};
        l.tiltCalibBtn  = {mL + dp(4.0f), mB - dp(54.0f) - dp(6.0f), dp(148.0f), dp(54.0f)};
    } else {
        // Swapped: Pedals on Left, Steering on Right
        l.brakePedalBtn = {mL, mB - brakeH, pedalW, brakeH};
        l.accelPedalBtn = {l.brakePedalBtn.x + pedalW + cGap, mB - accelH, pedalW, accelH};
        l.gearBtn       = {l.accelPedalBtn.x + pedalW + cGap, mB - gearH, gearW, gearH};

        const float auxY = l.accelPedalBtn.y - dp(8.0f) - auxH;
        l.parkingBrakeBtn = {mL, auxY, auxW, auxH};
        l.retarderBtn     = {l.parkingBrakeBtn.x + auxW + cGap, auxY, auxW, auxH};
        l.auxContextBtn1  = {l.retarderBtn.x + auxW + cGap, auxY, auxW, auxH};
        l.zoomBtn         = {l.auxContextBtn1.x + auxW + cGap, auxY, dp(50.0f), auxH};

        l.stickOuterRadius  = dp(68.0f);
        l.stickKnobRadius   = dp(30.0f);
        l.stickTravelRadius = dp(54.0f);
        l.stickRestX = mR - l.stickOuterRadius - dp(8.0f);
        l.stickRestY = mB - l.stickOuterRadius - dp(6.0f);
        l.stickCaptureMinX = std::max(l.gearBtn.x + l.gearBtn.w + dp(12.0f), mR - dp(248.0f));
        l.stickCaptureMaxX = mR;

        const float sbW = dp(74.0f), sbH = dp(68.0f);
        l.steerRightBtn = {mR - dp(4.0f) - sbW, mB - sbH - dp(4.0f), sbW, sbH};
        l.steerLeftBtn  = {l.steerRightBtn.x - dp(10.0f) - sbW, mB - sbH - dp(4.0f), sbW, sbH};
        l.tiltCalibBtn  = {mR - dp(4.0f) - dp(148.0f), mB - dp(54.0f) - dp(6.0f), dp(148.0f), dp(54.0f)};
    }

    // Phase 07 On-Foot Primary Thumb Controls (>= 64dp touch target, swapped cleanly with pedals)
    l.sprintBtn   = {l.accelPedalBtn.x, mB - dp(68.0f), dp(64.0f), dp(68.0f)};
    l.interactBtn = {l.brakePedalBtn.x, mB - dp(68.0f), dp(64.0f), dp(68.0f)};

    const float towW = std::min(dp(236.0f), usableW * 0.65f);
    const float towH = dp(48.0f);
    l.towRecoveryBtn = {mL + (usableW - towW) * 0.5f, l.compassTape.y + l.compassTape.h + dp(14.0f), towW, towH};

    // GPS Mini-Map Navigation Widget (top-right below action bar / beside fleet row, above aux deck)
    {
        const float gpsTop = wideTopBar ? (btnRowY + btnH + dp(6.0f)) : (btnRowY + btnH + dp(4.0f));
        const float gpsW = wideTopBar ? dp(164.0f) : std::min(dp(148.0f), std::max(dp(116.0f), mR - (l.doorToggleBtn.x + l.doorToggleBtn.w + dp(8.0f))));
        const float maxHBelow = std::max(dp(50.0f), l.parkingBrakeBtn.y - dp(8.0f) - gpsTop);
        const float gpsH = wideTopBar ? std::min(dp(88.0f), maxHBelow) : std::min(dp(54.0f), maxHBelow);
        l.gpsMiniMapRect = {mR - gpsW, gpsTop, gpsW, gpsH};
    }

    // Center Clear Span between Steering & Pedals/Aux for Speedometer+Tachometer Cluster & Transmission Controls
    {
        const float steerMaxRight = std::max(l.stickRestX + l.stickOuterRadius,
                                             std::max(l.steerRightBtn.x + l.steerRightBtn.w,
                                                      l.tiltCalibBtn.x + l.tiltCalibBtn.w));
        const float steerMinLeft  = std::min(l.stickRestX - l.stickOuterRadius,
                                             std::min(l.steerLeftBtn.x, l.tiltCalibBtn.x));
        const float leftZoneEnd   = !pedalSwapLeftRight ? steerMaxRight : (l.zoomBtn.x + l.zoomBtn.w);
        const float rightZoneStart = !pedalSwapLeftRight ? std::min(l.zoomBtn.x, l.gearBtn.x) : steerMinLeft;
        const float centerMinX    = leftZoneEnd + dp(5.0f);
        const float centerMaxX    = rightZoneStart - dp(5.0f);
        const float centerAvailW  = centerMaxX - centerMinX;

        if (centerAvailW >= dp(172.0f)) {
            const float centerMidX = (centerMinX + centerMaxX) * 0.5f;
            const float gW = std::min(dp(256.0f), centerAvailW);
            const float gH = (centerAvailW >= dp(220.0f)) ? dp(80.0f) : dp(72.0f);
            // Cockpit 7-switch strip sits directly below at [mB - dp(32) .. mB - dp(2)]
            l.gaugeClusterRect = {centerMidX - gW * 0.5f, mB - dp(36.0f) - gH, gW, gH};

            const float tGap = dp(4.0f);
            const float tModeW = (centerAvailW >= dp(200.0f)) ? dp(70.0f) : dp(62.0f);
            const float tGearW = (centerAvailW >= dp(200.0f)) ? dp(52.0f) : dp(46.0f);
            const float tTotalW = tModeW + tGearW * 2.0f + tGap * 2.0f;
            const float tStartX = centerMidX - tTotalW * 0.5f;
            const float tRowH = dp(38.0f);
            const float tRowY = l.gaugeClusterRect.y - dp(4.0f) - tRowH;
            l.transModeBtn = {tStartX, tRowY, tModeW, tRowH};
            l.gearDownBtn  = {tStartX + tModeW + tGap, tRowY, tGearW, tRowH};
            l.gearUpBtn    = {l.gearDownBtn.x + tGearW + tGap, tRowY, tGearW, tRowH};
        } else {
            // Portrait / ultra-narrow fallback: stack cleanly above aux deck across full usable width
            const float gW = std::min(dp(252.0f), usableW - dp(16.0f));
            const float gH = dp(80.0f);
            const float stripTopY = mB - dp(192.0f);
            l.gaugeClusterRect = {mL + (usableW - gW) * 0.5f, stripTopY - dp(4.0f) - gH, gW, gH};

            const float tGap = dp(6.0f);
            const float tModeW = dp(76.0f);
            const float tGearW = dp(56.0f);
            const float tTotalW = tModeW + tGearW * 2.0f + tGap * 2.0f;
            const float tStartX = mL + (usableW - tTotalW) * 0.5f;
            const float tRowH = dp(44.0f);
            const float tRowY = l.gaugeClusterRect.y - dp(6.0f) - tRowH;
            l.transModeBtn = {tStartX, tRowY, tModeW, tRowH};
            l.gearDownBtn  = {tStartX + tModeW + tGap, tRowY, tGearW, tRowH};
            l.gearUpBtn    = {l.gearDownBtn.x + tGearW + tGap, tRowY, tGearW, tRowH};
        }
    }

    // Profiler card below top-left fleet row
    const float profTop = fleetRowY + dp(54.0f);
    const float profW = std::min(dp(308.0f), usableW);
    const float profH = std::min(dp(210.0f), std::max(dp(120.0f), mB - profTop - dp(16.0f)));
    l.profilerCard = {mL, profTop, profW, profH};

    // Fast travel drawer below action strip
    const float ftTop = btnRowY + btnH + dp(8.0f);
    const float ftW = std::min(dp(248.0f), usableW);
    const float ftX = mR - ftW;
    const float ftCtrlLimitY = l.parkingBrakeBtn.y - dp(8.0f);
    const float availH = std::max(dp(160.0f), ftCtrlLimitY - ftTop);
    const float rowStride = std::min(dp(44.0f), availH / static_cast<float>(kFastTravelCount));
    const float rowH = std::max(dp(22.0f), rowStride - dp(4.0f));
    const float ftH = rowStride * static_cast<float>(kFastTravelCount) + dp(10.0f);
    l.fastTravelPanel = {ftX, ftTop, ftW, ftH};

    for (int i = 0; i < kFastTravelCount; ++i) {
        l.fastTravelItems[i] = {
            ftX + dp(6.0f),
            ftTop + dp(5.0f) + i * rowStride,
            ftW - dp(12.0f),
            rowH
        };
    }

    // Environment & Live Shader Control Panel
    const float epW = std::min(dp(282.0f), usableW);
    const float epX = mR - epW;
    const float epTop = btnRowY + btnH + dp(8.0f);
    const float epAvailH = std::max(dp(190.0f), mB - epTop - dp(8.0f));
    const float epH = std::min(dp(294.0f), epAvailH);
    l.envPanel = {epX, epTop, epW, epH};

    const float pad = dp(8.0f);
    const float rowUnit = (epH - pad * 2.0f) / 7.0f;
    const float pillH = std::max(dp(24.0f), rowUnit - dp(5.0f));
    const float innerW = epW - pad * 2.0f;
    const float halfW = (innerW - dp(6.0f)) * 0.5f;

    l.envTimeMinusBtn = {epX + pad, epTop + pad, dp(42.0f), pillH};
    l.envTimePlusBtn  = {epX + epW - pad - dp(42.0f), epTop + pad, dp(42.0f), pillH};
    l.envWeatherBtn = {epX + pad, epTop + pad + rowUnit * 1.0f, halfW, pillH};
    l.envLightsBtn  = {epX + pad + halfW + dp(6.0f), epTop + pad + rowUnit * 1.0f, halfW, pillH};
    l.envMirrorBtn = {epX + pad, epTop + pad + rowUnit * 2.0f, halfW, pillH};
    l.envWiperBtn  = {epX + pad + halfW + dp(6.0f), epTop + pad + rowUnit * 2.0f, halfW, pillH};
    const float stepBtnW = dp(40.0f);
    for (int g = 0; g < 4; ++g) {
        const float ry = epTop + pad + rowUnit * static_cast<float>(3 + g);
        l.envGradeMinusBtn[g] = {epX + epW - pad - stepBtnW * 2.0f - dp(4.0f), ry, stepBtnW, pillH};
        l.envGradePlusBtn[g]  = {epX + epW - pad - stepBtnW, ry, stepBtnW, pillH};
    }

    // Centered ETS2 Tabbed Settings Modal (CTRL / GFX / WORLD / CLOUD) with dedicated Close button
    const float spW = std::min(dp(452.0f), usableW - dp(16.0f));
    const float spH = std::min(dp(308.0f), usableH - dp(12.0f));
    const float spX = mL + (usableW - spW) * 0.5f;
    const float spTop = mT + (usableH - spH) * 0.5f;
    l.settingsPanel = {spX, spTop, spW, spH};

    const float sPad = dp(10.0f);
    l.settingsCloseBtn = {spX + spW - sPad - dp(36.0f), spTop + sPad, dp(36.0f), dp(26.0f)};

    const float tabY = spTop + sPad + dp(30.0f);
    const float tabH = dp(28.0f);
    const float sInnerW = spW - sPad * 2.0f;
    const float quarterW = (sInnerW - dp(15.0f)) / 4.0f;
    const float thirdW = (sInnerW - dp(12.0f)) / 3.0f;
    const float sHalfW = (sInnerW - dp(8.0f)) * 0.5f;

    for (int t = 0; t < 4; ++t) {
        l.settingsTabBtn[t] = {spX + sPad + static_cast<float>(t) * (quarterW + dp(5.0f)), tabY, quarterW, tabH};
    }

    const float contentTop = tabY + tabH + dp(8.0f);
    const float contentH = std::max(dp(150.0f), (spTop + spH - sPad) - contentTop);
    const float sRowUnit = contentH / 6.0f;
    const float sPillH = std::max(dp(23.0f), sRowUnit - dp(5.0f));

    // Row 0 of content: Steering Mode / FPS / Lights selector
    l.settingsSteerTiltBtn = {spX + sPad, contentTop, thirdW, sPillH};
    l.settingsSteerBtnsBtn = {spX + sPad + thirdW + dp(6.0f), contentTop, thirdW, sPillH};
    l.settingsSteerJoyBtn  = {spX + sPad + (thirdW + dp(6.0f)) * 2.0f, contentTop, thirdW, sPillH};

    // Row 1 of content: Pedal Side Swap / Invert Y (or Mirror / Dev HUD, Wiper / Wind)
    const float r2Y = contentTop + sRowUnit;
    l.settingsPedalSwapBtn = {spX + sPad, r2Y, sHalfW, sPillH};
    l.settingsInvertYBtn   = {spX + sPad + sHalfW + dp(8.0f), r2Y, sHalfW, sPillH};

    // Rows 2..5 of content: Minus / Plus stepper controls
    for (int k = 0; k < 4; ++k) {
        const float ry = contentTop + sRowUnit * static_cast<float>(2 + k);
        l.settingsMinusBtn[k] = {spX + spW - sPad - stepBtnW * 2.0f - dp(5.0f), ry, stepBtnW, sPillH};
        l.settingsPlusBtn[k]  = {spX + spW - sPad - stepBtnW, ry, stepBtnW, sPillH};
    }

    // CLOUD / RULES tab action buttons cleanly nested below status header with zero overlap
    const float cBtnH = std::min(dp(30.0f), sRowUnit * 1.02f);
    l.settingsCloudSignInBtn = {spX + sPad, contentTop + sRowUnit * 1.15f, sInnerW, cBtnH};
    l.settingsCloudSyncBtn   = {spX + sPad, contentTop + sRowUnit * 2.35f, sInnerW, cBtnH};
    l.settingsOffensesBtn    = {spX + sPad, contentTop + sRowUnit * 3.55f, sInnerW, cBtnH};
    l.settingsResetBtn       = {spX + sPad, contentTop + sRowUnit * 4.75f, sInnerW, cBtnH};

    return l;
}

// =========================================================================
// NativeSlateBatcher
// =========================================================================
NativeSlateBatcher::NativeSlateBatcher() {
    vertices_.reserve(kMaxVertices);
    drawRuns_.reserve(128);
}

NativeSlateBatcher::~NativeSlateBatcher() {
    release();
}

void NativeSlateBatcher::createFontAtlasTexture() {
    // 16 columns x 8 rows of 32x32 SDF cells -> 512 x 256 RGBA8 fallback texture
    constexpr int kCell = 32;
    constexpr int kPad = 4;
    constexpr int kScale = 3;
    constexpr int kTexW = 16 * kCell; // 512
    constexpr int kTexH = 8 * kCell;  // 256
    std::vector<uint8_t> pixels(kTexW * kTexH * 4, 0);

    bool smoothMask[kCell][kCell];

    for (int ch = 32; ch <= 126; ++ch) {
        const int idx = ch - 32;
        const int cellCol = idx % 16;
        const int cellRow = idx / 16;
        const uint8_t* glyph = kFont8x8[idx];

        auto fontBit = [&](int fx, int fy) -> bool {
            if (fx < 0 || fx >= 8 || fy < 0 || fy >= 8) return false;
            return ((glyph[fy] >> (7 - fx)) & 1) != 0;
        };

        for (int y = 0; y < kCell; ++y) {
            for (int x = 0; x < kCell; ++x) {
                const int lx = x - kPad;
                const int ly = y - kPad;
                const bool inCore = (lx >= 0 && lx < 8 * kScale && ly >= 0 && ly < 8 * kScale);
                smoothMask[y][x] = inCore ? fontBit(lx / kScale, ly / kScale) : false;
            }
        }

        for (int fy = 0; fy < 8; ++fy) {
            for (int fx = 0; fx < 8; ++fx) {
                const bool c = fontBit(fx, fy);
                const bool n = fontBit(fx, fy - 1);
                const bool s = fontBit(fx, fy + 1);
                const bool w = fontBit(fx - 1, fy);
                const bool e = fontBit(fx + 1, fy);
                const int bx = kPad + fx * kScale;
                const int by = kPad + fy * kScale;
                if (!c) {
                    if (n && w && !s && !e) smoothMask[by][bx] = true;
                    if (n && e && !s && !w) smoothMask[by][bx + 2] = true;
                    if (s && w && !n && !e) smoothMask[by + 2][bx] = true;
                    if (s && e && !n && !w) smoothMask[by + 2][bx + 2] = true;
                } else {
                    if (!n && !w && (s || e) && !fontBit(fx - 1, fy - 1)) smoothMask[by][bx] = false;
                    if (!n && !e && (s || w) && !fontBit(fx + 1, fy - 1)) smoothMask[by][bx + 2] = false;
                    if (!s && !w && (n || e) && !fontBit(fx - 1, fy + 1)) smoothMask[by + 2][bx] = false;
                    if (!s && !e && (n || w) && !fontBit(fx + 1, fy + 1)) smoothMask[by + 2][bx + 2] = false;
                }
            }
        }

        constexpr int kSearchR = 5;
        constexpr float kSpread = 4.0f;
        for (int y = 0; y < kCell; ++y) {
            for (int x = 0; x < kCell; ++x) {
                const bool inside = smoothMask[y][x];
                int bestD2 = (kSearchR + 1) * (kSearchR + 1);
                const int y0 = std::max(0, y - kSearchR);
                const int y1 = std::min(kCell - 1, y + kSearchR);
                const int x0 = std::max(0, x - kSearchR);
                const int x1 = std::min(kCell - 1, x + kSearchR);
                for (int ny = y0; ny <= y1; ++ny) {
                    const int dy = ny - y;
                    if (dy * dy >= bestD2) continue;
                    for (int nx = x0; nx <= x1; ++nx) {
                        if (smoothMask[ny][nx] != inside) {
                            const int dx = nx - x;
                            const int d2 = dx * dx + dy * dy;
                            if (d2 < bestD2) bestD2 = d2;
                        }
                    }
                }
                const float euclid = std::sqrt(static_cast<float>(bestD2));
                const float edgeDist = std::max(0.0f, euclid - 0.5f);
                const float signedDist = inside ? edgeDist : -edgeDist;
                const float norm01 = std::clamp(0.5f + signedDist / (2.0f * kSpread), 0.0f, 1.0f);
                const uint8_t alpha = static_cast<uint8_t>(std::round(norm01 * 255.0f));

                const int tx = cellCol * kCell + x;
                const int ty = cellRow * kCell + y;
                const int pBase = (ty * kTexW + tx) * 4;
                pixels[pBase + 0] = 255;
                pixels[pBase + 1] = 255;
                pixels[pBase + 2] = 255;
                pixels[pBase + 3] = alpha;
            }
        }
    }

    glGenTextures(1, &fontTexId_);
    glBindTexture(GL_TEXTURE_2D, fontTexId_);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, kTexW, kTexH, 0, GL_RGBA, GL_UNSIGNED_BYTE, pixels.data());
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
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
    if (customFontTexId_) { glDeleteTextures(1, &customFontTexId_); customFontTexId_ = 0; }
    if (splashTexId_) { glDeleteTextures(1, &splashTexId_); splashTexId_ = 0; }
    splashW_ = splashH_ = 0;
    vertices_.clear();
    drawRuns_.clear();
}

void NativeSlateBatcher::begin(int32_t viewportW, int32_t viewportH) {
    viewportW_ = std::max(1, viewportW);
    viewportH_ = std::max(1, viewportH);
    vertices_.clear();
    drawRuns_.clear();
}

void NativeSlateBatcher::uploadSplashTextureRgba(const uint8_t* rgba, int32_t width, int32_t height) {
    if (!rgba || width <= 0 || height <= 0) return;
    if (splashTexId_ == 0) {
        glGenTextures(1, &splashTexId_);
    }
    glBindTexture(GL_TEXTURE_2D, splashTexId_);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, width, height, 0, GL_RGBA, GL_UNSIGNED_BYTE, rgba);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glBindTexture(GL_TEXTURE_2D, 0);
    splashW_ = width;
    splashH_ = height;
}

void NativeSlateBatcher::uploadCustomFontAtlasRgba(const uint8_t* rgba, int32_t width, int32_t height,
                                                   const float* advances95, float capHeightRatio,
                                                   float padLeftRatio, float padTopRatio) {
    if (!rgba || !advances95 || width <= 0 || height <= 0) return;
    if (customFontTexId_ == 0) {
        glGenTextures(1, &customFontTexId_);
    }
    glBindTexture(GL_TEXTURE_2D, customFontTexId_);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, width, height, 0, GL_RGBA, GL_UNSIGNED_BYTE, rgba);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glBindTexture(GL_TEXTURE_2D, 0);

    for (int i = 0; i < 95; ++i) {
        customAdvances_[i] = std::clamp(advances95[i], 0.15f, 1.45f);
    }
    customCapRatio_ = std::clamp(capHeightRatio, 0.25f, 0.85f);
    customPadLeftRatio_ = std::clamp(padLeftRatio, 0.0f, 0.40f);
    customPadTopRatio_ = std::clamp(padTopRatio, 0.0f, 0.50f);
}

void NativeSlateBatcher::addSplashQuad(float x, float y, float w, float h,
                                       float u0, float v0, float u1, float v1,
                                       float r, float g, float b, float a) {
    if (splashTexId_ == 0) return;
    const NativeSlateVertex q0 = {x,     y,     u0, v0, r, g, b, a, 3.0f, 0.0f};
    const NativeSlateVertex q1 = {x + w, y,     u1, v0, r, g, b, a, 3.0f, 0.0f};
    const NativeSlateVertex q2 = {x + w, y + h, u1, v1, r, g, b, a, 3.0f, 0.0f};
    const NativeSlateVertex q3 = {x,     y + h, u0, v1, r, g, b, a, 3.0f, 0.0f};
    pushQuad(q0, q1, q2, q3, splashTexId_);
}

void NativeSlateBatcher::pushTri(const NativeSlateVertex& v0, const NativeSlateVertex& v1, const NativeSlateVertex& v2, GLuint texId) {
    if (vertices_.size() + 3 > kMaxVertices) return;
    const GLuint effectiveTex = (texId != 0) ? texId : fontTexId_;
    if (drawRuns_.empty() || drawRuns_.back().texId != effectiveTex) {
        drawRuns_.push_back({effectiveTex, static_cast<int32_t>(vertices_.size()), 3});
    } else {
        drawRuns_.back().count += 3;
    }
    vertices_.push_back(v0);
    vertices_.push_back(v1);
    vertices_.push_back(v2);
}

void NativeSlateBatcher::pushQuad(const NativeSlateVertex& v0, const NativeSlateVertex& v1, const NativeSlateVertex& v2, const NativeSlateVertex& v3, GLuint texId) {
    if (vertices_.size() + 6 > kMaxVertices) return;
    pushTri(v0, v1, v2, texId);
    pushTri(v0, v2, v3, texId);
}

void NativeSlateBatcher::addRect(float x, float y, float w, float h, float r, float g, float b, float a) {
    const NativeSlateVertex v0 = {x, y, 0.0f, 0.0f, r, g, b, a, 0.0f, 0.0f};
    const NativeSlateVertex v1 = {x + w, y, 0.0f, 0.0f, r, g, b, a, 0.0f, 0.0f};
    const NativeSlateVertex v2 = {x + w, y + h, 0.0f, 0.0f, r, g, b, a, 0.0f, 0.0f};
    const NativeSlateVertex v3 = {x, y + h, 0.0f, 0.0f, r, g, b, a, 0.0f, 0.0f};
    pushQuad(v0, v1, v2, v3, 0);
}

void NativeSlateBatcher::addGradientRect(float x, float y, float w, float h,
                                         float rL, float gL, float bL, float aL,
                                         float rR, float gR, float bR, float aR, bool vertical) {
    if (!vertical) {
        const NativeSlateVertex v0 = {x,     y,     0.0f, 0.0f, rL, gL, bL, aL, 0.0f, 0.0f};
        const NativeSlateVertex v1 = {x + w, y,     0.0f, 0.0f, rR, gR, bR, aR, 0.0f, 0.0f};
        const NativeSlateVertex v2 = {x + w, y + h, 0.0f, 0.0f, rR, gR, bR, aR, 0.0f, 0.0f};
        const NativeSlateVertex v3 = {x,     y + h, 0.0f, 0.0f, rL, gL, bL, aL, 0.0f, 0.0f};
        pushQuad(v0, v1, v2, v3, 0);
    } else {
        const NativeSlateVertex v0 = {x,     y,     0.0f, 0.0f, rL, gL, bL, aL, 0.0f, 0.0f};
        const NativeSlateVertex v1 = {x + w, y,     0.0f, 0.0f, rL, gL, bL, aL, 0.0f, 0.0f};
        const NativeSlateVertex v2 = {x + w, y + h, 0.0f, 0.0f, rR, gR, bR, aR, 0.0f, 0.0f};
        const NativeSlateVertex v3 = {x,     y + h, 0.0f, 0.0f, rR, gR, bR, aR, 0.0f, 0.0f};
        pushQuad(v0, v1, v2, v3, 0);
    }
}

void NativeSlateBatcher::addTri(float x0, float y0, float x1, float y1, float x2, float y2, float r, float g, float b, float a) {
    const NativeSlateVertex v0 = {x0, y0, 0.0f, 0.0f, r, g, b, a, 0.0f, 0.0f};
    const NativeSlateVertex v1 = {x1, y1, 0.0f, 0.0f, r, g, b, a, 0.0f, 0.0f};
    const NativeSlateVertex v2 = {x2, y2, 0.0f, 0.0f, r, g, b, a, 0.0f, 0.0f};
    pushTri(v0, v1, v2, 0);
}

void NativeSlateBatcher::addRoundedRect(float x, float y, float w, float h, float cornerRadius, float r, float g, float b, float a) {
    const float cr = std::clamp(cornerRadius, 0.0f, std::min(w, h) * 0.5f);
    if (cr <= 1.0f) {
        addRect(x, y, w, h, r, g, b, a);
        return;
    }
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
    addQuarterFan(x + cr,     y + cr,     2.0f * kHalfPi);
    addQuarterFan(x + w - cr, y + cr,     3.0f * kHalfPi);
    addQuarterFan(x + w - cr, y + h - cr, 0.0f);
    addQuarterFan(x + cr,     y + h - cr, 1.0f * kHalfPi);
}

void NativeSlateBatcher::addArc(float cx, float cy, float radius, float thickness, float startAngRad, float endAngRad, int segments, float r, float g, float b, float a) {
    if (radius <= 0.5f || thickness <= 0.2f || segments < 1) return;
    const float rIn = std::max(0.0f, radius - thickness * 0.5f);
    const float rOut = radius + thickness * 0.5f;
    const float span = endAngRad - startAngRad;
    for (int i = 0; i < segments; ++i) {
        const float a0 = startAngRad + span * (static_cast<float>(i) / static_cast<float>(segments));
        const float a1 = startAngRad + span * (static_cast<float>(i + 1) / static_cast<float>(segments));
        const float c0 = std::cos(a0), s0 = std::sin(a0);
        const float c1 = std::cos(a1), s1 = std::sin(a1);
        const NativeSlateVertex v0 = {cx + c0 * rIn,  cy + s0 * rIn,  0.0f, 0.0f, r, g, b, a, 0.0f, 0.0f};
        const NativeSlateVertex v1 = {cx + c0 * rOut, cy + s0 * rOut, 0.0f, 0.0f, r, g, b, a, 0.0f, 0.0f};
        const NativeSlateVertex v2 = {cx + c1 * rOut, cy + s1 * rOut, 0.0f, 0.0f, r, g, b, a, 0.0f, 0.0f};
        const NativeSlateVertex v3 = {cx + c1 * rIn,  cy + s1 * rIn,  0.0f, 0.0f, r, g, b, a, 0.0f, 0.0f};
        pushQuad(v0, v1, v2, v3, 0);
    }
}

void NativeSlateBatcher::addRoundedRectOutline(float x, float y, float w, float h, float cornerRadius, float thickness, float r, float g, float b, float a) {
    const float cr = std::clamp(cornerRadius, 0.0f, std::min(w, h) * 0.5f);
    const float t = std::max(0.8f, thickness);
    const float halfT = t * 0.5f;
    if (cr <= 1.0f) {
        addRect(x, y - halfT, w, t, r, g, b, a);
        addRect(x, y + h - halfT, w, t, r, g, b, a);
        addRect(x - halfT, y, t, h, r, g, b, a);
        addRect(x + w - halfT, y, t, h, r, g, b, a);
        return;
    }
    addRect(x + cr, y - halfT, w - 2.0f * cr, t, r, g, b, a);
    addRect(x + cr, y + h - halfT, w - 2.0f * cr, t, r, g, b, a);
    addRect(x - halfT, y + cr, t, h - 2.0f * cr, r, g, b, a);
    addRect(x + w - halfT, y + cr, t, h - 2.0f * cr, r, g, b, a);

    constexpr float kHalfPi = 1.57079632679f;
    addArc(x + cr,     y + cr,     cr, t, 2.0f * kHalfPi, 3.0f * kHalfPi, 5, r, g, b, a);
    addArc(x + w - cr, y + cr,     cr, t, 3.0f * kHalfPi, 4.0f * kHalfPi, 5, r, g, b, a);
    addArc(x + w - cr, y + h - cr, cr, t, 0.0f,           1.0f * kHalfPi, 5, r, g, b, a);
    addArc(x + cr,     y + h - cr, cr, t, 1.0f * kHalfPi, 2.0f * kHalfPi, 5, r, g, b, a);
}

void NativeSlateBatcher::addEtsCard(float x, float y, float w, float h, float cornerRadius, bool active, float accR, float accG, float accB) {
    // ETS2 Studio Glass Card: subtle ground drop shadow + sleek dark slate body + crisp top specular hairline + metallic border
    addRoundedRect(x + 1.0f, y + 3.0f, w, h, cornerRadius, 0.01f, 0.015f, 0.03f, 0.46f);
    const float bgR = active ? (0.06f + accR * 0.28f) : 0.055f;
    const float bgG = active ? (0.09f + accG * 0.28f) : 0.082f;
    const float bgB = active ? (0.14f + accB * 0.28f) : 0.124f;
    addRoundedRect(x, y, w, h, cornerRadius, bgR, bgG, bgB, active ? 0.94f : 0.89f);

    const float cr = std::min(cornerRadius, std::min(w, h) * 0.5f);
    if (w > 2.0f * cr + 4.0f) {
        addRect(x + cr + 1.0f, y + 1.3f, w - 2.0f * cr - 2.0f, 1.5f,
                active ? std::min(1.0f, accR + 0.35f) : 0.48f,
                active ? std::min(1.0f, accG + 0.35f) : 0.62f,
                active ? std::min(1.0f, accB + 0.35f) : 0.78f,
                active ? 0.88f : 0.32f);
    }
    const float br = active ? std::min(1.0f, accR * 1.15f) : 0.26f;
    const float bg = active ? std::min(1.0f, accG * 1.15f) : 0.36f;
    const float bb = active ? std::min(1.0f, accB * 1.15f) : 0.50f;
    addRoundedRectOutline(x, y, w, h, cornerRadius, active ? 1.8f : 1.2f, br, bg, bb, active ? 0.96f : 0.56f);
}

void NativeSlateBatcher::addBevelPedal(float x, float y, float w, float h, float cornerRadius, bool pressed, bool isAccel) {
    const float shiftY = pressed ? std::max(2.5f, h * 0.035f) : 0.0f;
    const float px = x;
    const float py = y + shiftY;
    const float ph = h - shiftY;

    // Outer recessed rubberized chassis housing
    addRoundedRect(x, y + 3.0f, w, h, cornerRadius, 0.01f, 0.015f, 0.03f, 0.58f);
    addRoundedRect(px, py, w, ph, cornerRadius, 0.055f, 0.075f, 0.11f, 0.95f);

    // Metallic brushed inner pad with top specular highlight
    const float inset = std::max(3.5f, w * 0.065f);
    const float padR = isAccel ? (pressed ? 0.10f : 0.09f) : (pressed ? 0.36f : 0.12f);
    const float padG = isAccel ? (pressed ? 0.36f : 0.14f) : (pressed ? 0.10f : 0.11f);
    const float padB = isAccel ? (pressed ? 0.20f : 0.18f) : (pressed ? 0.12f : 0.16f);
    addRoundedRect(px + inset, py + inset, w - 2.0f * inset, ph - 2.0f * inset,
                   std::max(3.0f, cornerRadius - inset * 0.5f), padR, padG, padB, 0.96f);

    // Semantic glow border
    const float rimR = isAccel ? (pressed ? 0.26f : 0.22f) : (pressed ? 0.98f : 0.78f);
    const float rimG = isAccel ? (pressed ? 0.96f : 0.72f) : (pressed ? 0.28f : 0.24f);
    const float rimB = isAccel ? (pressed ? 0.54f : 0.40f) : (pressed ? 0.28f : 0.26f);
    addRoundedRectOutline(px, py, w, ph, cornerRadius, pressed ? 2.2f : 1.5f, rimR, rimG, rimB, pressed ? 0.98f : 0.78f);
}

void NativeSlateBatcher::addCircle(float cx, float cy, float radius, float r, float g, float b, float a, float innerRadius) {
    const float innerRatio = (innerRadius > 0.0f && innerRadius < radius) ? (innerRadius / radius) : 0.0f;
    const NativeSlateVertex v0 = {cx - radius, cy - radius, -1.0f, -1.0f, r, g, b, a, 1.0f, innerRatio};
    const NativeSlateVertex v1 = {cx + radius, cy - radius,  1.0f, -1.0f, r, g, b, a, 1.0f, innerRatio};
    const NativeSlateVertex v2 = {cx + radius, cy + radius,  1.0f,  1.0f, r, g, b, a, 1.0f, innerRatio};
    const NativeSlateVertex v3 = {cx - radius, cy + radius, -1.0f,  1.0f, r, g, b, a, 1.0f, innerRatio};
    pushQuad(v0, v1, v2, v3, 0);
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
    pushQuad(v0, v1, v2, v3, 0);
}

float NativeSlateBatcher::measureTextWidth(float charHeightPx, const char* text) const {
    if (!text || !text[0] || charHeightPx <= 1.0f) return 0.0f;
    const size_t len = std::strlen(text);
    if (customFontTexId_ != 0) {
        float w = 0.0f;
        for (size_t i = 0; i < len; ++i) {
            const unsigned char rawCh = static_cast<unsigned char>(text[i]);
            const int idx = (rawCh >= 32 && rawCh <= 126) ? (rawCh - 32) : 0;
            w += customAdvances_[idx] * charHeightPx;
        }
        return w;
    }
    const float advance = charHeightPx * 0.84f;
    return (len > 0) ? (static_cast<float>(len - 1) * advance + charHeightPx) : 0.0f;
}

void NativeSlateBatcher::addText(float x, float y, float charHeightPx, const char* text,
                                 float r, float g, float b, float a, bool centered, float boxW) {
    if (!text || !text[0] || charHeightPx <= 1.0f) return;
    const size_t len = std::strlen(text);
    const float totalW = measureTextWidth(charHeightPx, text);
    const float startX = centered ? (x + (boxW - totalW) * 0.5f) : x;
    const float shadowOff = std::max(1.0f, charHeightPx * 0.065f);

    if (customFontTexId_ != 0) {
        constexpr float du = 1.0f / 16.0f;
        constexpr float dv = 1.0f / 8.0f;
        const float cellPxSize = charHeightPx / customCapRatio_;
        const float offLeft = customPadLeftRatio_ * cellPxSize;
        const float offTop = customPadTopRatio_ * cellPxSize;

        float cursorX = startX;
        for (size_t i = 0; i < len; ++i) {
            const unsigned char rawCh = static_cast<unsigned char>(text[i]);
            const int idx = (rawCh >= 32 && rawCh <= 126) ? (rawCh - 32) : 0;
            const float advPx = customAdvances_[idx] * charHeightPx;
            if (idx != 0) {
                const float u0 = (idx % 16) * du;
                const float v0 = (idx / 16) * dv;
                const float u1 = u0 + du;
                const float v1 = v0 + dv;

                const float gx = cursorX - offLeft;
                const float gy = y - offTop;

                const NativeSlateVertex s0 = {gx + shadowOff, gy + shadowOff, u0, v0, 0.01f, 0.02f, 0.04f, a * 0.62f, 4.0f, 0.0f};
                const NativeSlateVertex s1 = {gx + cellPxSize + shadowOff, gy + shadowOff, u1, v0, 0.01f, 0.02f, 0.04f, a * 0.62f, 4.0f, 0.0f};
                const NativeSlateVertex s2 = {gx + cellPxSize + shadowOff, gy + cellPxSize + shadowOff, u1, v1, 0.01f, 0.02f, 0.04f, a * 0.62f, 4.0f, 0.0f};
                const NativeSlateVertex s3 = {gx + shadowOff, gy + cellPxSize + shadowOff, u0, v1, 0.01f, 0.02f, 0.04f, a * 0.62f, 4.0f, 0.0f};
                pushQuad(s0, s1, s2, s3, customFontTexId_);

                const NativeSlateVertex q0 = {gx, gy, u0, v0, r, g, b, a, 4.0f, 0.0f};
                const NativeSlateVertex q1 = {gx + cellPxSize, gy, u1, v0, r, g, b, a, 4.0f, 0.0f};
                const NativeSlateVertex q2 = {gx + cellPxSize, gy + cellPxSize, u1, v1, r, g, b, a, 4.0f, 0.0f};
                const NativeSlateVertex q3 = {gx, gy + cellPxSize, u0, v1, r, g, b, a, 4.0f, 0.0f};
                pushQuad(q0, q1, q2, q3, customFontTexId_);
            }
            cursorX += advPx;
        }
        return;
    }

    // SDF fallback path
    const float advance = charHeightPx * 0.84f;
    constexpr float du = 1.0f / 16.0f;
    constexpr float dv = 1.0f / 8.0f;
    constexpr float padU = 2.5f / 512.0f;
    constexpr float padV = 2.5f / 256.0f;
    constexpr float spanU = du - 2.0f * padU;
    constexpr float spanV = dv - 2.0f * padV;

    for (size_t i = 0; i < len; ++i) {
        const unsigned char rawCh = static_cast<unsigned char>(text[i]);
        const int idx = (rawCh >= 32 && rawCh <= 126) ? (rawCh - 32) : 0;
        if (idx == 0) continue;
        const float u0 = (idx % 16) * du + padU;
        const float v0 = (idx / 16) * dv + padV;
        const float u1 = u0 + spanU;
        const float v1 = v0 + spanV;

        const float gx = startX + static_cast<float>(i) * advance;
        const float gy = y;

        const NativeSlateVertex s0 = {gx + shadowOff, gy + shadowOff, u0, v0, 0.02f, 0.03f, 0.05f, a * 0.65f, 2.0f, 0.0f};
        const NativeSlateVertex s1 = {gx + charHeightPx + shadowOff, gy + shadowOff, u1, v0, 0.02f, 0.03f, 0.05f, a * 0.65f, 2.0f, 0.0f};
        const NativeSlateVertex s2 = {gx + charHeightPx + shadowOff, gy + charHeightPx + shadowOff, u1, v1, 0.02f, 0.03f, 0.05f, a * 0.65f, 2.0f, 0.0f};
        const NativeSlateVertex s3 = {gx + shadowOff, gy + charHeightPx + shadowOff, u0, v1, 0.02f, 0.03f, 0.05f, a * 0.65f, 2.0f, 0.0f};
        pushQuad(s0, s1, s2, s3, fontTexId_);

        const NativeSlateVertex q0 = {gx, gy, u0, v0, r, g, b, a, 2.0f, 0.0f};
        const NativeSlateVertex q1 = {gx + charHeightPx, gy, u1, v0, r, g, b, a, 2.0f, 0.0f};
        const NativeSlateVertex q2 = {gx + charHeightPx, gy + charHeightPx, u1, v1, r, g, b, a, 2.0f, 0.0f};
        const NativeSlateVertex q3 = {gx, gy + charHeightPx, u0, v1, r, g, b, a, 2.0f, 0.0f};
        pushQuad(q0, q1, q2, q3, fontTexId_);
    }
}

void NativeSlateBatcher::flush(GLuint prog, GLint locViewportSize, GLint locFontTex) {
    if (!vaoId_ || vertices_.empty()) return;

    glUseProgram(prog);
    if (locViewportSize >= 0) {
        glUniform2f(locViewportSize, static_cast<float>(viewportW_), static_cast<float>(viewportH_));
    }

    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glDisable(GL_DEPTH_TEST);
    glDisable(GL_CULL_FACE);

    glBindVertexArray(vaoId_);
    glBindBuffer(GL_ARRAY_BUFFER, vboId_);
    glBufferSubData(GL_ARRAY_BUFFER, 0, vertices_.size() * sizeof(NativeSlateVertex), vertices_.data());
    glBindBuffer(GL_ARRAY_BUFFER, 0);

    GLuint boundTex = 0;
    glActiveTexture(GL_TEXTURE0);
    for (const SlateDrawRun& run : drawRuns_) {
        const GLuint tex = (run.texId != 0) ? run.texId : fontTexId_;
        if (locFontTex >= 0 && tex != 0 && tex != boundTex) {
            glBindTexture(GL_TEXTURE_2D, tex);
            glUniform1i(locFontTex, 0);
            boundTex = tex;
        }
        glDrawArrays(GL_TRIANGLES, run.offset, run.count);
    }

    glBindVertexArray(0);

    glEnable(GL_CULL_FACE);
    glEnable(GL_DEPTH_TEST);
    glDisable(GL_BLEND);
}

} // namespace gwts
