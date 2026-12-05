#include "gwts_career.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>

namespace gwts {

namespace {
constexpr float kPiF = 3.14159265f;
} // namespace

GwtsCareerSystem::GwtsCareerSystem() {
    catalog_ = {
        {FleetVehicleClass::MOTORCYCLE,      "ALPENTOUR 1250 GT",    "EXPRESS COURIER",  19500,  140,  138,  0,  225},
        {FleetVehicleClass::EXECUTIVE_SEDAN, "EUROTOURER GT 260",    "PILOT / SCOUT",    38000,  260,  420,  1,  240},
        {FleetVehicleClass::MINIVAN,         "VIANO SHUTTLE 220",    "CREW TRANSPORT",   42000,  163,  380,  2,  185},
        {FleetVehicleClass::DELIVERY_VAN,    "SPRINTER CARGO 350",   "URBAN PARCEL",     46000,  190,  440,  4,  155},
        {FleetVehicleClass::SEMI_TRUCK,      "SCANIA S730 V8 4X2",   "HEAVY TRACTOR",   135000,  730, 3500, 26,   95},
        {FleetVehicleClass::CITY_BUS,        "URBINO 12E COACH",     "INTERCITY BUS",   168000,  360, 1600, 14,  100},
        {FleetVehicleClass::FERRY_SHIP,      "CALAIS RO-RO FERRY",   "MARITIME VESSEL", 240000, 4200, 18000, 620, 42},
        {FleetVehicleClass::AIRPLANE,        "ATR-72 CARGO PROP",    "AIR FREIGHT",     320000, 5500, 9200,  18, 510}
    };
    generateOffers();
}

void GwtsCareerSystem::generateOffers() {
    offers_ = {
        {1, "PRECISION TURBINES",   "Company HQ", "Zurich Piedmont",     14200.0, 12800.0, 21.4f, 19.8f, 38400, 920},
        {2, "PORT CONTAINERS",      "Company HQ", "Calais Seaport",      -6050.0,   -50.0, 24.0f,  6.1f, 16800, 420},
        {3, "LILLE DAIRY CHILLED",  "Company HQ", "Lille Plains Hub",    -5200.0,-14200.0, 16.8f, 15.3f, 29500, 680},
        {4, "ALPINE HYDRO VALVES",  "Company HQ", "Strasbourg Gorge",     3920.0,  3920.0, 19.2f,  6.2f, 18200, 460},
        {5, "AVIONICS FREIGHT",     "Company HQ", "Regional Airport",    -2400.0, -3300.0, 11.5f,  4.4f, 13400, 340}
    };
}

bool GwtsCareerSystem::isVehicleOwned(FleetVehicleClass cls) const {
    const uint32_t bit = 1u << static_cast<uint32_t>(cls);
    return (ownedMask & bit) != 0;
}

void GwtsCareerSystem::markVehicleOwned(FleetVehicleClass cls) {
    ownedMask |= (1u << static_cast<uint32_t>(cls));
}

void GwtsCareerSystem::updateProximityAndDeliveries(double playerX, double playerZ, double speedMps, double dtSec) {
    if (jobCompletionBannerVisible) {
        jobCompletionTimerSec -= static_cast<float>(dtSec);
        if (jobCompletionTimerSec <= 0.0f) {
            jobCompletionBannerVisible = false;
        }
    }

    const double bayDx = playerX - kPickupBayX;
    const double bayDz = playerZ - kPickupBayZ;
    const double bayDist = std::hypot(bayDx, bayDz);
    const bool wasInBay = insidePickupBay;
    insidePickupBay = (bayDist <= 11.5);

    if (screenMode == CareerScreenMode::IN_WORLD && !hasActiveJob && insidePickupBay && !wasInBay && speedMps < 5.5) {
        screenMode = CareerScreenMode::PICKUP_JOB_BOARD;
    }

    if (hasActiveJob) {
        const double dDx = playerX - activeJob.destX;
        const double dDz = playerZ - activeJob.destZ;
        if (std::hypot(dDx, dDz) <= 18.0 && speedMps < 3.0) {
            balanceEur += activeJob.payoutEur;
            xp += activeJob.rewardXp;
            level = 1 + xp / 1000;
            jobsCompleted++;
            lastCompletedPayout = activeJob.payoutEur;
            hasActiveJob = false;
            jobCompletionBannerVisible = true;
            jobCompletionTimerSec = 5.5f;
        }
    }
}

void GwtsCareerSystem::emblemPalette(int32_t emblemId, float& r, float& g, float& b) {
    static constexpr float kCols[16][3] = {
        {0.22f, 0.72f, 1.00f}, {0.96f, 0.62f, 0.16f}, {0.22f, 0.86f, 0.52f}, {0.92f, 0.28f, 0.28f},
        {0.44f, 0.66f, 1.00f}, {0.98f, 0.80f, 0.22f}, {0.26f, 0.88f, 0.88f}, {0.82f, 0.42f, 0.96f},
        {0.96f, 0.48f, 0.22f}, {0.32f, 0.90f, 0.36f}, {0.30f, 0.74f, 0.98f}, {0.96f, 0.36f, 0.56f},
        {0.58f, 0.88f, 0.34f}, {0.98f, 0.72f, 0.28f}, {0.38f, 0.64f, 0.98f}, {0.94f, 0.94f, 0.98f}
    };
    const int idx = ((emblemId % 16) + 16) % 16;
    r = kCols[idx][0];
    g = kCols[idx][1];
    b = kCols[idx][2];
}

void GwtsCareerSystem::drawVectorEmblem(NativeSlateBatcher& batcher, float cx, float cy, float radius,
                                        int32_t emblemId, float accentR, float accentG, float accentB) {
    const int id = ((emblemId % 16) + 16) % 16;
    batcher.addCircle(cx, cy, radius, 0.08f, 0.12f, 0.18f, 0.96f, 0.0f);
    batcher.addCircle(cx, cy, radius, accentR, accentG, accentB, 0.94f, radius * 0.86f);

    const float r = radius * 0.62f;
    switch (id) {
        case 0: // Euro Star Crest
            for (int k = 0; k < 6; ++k) {
                const float a = k * (kPiF / 3.0f) - kPiF * 0.5f;
                batcher.addTri(cx + std::cos(a) * r, cy + std::sin(a) * r,
                               cx + std::cos(a + 0.5f) * (r * 0.36f), cy + std::sin(a + 0.5f) * (r * 0.36f),
                               cx + std::cos(a - 0.5f) * (r * 0.36f), cy + std::sin(a - 0.5f) * (r * 0.36f),
                               0.96f, 0.98f, 1.0f, 1.0f);
            }
            break;
        case 1: // Alpine Peak
            batcher.addTri(cx, cy - r * 0.9f, cx - r * 0.85f, cy + r * 0.65f, cx + r * 0.85f, cy + r * 0.65f,
                           accentR, accentG, accentB, 0.96f);
            batcher.addTri(cx, cy - r * 0.9f, cx - r * 0.34f, cy - r * 0.25f, cx + r * 0.34f, cy - r * 0.25f,
                           0.96f, 0.98f, 1.0f, 1.0f);
            break;
        case 2: // Compass Wheel
            batcher.addCircle(cx, cy, r * 0.78f, accentR, accentG, accentB, 0.95f, r * 0.54f);
            batcher.addRect(cx - r * 0.85f, cy - r * 0.12f, r * 1.7f, r * 0.24f, 0.96f, 0.98f, 1.0f, 1.0f);
            batcher.addRect(cx - r * 0.12f, cy - r * 0.85f, r * 0.24f, r * 1.7f, 0.96f, 0.98f, 1.0f, 1.0f);
            break;
        case 3: // Lightning Freight
            batcher.addTri(cx + r * 0.15f, cy - r * 0.95f, cx - r * 0.55f, cy + r * 0.08f, cx + r * 0.12f, cy + r * 0.08f, 0.98f, 0.90f, 0.32f, 1.0f);
            batcher.addTri(cx - r * 0.15f, cy + r * 0.95f, cx + r * 0.55f, cy - r * 0.08f, cx - r * 0.12f, cy - r * 0.08f, 0.98f, 0.90f, 0.32f, 1.0f);
            break;
        case 4: // Twin Chevron Express
            batcher.addTri(cx + r * 0.7f, cy, cx - r * 0.15f, cy - r * 0.75f, cx - r * 0.15f, cy + r * 0.75f, accentR, accentG, accentB, 1.0f);
            batcher.addTri(cx + r * 0.1f, cy, cx - r * 0.75f, cy - r * 0.55f, cx - r * 0.75f, cy + r * 0.55f, 0.96f, 0.98f, 1.0f, 0.95f);
            break;
        case 5: // Crown Haul
            batcher.addRect(cx - r * 0.75f, cy + r * 0.20f, r * 1.50f, r * 0.42f, accentR, accentG, accentB, 1.0f);
            for (int k = -1; k <= 1; ++k) {
                batcher.addTri(cx + k * r * 0.48f, cy - r * 0.72f, cx + k * r * 0.48f - r * 0.25f, cy + r * 0.22f,
                               cx + k * r * 0.48f + r * 0.25f, cy + r * 0.22f, 0.98f, 0.96f, 0.88f, 1.0f);
            }
            break;
        case 6: // Maritime Anchor
            batcher.addRect(cx - r * 0.11f, cy - r * 0.78f, r * 0.22f, r * 1.48f, 0.95f, 0.98f, 1.0f, 1.0f);
            batcher.addRect(cx - r * 0.58f, cy - r * 0.42f, r * 1.16f, r * 0.20f, 0.95f, 0.98f, 1.0f, 1.0f);
            batcher.addArc(cx, cy + r * 0.15f, r * 0.62f, r * 0.20f, 0.15f, kPiF - 0.15f, 10, accentR, accentG, accentB, 1.0f);
            break;
        case 7: // Viking Shield
            batcher.addTri(cx - r * 0.72f, cy - r * 0.60f, cx + r * 0.72f, cy - r * 0.60f, cx, cy + r * 0.92f, accentR, accentG, accentB, 0.96f);
            batcher.addRect(cx - r * 0.10f, cy - r * 0.58f, r * 0.20f, r * 1.25f, 0.98f, 0.98f, 1.0f, 1.0f);
            batcher.addRect(cx - r * 0.56f, cy - r * 0.18f, r * 1.12f, r * 0.20f, 0.98f, 0.98f, 1.0f, 1.0f);
            break;
        case 8: // Twin Exhaust / Piston
            batcher.addCircle(cx - r * 0.34f, cy - r * 0.18f, r * 0.34f, accentR, accentG, accentB, 1.0f, r * 0.16f);
            batcher.addCircle(cx + r * 0.34f, cy + r * 0.18f, r * 0.34f, 0.96f, 0.98f, 1.0f, 1.0f, r * 0.16f);
            break;
        case 9: // Pine Forestry
            batcher.addTri(cx, cy - r * 0.92f, cx - r * 0.65f, cy + r * 0.10f, cx + r * 0.65f, cy + r * 0.10f, accentR, accentG, accentB, 1.0f);
            batcher.addTri(cx, cy - r * 0.35f, cx - r * 0.78f, cy + r * 0.65f, cx + r * 0.78f, cy + r * 0.65f, 0.92f, 0.98f, 0.94f, 0.95f);
            break;
        case 10: // Atlas Meridian
            batcher.addCircle(cx, cy, r * 0.76f, accentR, accentG, accentB, 1.0f, r * 0.58f);
            batcher.addRect(cx - r * 0.76f, cy - r * 0.08f, r * 1.52f, r * 0.16f, 0.96f, 0.98f, 1.0f, 0.95f);
            batcher.addCircle(cx, cy, r * 0.24f, 0.96f, 0.98f, 1.0f, 1.0f, 0.0f);
            break;
        case 11: // Condor Wings
            batcher.addTri(cx, cy + r * 0.35f, cx - r * 0.95f, cy - r * 0.55f, cx - r * 0.20f, cy - r * 0.15f, accentR, accentG, accentB, 1.0f);
            batcher.addTri(cx, cy + r * 0.35f, cx + r * 0.95f, cy - r * 0.55f, cx + r * 0.20f, cy - r * 0.15f, accentR, accentG, accentB, 1.0f);
            batcher.addTri(cx, cy - r * 0.65f, cx - r * 0.22f, cy + r * 0.65f, cx + r * 0.22f, cy + r * 0.65f, 0.96f, 0.98f, 1.0f, 1.0f);
            break;
        case 12: // Steel Gear
            for (int t = 0; t < 8; ++t) {
                const float a = t * (kPiF / 4.0f);
                batcher.addLine(cx + std::cos(a) * (r * 0.45f), cy + std::sin(a) * (r * 0.45f),
                                cx + std::cos(a) * (r * 0.88f), cy + std::sin(a) * (r * 0.88f),
                                std::max(2.0f, r * 0.22f), accentR, accentG, accentB, 1.0f);
            }
            batcher.addCircle(cx, cy, r * 0.55f, 0.96f, 0.98f, 1.0f, 1.0f, r * 0.28f);
            break;
        case 13: // Laurel Highway
            batcher.addArc(cx, cy, r * 0.70f, r * 0.22f, 0.5f, kPiF * 1.45f, 10, accentR, accentG, accentB, 1.0f);
            batcher.addArc(cx, cy, r * 0.70f, r * 0.22f, -kPiF * 0.45f, 0.5f, 10, accentR, accentG, accentB, 1.0f);
            batcher.addTri(cx, cy - r * 0.55f, cx - r * 0.32f, cy + r * 0.55f, cx + r * 0.32f, cy + r * 0.55f, 0.96f, 0.98f, 1.0f, 1.0f);
            break;
        case 14: // Euro Rail / Bridge Arch
            batcher.addArc(cx, cy + r * 0.35f, r * 0.75f, r * 0.22f, kPiF, kPiF * 2.0f, 10, accentR, accentG, accentB, 1.0f);
            batcher.addRect(cx - r * 0.82f, cy + r * 0.30f, r * 1.64f, r * 0.20f, 0.96f, 0.98f, 1.0f, 1.0f);
            batcher.addRect(cx - r * 0.35f, cy - r * 0.42f, r * 0.16f, r * 0.72f, 0.96f, 0.98f, 1.0f, 0.92f);
            batcher.addRect(cx + r * 0.19f, cy - r * 0.42f, r * 0.16f, r * 0.72f, 0.96f, 0.98f, 1.0f, 0.92f);
            break;
        default: // Diamond Logistics
            batcher.addTri(cx, cy - r * 0.90f, cx - r * 0.78f, cy, cx + r * 0.78f, cy, accentR, accentG, accentB, 1.0f);
            batcher.addTri(cx, cy + r * 0.90f, cx - r * 0.78f, cy, cx + r * 0.78f, cy, 0.96f, 0.98f, 1.0f, 0.95f);
            break;
    }
}

CareerHudRects GwtsCareerSystem::computeLayout(const SlateHudLayout& base) {
    CareerHudRects r{};
    const float s = base.scale;
    auto dp = [s](float v) { return v * s; };

    const float usableW = std::max(dp(280.0f), base.vpW - base.safeLeft - base.safeRight);
    const float usableH = std::max(dp(220.0f), base.vpH - base.safeTop - base.safeBottom);
    const float mL = base.safeLeft;
    const float mT = base.safeTop;

    // 1. Home Splash CTA (single clean button, no duplicate guest entry!)
    const float playW = std::min(dp(250.0f), usableW * 0.55f);
    const float playH = dp(52.0f);
    r.homePlayBtn = {
        mL + (usableW - playW) * 0.5f,
        mT + usableH * 0.64f,
        playW,
        playH
    };

    // 2. Company Setup Modal (Left preview + presets/emblems + virtual keyboard)
    const float cpW = std::min(dp(640.0f), usableW - dp(24.0f));
    const float cpH = std::min(dp(340.0f), usableH - dp(24.0f));
    const float cpX = mL + (usableW - cpW) * 0.5f;
    const float cpY = mT + (usableH - cpH) * 0.5f;
    r.companyPanel = {cpX, cpY, cpW, cpH};

    const float pad = dp(10.0f);
    // 6 Preset buttons in 3x2 grid on top-right of company modal
    const float preAreaX = cpX + cpW * 0.36f;
    const float preAreaW = cpW * 0.64f - pad;
    const float preW = (preAreaW - dp(8.0f)) / 3.0f;
    const float preH = dp(24.0f);
    for (int i = 0; i < 6; ++i) {
        const int col = i % 3;
        const int row = i / 3;
        r.companyPresetBtn[i] = {
            preAreaX + col * (preW + dp(4.0f)),
            cpY + dp(42.0f) + row * (preH + dp(4.0f)),
            preW, preH
        };
    }

    // 16 Vector emblems in 8x2 grid in middle band
    const float embAreaW = cpW - pad * 2.0f;
    const float embGap = dp(5.0f);
    const float embSize = std::min(dp(34.0f), (embAreaW - embGap * 7.0f) / 8.0f);
    const float embStartX = cpX + (cpW - (embSize * 8.0f + embGap * 7.0f)) * 0.5f;
    const float embY0 = cpY + dp(104.0f);
    for (int i = 0; i < 16; ++i) {
        const int col = i % 8;
        const int row = i / 8;
        r.companyEmblemBtn[i] = {
            embStartX + col * (embSize + embGap),
            embY0 + row * (embSize + dp(4.0f)),
            embSize, embSize
        };
    }

    // Compact 28-key virtual keyboard (A-Z, SPACE, BKSP) in 14x2 grid
    const float kbY0 = embY0 + (embSize + dp(4.0f)) * 2.0f + dp(6.0f);
    const float kbAvailW = cpW - pad * 2.0f;
    const float keyGap = dp(3.0f);
    const float keyW = (kbAvailW - keyGap * 13.0f) / 14.0f;
    const float keyH = std::max(dp(22.0f), std::min(dp(28.0f), (cpY + cpH - dp(54.0f) - kbY0) * 0.48f));
    for (int i = 0; i < 28; ++i) {
        const int col = i % 14;
        const int row = i / 14;
        r.companyKeyBtn[i] = {
            cpX + pad + col * (keyW + keyGap),
            kbY0 + row * (keyH + dp(3.5f)),
            keyW, keyH
        };
    }

    const float cfW = std::min(dp(260.0f), cpW - pad * 2.0f);
    r.companyConfirmBtn = {
        cpX + (cpW - cfW) * 0.5f,
        cpY + cpH - dp(44.0f),
        cfW, dp(36.0f)
    };

    // 3. Showroom Dealership Bar (bottom-anchored so 3D vehicle turntable fills center screen!)
    const float srW = std::min(dp(580.0f), usableW - dp(24.0f));
    const float srH = dp(112.0f);
    const float srX = mL + (usableW - srW) * 0.5f;
    const float srY = base.vpH - base.safeBottom - srH - dp(12.0f);
    r.showroomPanel = {srX, srY, srW, srH};
    r.showroomPrevBtn = {srX + dp(10.0f), srY + dp(14.0f), dp(48.0f), dp(48.0f)};
    r.showroomNextBtn = {srX + srW - dp(58.0f), srY + dp(14.0f), dp(48.0f), dp(48.0f)};
    r.showroomActionBtn = {srX + srW - dp(188.0f), srY + srH - dp(44.0f), dp(176.0f), dp(36.0f)};
    r.showroomBackBtn = {srX + dp(12.0f), srY + srH - dp(44.0f), dp(116.0f), dp(36.0f)};

    // 4. In-World Pickup Bay Prompt & Job Board
    const float ppW = std::min(dp(280.0f), usableW * 0.65f);
    r.pickupPromptBtn = {
        mL + (usableW - ppW) * 0.5f,
        base.compassTape.y + base.compassTape.h + dp(10.0f),
        ppW, dp(42.0f)
    };
    // Showroom quick shortcut below topLeftBadge
    r.showroomQuickBtn = {
        base.topLeftBadge.x,
        base.topLeftBadge.y + base.topLeftBadge.h + dp(6.0f),
        dp(96.0f), dp(30.0f)
    };

    // Blinkers + Hazard + Lights + Horn cockpit strip beside bottom-center (Zuuks / Wanda style)
    const float cBtnW = dp(38.0f), cBtnH = dp(32.0f), cGap = dp(5.0f);
    const float totalStripW = cBtnW * 5.0f + cGap * 4.0f;
    const float stripX = mL + (usableW - totalStripW) * 0.5f;
    const float stripY = base.vpH - base.safeBottom - cBtnH - dp(8.0f);
    r.blinkerLeftBtn  = {stripX + (cBtnW + cGap) * 0.0f, stripY, cBtnW, cBtnH};
    r.hazardBtn       = {stripX + (cBtnW + cGap) * 1.0f, stripY, cBtnW, cBtnH};
    r.blinkerRightBtn = {stripX + (cBtnW + cGap) * 2.0f, stripY, cBtnW, cBtnH};
    r.lightsQuickBtn  = {stripX + (cBtnW + cGap) * 3.0f, stripY, cBtnW, cBtnH};
    r.hornBtn         = {stripX + (cBtnW + cGap) * 4.0f, stripY, cBtnW, cBtnH};

    // Job Board modal (when parked inside Pickup Bay)
    const float jbW = std::min(dp(500.0f), usableW - dp(24.0f));
    const float jbH = std::min(dp(300.0f), usableH - dp(24.0f));
    const float jbX = mL + (usableW - jbW) * 0.5f;
    const float jbY = mT + (usableH - jbH) * 0.5f;
    r.jobBoardPanel = {jbX, jbY, jbW, jbH};
    r.jobCloseBtn = {jbX + jbW - dp(86.0f), jbY + dp(8.0f), dp(76.0f), dp(28.0f)};
    const float jRowH = (jbH - dp(54.0f)) / 5.0f;
    for (int i = 0; i < 5; ++i) {
        r.jobCardBtn[i] = {
            jbX + dp(10.0f),
            jbY + dp(44.0f) + i * jRowH,
            jbW - dp(20.0f),
            jRowH - dp(5.0f)
        };
    }

    return r;
}

void GwtsCareerSystem::renderCareerOverlay(NativeSlateBatcher& batcher, const SlateHudLayout& base,
                                           const CareerHudRects& rects, double simTimeSec,
                                           double playerX, double playerZ, float playerYawRad,
                                           FleetVehicleClass activeClass, bool headlightsOn, bool highBeamOn) const {
    const float s = base.scale;
    auto dp = [s](float v) { return v * s; };
    const float titleH = dp(16.0f);
    const float textH  = dp(10.5f);
    const float smallH = dp(8.6f);
    const float microH = dp(7.0f);
    char buf[128];

    float embR = 0.22f, embG = 0.72f, embB = 1.00f;
    emblemPalette(selectedEmblemId, embR, embG, embB);

    if (screenMode == CareerScreenMode::SPLASH_HOME) {
        // Sleek ETS2 / Zuuks / Wanda full-screen dark translucent vignette + Hero Logo Card
        batcher.addRect(0.0f, 0.0f, base.vpW, base.vpH, 0.03f, 0.05f, 0.09f, 0.62f);

        const float cardW = std::min(dp(420.0f), base.vpW - dp(40.0f));
        const float cardH = dp(170.0f);
        const float cardX = (base.vpW - cardW) * 0.5f;
        const float cardY = base.safeTop + dp(34.0f);
        batcher.addEtsCard(cardX, cardY, cardW, cardH, dp(14.0f), true, 0.22f, 0.68f, 1.00f);

        drawVectorEmblem(batcher, cardX + cardW * 0.5f, cardY + dp(40.0f), dp(24.0f),
                         selectedEmblemId, 0.24f, 0.78f, 1.00f);
        batcher.addText(cardX, cardY + dp(74.0f), titleH, "GWTS EUROPE", 0.98f, 0.99f, 1.00f, 1.0f, true, cardW);
        batcher.addText(cardX, cardY + dp(102.0f), smallH,
                        "CONTINENTAL TRUCK & TRANSIT SIMULATOR", 0.56f, 0.84f, 1.00f, 0.96f, true, cardW);
        batcher.addText(cardX, cardY + dp(128.0f), microH,
                        "64 KM EUROPE MAP  |  SHOWROOM  |  YARD FREIGHT DISPATCH",
                        0.72f, 0.82f, 0.94f, 0.86f, true, cardW);

        const HudRect& pb = rects.homePlayBtn;
        batcher.addEtsCard(pb.x, pb.y, pb.w, pb.h, dp(12.0f), true, 0.18f, 0.76f, 0.44f);
        batcher.addText(pb.x, pb.y + (pb.h - dp(12.0f)) * 0.5f, dp(12.0f),
                        companyFounded ? "CONTINUE CAREER" : "START CAREER",
                        0.98f, 1.00f, 0.98f, 1.0f, true, pb.w);
        return;
    }

    if (screenMode == CareerScreenMode::COMPANY_SETUP) {
        batcher.addRect(0.0f, 0.0f, base.vpW, base.vpH, 0.02f, 0.04f, 0.08f, 0.70f);
        const HudRect& cp = rects.companyPanel;
        batcher.addEtsCard(cp.x, cp.y, cp.w, cp.h, dp(14.0f), false, embR, embG, embB);

        batcher.addText(cp.x + dp(12.0f), cp.y + dp(10.0f), textH,
                        "FOUND YOUR TRANSPORT COMPANY", 0.96f, 0.98f, 1.00f, 1.0f);
        std::snprintf(buf, sizeof(buf), "CAPITAL: EUR %lld", static_cast<long long>(balanceEur));
        batcher.addText(cp.x + cp.w - dp(148.0f), cp.y + dp(11.0f), smallH, buf, 0.32f, 0.92f, 0.54f, 1.0f);

        // Live emblem + active company name card on left
        const float boxW = cp.w * 0.31f;
        batcher.addRoundedRect(cp.x + dp(12.0f), cp.y + dp(34.0f), boxW, dp(60.0f), dp(8.0f), 0.05f, 0.08f, 0.14f, 0.92f);
        drawVectorEmblem(batcher, cp.x + dp(38.0f), cp.y + dp(64.0f), dp(19.0f), selectedEmblemId, embR, embG, embB);
        batcher.addText(cp.x + dp(64.0f), cp.y + dp(46.0f), microH, "COMPANY NAME", 0.55f, 0.75f, 0.95f, 0.9f);
        batcher.addText(cp.x + dp(64.0f), cp.y + dp(62.0f), smallH * 0.92f,
                        companyName.empty() ? "_" : companyName.c_str(), 0.98f, 0.99f, 1.00f, 1.0f);

        // 6 European Preset names
        static const char* kPresets[6] = {
            "EUROTRANS", "ALPINE HAUL", "NORDIC LINE",
            "RHINE CARGO", "CALAIS PORT", "MILAN FREIGHT"
        };
        for (int i = 0; i < 6; ++i) {
            const HudRect& pr = rects.companyPresetBtn[i];
            const bool active = (companyName == kPresets[i]);
            batcher.addEtsCard(pr.x, pr.y, pr.w, pr.h, dp(6.0f), active, embR, embG, embB);
            batcher.addText(pr.x, pr.y + (pr.h - microH) * 0.5f, microH, kPresets[i], 0.95f, 0.97f, 1.0f, 1.0f, true, pr.w);
        }

        // 16 Vector Emblem choices
        for (int i = 0; i < 16; ++i) {
            const HudRect& er = rects.companyEmblemBtn[i];
            float r, g, b;
            emblemPalette(i, r, g, b);
            const bool sel = (i == selectedEmblemId);
            batcher.addEtsCard(er.x, er.y, er.w, er.h, dp(7.0f), sel, r, g, b);
            drawVectorEmblem(batcher, er.cx(), er.cy(), er.w * 0.38f, i, r, g, b);
        }

        // Compact 28-key Virtual Keyboard (A..Z, SPC, DEL)
        static const char* kKeys[28] = {
            "A","B","C","D","E","F","G","H","I","J","K","L","M","N",
            "O","P","Q","R","S","T","U","V","W","X","Y","Z","_","<"
        };
        for (int i = 0; i < 28; ++i) {
            const HudRect& kr = rects.companyKeyBtn[i];
            const bool isDel = (i == 27);
            batcher.addRoundedRect(kr.x, kr.y, kr.w, kr.h, dp(5.0f),
                                   isDel ? 0.36f : 0.12f, isDel ? 0.14f : 0.18f, isDel ? 0.16f : 0.28f, 0.92f);
            batcher.addText(kr.x, kr.y + (kr.h - microH) * 0.5f, microH, kKeys[i], 0.96f, 0.98f, 1.0f, 1.0f, true, kr.w);
        }

        const HudRect& cb = rects.companyConfirmBtn;
        batcher.addEtsCard(cb.x, cb.y, cb.w, cb.h, dp(9.0f), true, 0.20f, 0.78f, 0.46f);
        batcher.addText(cb.x, cb.y + (cb.h - smallH) * 0.5f, smallH,
                        "OPEN VEHICLE SHOWROOM", 0.98f, 1.0f, 0.98f, 1.0f, true, cb.w);
        return;
    }

    if (screenMode == CareerScreenMode::SHOWROOM) {
        const auto& item = catalog_[std::clamp(showroomIndex, 0, static_cast<int>(catalog_.size()) - 1)];
        const bool owned = isVehicleOwned(item.vehicleClass);
        const bool canAfford = (balanceEur >= item.priceEur);

        // Top showroom header ribbon
        const float topW = std::min(dp(380.0f), base.vpW - dp(24.0f));
        const float topX = (base.vpW - topW) * 0.5f;
        const float topY = base.safeTop + dp(10.0f);
        batcher.addEtsCard(topX, topY, topW, dp(42.0f), dp(10.0f), false, embR, embG, embB);
        drawVectorEmblem(batcher, topX + dp(22.0f), topY + dp(21.0f), dp(13.0f), selectedEmblemId, embR, embG, embB);
        batcher.addText(topX + dp(42.0f), topY + dp(8.0f), smallH, "EUROPEAN SHOWROOM", 0.96f, 0.98f, 1.0f, 1.0f);
        std::snprintf(buf, sizeof(buf), "BANK: EUR %lld", static_cast<long long>(balanceEur));
        batcher.addText(topX + dp(42.0f), topY + dp(23.0f), microH, buf, 0.34f, 0.92f, 0.54f, 1.0f);

        const HudRect& sp = rects.showroomPanel;
        batcher.addEtsCard(sp.x, sp.y, sp.w, sp.h, dp(12.0f), false, 0.22f, 0.66f, 0.98f);

        batcher.addEtsCard(rects.showroomPrevBtn.x, rects.showroomPrevBtn.y, rects.showroomPrevBtn.w, rects.showroomPrevBtn.h, dp(9.0f), false, 0.24f, 0.62f, 0.96f);
        batcher.addText(rects.showroomPrevBtn.x, rects.showroomPrevBtn.y + dp(15.0f), textH, "<", 0.98f, 0.98f, 1.0f, 1.0f, true, rects.showroomPrevBtn.w);

        batcher.addEtsCard(rects.showroomNextBtn.x, rects.showroomNextBtn.y, rects.showroomNextBtn.w, rects.showroomNextBtn.h, dp(9.0f), false, 0.24f, 0.62f, 0.96f);
        batcher.addText(rects.showroomNextBtn.x, rects.showroomNextBtn.y + dp(15.0f), textH, ">", 0.98f, 0.98f, 1.0f, 1.0f, true, rects.showroomNextBtn.w);

        const float midX = sp.x + dp(68.0f);
        const float midW = sp.w - dp(136.0f);
        batcher.addText(midX, sp.y + dp(10.0f), textH, item.title, 0.98f, 0.99f, 1.0f, 1.0f, true, midW);
        std::snprintf(buf, sizeof(buf), "%s  |  %d HP  |  %d NM  |  %dT  |  %d KMH",
                      item.category, item.powerHp, item.torqueNm, item.payloadTons, item.topSpeedKmh);
        batcher.addText(midX, sp.y + dp(31.0f), microH, buf, 0.64f, 0.84f, 1.00f, 0.95f, true, midW);

        if (ownedMask != 0) {
            batcher.addEtsCard(rects.showroomBackBtn.x, rects.showroomBackBtn.y, rects.showroomBackBtn.w, rects.showroomBackBtn.h, dp(8.0f), false, 0.42f, 0.56f, 0.72f);
            batcher.addText(rects.showroomBackBtn.x, rects.showroomBackBtn.y + dp(11.0f), microH, "RETURN HQ", 0.92f, 0.96f, 1.0f, 1.0f, true, rects.showroomBackBtn.w);
        }

        const HudRect& ab = rects.showroomActionBtn;
        if (owned) {
            batcher.addEtsCard(ab.x, ab.y, ab.w, ab.h, dp(8.0f), true, 0.20f, 0.76f, 0.46f);
            batcher.addText(ab.x, ab.y + dp(11.0f), smallH, "DRIVE FROM HQ", 0.98f, 1.0f, 0.98f, 1.0f, true, ab.w);
        } else {
            batcher.addEtsCard(ab.x, ab.y, ab.w, ab.h, dp(8.0f), canAfford,
                               canAfford ? 0.92f : 0.48f, canAfford ? 0.60f : 0.22f, canAfford ? 0.18f : 0.22f);
            std::snprintf(buf, sizeof(buf), "BUY EUR %d", item.priceEur);
            batcher.addText(ab.x, ab.y + dp(11.0f), smallH, buf, 0.98f, 0.98f, 1.0f, canAfford ? 1.0f : 0.55f, true, ab.w);
        }
        return;
    }

    // In-World Career Strip: Showroom quick button + Bank + Company badge
    {
        const HudRect& sq = rects.showroomQuickBtn;
        batcher.addEtsCard(sq.x, sq.y, sq.w, sq.h, dp(7.0f), false, 0.92f, 0.60f, 0.18f);
        drawVectorEmblem(batcher, sq.x + dp(14.0f), sq.cy(), dp(8.5f), selectedEmblemId, embR, embG, embB);
        batcher.addText(sq.x + dp(25.0f), sq.y + (sq.h - microH) * 0.5f, microH, "SHOWROOM", 0.96f, 0.98f, 1.0f, 1.0f);

        std::snprintf(buf, sizeof(buf), "EUR %lld  |  LV %d", static_cast<long long>(balanceEur), level);
        batcher.addText(sq.x + sq.w + dp(8.0f), sq.y + (sq.h - microH) * 0.5f, microH, buf, 0.38f, 0.94f, 0.56f, 0.98f);
    }

    // Active Objective / Highlighted Yard Pickup Bay GPS Prompt (ETS2 Route Advisor)
    if (screenMode == CareerScreenMode::IN_WORLD) {
        const HudRect& pp = rects.pickupPromptBtn;
        if (jobCompletionBannerVisible) {
            batcher.addEtsCard(pp.x, pp.y, pp.w, pp.h, dp(10.0f), true, 0.22f, 0.86f, 0.48f);
            std::snprintf(buf, sizeof(buf), "DELIVERY COMPLETE! +EUR %d", lastCompletedPayout);
            batcher.addText(pp.x, pp.y + dp(14.0f), smallH, buf, 0.98f, 1.0f, 0.98f, 1.0f, true, pp.w);
        } else if (hasActiveJob) {
            const double dx = activeJob.destX - playerX;
            const double dz = activeJob.destZ - playerZ;
            const double distKm = std::hypot(dx, dz) / 1000.0;
            const double targetYaw = std::atan2(-dz, dx);
            double relAng = std::fmod(targetYaw - playerYawRad + 3.14159265, 6.2831853);
            if (relAng < 0.0) relAng += 6.2831853;
            relAng -= 3.14159265;
            batcher.addEtsCard(pp.x, pp.y, pp.w, pp.h, dp(10.0f), false, 0.24f, 0.72f, 0.98f);
            std::snprintf(buf, sizeof(buf), "%s -> %s (%.1f KM)", activeJob.cargoName, activeJob.destinationName, distKm);
            batcher.addText(pp.x + dp(18.0f), pp.y + dp(8.0f), microH, buf, 0.96f, 0.98f, 1.0f, 1.0f);
            std::snprintf(buf, sizeof(buf), "PAYOUT EUR %d  |  REL %+.0f DEG", activeJob.payoutEur, relAng * 57.2958);
            batcher.addText(pp.x + dp(18.0f), pp.y + dp(23.0f), microH * 0.9f, buf, 0.36f, 0.92f, 0.56f, 0.95f);
        } else {
            const double bayDist = std::hypot(kPickupBayX - playerX, kPickupBayZ - playerZ);
            const bool pulse = std::sin(simTimeSec * 4.5) > 0.0;
            batcher.addEtsCard(pp.x, pp.y, pp.w, pp.h, dp(10.0f), insidePickupBay || pulse,
                               insidePickupBay ? 0.20f : 0.92f, insidePickupBay ? 0.86f : 0.62f, insidePickupBay ? 0.48f : 0.16f);
            if (insidePickupBay) {
                batcher.addText(pp.x, pp.y + dp(14.0f), smallH, "IN PICKUP BAY - TAP FOR JOBS", 0.98f, 1.0f, 0.98f, 1.0f, true, pp.w);
            } else {
                std::snprintf(buf, sizeof(buf), "DRIVE INTO HQ PICKUP BAY (%.0f M)", bayDist);
                batcher.addText(pp.x, pp.y + dp(14.0f), microH, buf, 0.98f, 0.96f, 0.86f, 1.0f, true, pp.w);
            }
        }

        // Zuuks / Wanda bottom cockpit switch strip: Blinker L / Hazard / Blinker R / Lights / Horn
        const bool blinkPhase = (std::fmod(simTimeSec, 0.72) < 0.36);
        const bool lLit = (leftBlinkerOn || hazardOn) && blinkPhase;
        const bool rLit = (rightBlinkerOn || hazardOn) && blinkPhase;
        batcher.addEtsCard(rects.blinkerLeftBtn.x, rects.blinkerLeftBtn.y, rects.blinkerLeftBtn.w, rects.blinkerLeftBtn.h, dp(7.0f), lLit, 0.98f, 0.68f, 0.12f);
        batcher.addText(rects.blinkerLeftBtn.x, rects.blinkerLeftBtn.y + dp(9.0f), smallH, "<", 0.98f, 0.98f, 1.0f, 1.0f, true, rects.blinkerLeftBtn.w);

        batcher.addEtsCard(rects.hazardBtn.x, rects.hazardBtn.y, rects.hazardBtn.w, rects.hazardBtn.h, dp(7.0f), hazardOn && blinkPhase, 0.96f, 0.24f, 0.20f);
        batcher.addText(rects.hazardBtn.x, rects.hazardBtn.y + dp(9.0f), microH, "HAZ", 0.98f, 0.92f, 0.92f, 1.0f, true, rects.hazardBtn.w);

        batcher.addEtsCard(rects.blinkerRightBtn.x, rects.blinkerRightBtn.y, rects.blinkerRightBtn.w, rects.blinkerRightBtn.h, dp(7.0f), rLit, 0.98f, 0.68f, 0.12f);
        batcher.addText(rects.blinkerRightBtn.x, rects.blinkerRightBtn.y + dp(9.0f), smallH, ">", 0.98f, 0.98f, 1.0f, 1.0f, true, rects.blinkerRightBtn.w);

        batcher.addEtsCard(rects.lightsQuickBtn.x, rects.lightsQuickBtn.y, rects.lightsQuickBtn.w, rects.lightsQuickBtn.h, dp(7.0f), headlightsOn, highBeamOn ? 0.28f : 0.92f, highBeamOn ? 0.64f : 0.84f, highBeamOn ? 1.0f : 0.24f);
        batcher.addText(rects.lightsQuickBtn.x, rects.lightsQuickBtn.y + dp(9.0f), microH, highBeamOn ? "HI" : (headlightsOn ? "LO" : "OFF"), 0.98f, 0.98f, 1.0f, 1.0f, true, rects.lightsQuickBtn.w);

        batcher.addEtsCard(rects.hornBtn.x, rects.hornBtn.y, rects.hornBtn.w, rects.hornBtn.h, dp(7.0f), hornHeld, 0.24f, 0.72f, 0.98f);
        batcher.addText(rects.hornBtn.x, rects.hornBtn.y + dp(9.0f), microH, "HRN", 0.98f, 0.98f, 1.0f, 1.0f, true, rects.hornBtn.w);
    }

    // Freight Dispatch Job Board (ONLY accessible inside HQ Pickup Bay!)
    if (screenMode == CareerScreenMode::PICKUP_JOB_BOARD) {
        batcher.addRect(0.0f, 0.0f, base.vpW, base.vpH, 0.02f, 0.04f, 0.07f, 0.66f);
        const HudRect& jb = rects.jobBoardPanel;
        batcher.addEtsCard(jb.x, jb.y, jb.w, jb.h, dp(13.0f), false, 0.20f, 0.82f, 0.52f);
        batcher.addText(jb.x + dp(14.0f), jb.y + dp(12.0f), textH, "HQ PICKUP BAY - FREIGHT DISPATCH", 0.96f, 0.98f, 1.0f, 1.0f);

        batcher.addEtsCard(rects.jobCloseBtn.x, rects.jobCloseBtn.y, rects.jobCloseBtn.w, rects.jobCloseBtn.h, dp(7.0f), true, 0.86f, 0.28f, 0.24f);
        batcher.addText(rects.jobCloseBtn.x, rects.jobCloseBtn.y + dp(8.0f), microH, "CLOSE", 0.98f, 0.98f, 1.0f, 1.0f, true, rects.jobCloseBtn.w);

        (void)activeClass;
        for (int i = 0; i < 5 && i < static_cast<int>(offers_.size()); ++i) {
            const auto& job = offers_[i];
            const HudRect& jc = rects.jobCardBtn[i];
            batcher.addEtsCard(jc.x, jc.y, jc.w, jc.h, dp(8.0f), false, 0.24f, 0.64f, 0.96f);
            std::snprintf(buf, sizeof(buf), "%s -> %s  (%.1fT | %.1f KM)", job.cargoName, job.destinationName, job.massTons, job.distanceKm);
            batcher.addText(jc.x + dp(12.0f), jc.y + dp(8.0f), microH, buf, 0.96f, 0.98f, 1.0f, 1.0f);
            std::snprintf(buf, sizeof(buf), "ACCEPT  EUR %d", job.payoutEur);
            batcher.addText(jc.x + jc.w - dp(124.0f), jc.y + (jc.h - microH) * 0.5f, microH, buf, 0.34f, 0.94f, 0.56f, 1.0f);
        }
    }
}

} // namespace gwts
