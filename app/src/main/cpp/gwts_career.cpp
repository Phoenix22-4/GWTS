#include "gwts_career.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>

namespace gwts {

namespace {
constexpr float kPiF = 3.14159265f;

std::string jsonEscape(const std::string& src) {
    std::string out;
    out.reserve(src.size() + 4);
    for (char c : src) {
        if (c == '"' || c == '\\') out.push_back('\\');
        if (c >= 32) out.push_back(c);
    }
    return out;
}

bool findJsonValuePos(const std::string& json, const char* key, size_t& valPos) {
    std::string pat = "\"";
    pat += key;
    pat += "\"";
    size_t pos = json.find(pat);
    if (pos == std::string::npos) return false;
    pos = json.find(':', pos + pat.size());
    if (pos == std::string::npos) return false;
    pos++;
    while (pos < json.size() && (json[pos] == ' ' || json[pos] == '\t' || json[pos] == '\n' || json[pos] == '\r')) {
        pos++;
    }
    if (pos >= json.size()) return false;
    valPos = pos;
    return true;
}

bool extractJsonString(const std::string& json, const char* key, std::string& out) {
    size_t pos = 0;
    if (!findJsonValuePos(json, key, pos) || json[pos] != '"') return false;
    pos++;
    std::string res;
    while (pos < json.size()) {
        const char c = json[pos++];
        if (c == '\\' && pos < json.size()) {
            res.push_back(json[pos++]);
        } else if (c == '"') {
            out = res;
            return true;
        } else {
            res.push_back(c);
        }
    }
    return false;
}

bool extractJsonNumber(const std::string& json, const char* key, double& out) {
    size_t pos = 0;
    if (!findJsonValuePos(json, key, pos)) return false;
    char* endPtr = nullptr;
    const double v = std::strtod(json.c_str() + pos, &endPtr);
    if (endPtr == json.c_str() + pos || !std::isfinite(v)) return false;
    out = v;
    return true;
}

bool extractJsonBool(const std::string& json, const char* key, bool& out) {
    size_t pos = 0;
    if (!findJsonValuePos(json, key, pos)) return false;
    if (json.compare(pos, 4, "true") == 0) { out = true; return true; }
    if (json.compare(pos, 5, "false") == 0) { out = false; return true; }
    return false;
}

void drawEuropeBackdrop(NativeSlateBatcher& batcher, const HudRect& cv, float s) {
    auto dp = [s](float v) { return v * s; };
    // Deep Atlantic/Mediterranean sea gradient + clean border
    batcher.addRoundedRect(cv.x, cv.y, cv.w, cv.h, dp(10.0f), 0.04f, 0.09f, 0.17f, 0.96f);

    // Subtle lat/lon navigation grid
    for (int i = 1; i < 6; ++i) {
        const float gx = cv.x + cv.w * (static_cast<float>(i) / 6.0f);
        batcher.addLine(gx, cv.y + dp(4.0f), gx, cv.y + cv.h - dp(4.0f), 1.0f, 0.14f, 0.24f, 0.38f, 0.45f);
    }
    for (int j = 1; j < 4; ++j) {
        const float gy = cv.y + cv.h * (static_cast<float>(j) / 4.0f);
        batcher.addLine(cv.x + dp(4.0f), gy, cv.x + cv.w - dp(4.0f), gy, 1.0f, 0.14f, 0.24f, 0.38f, 0.45f);
    }

    auto mx = [&](float nx) { return cv.x + cv.w * nx; };
    auto my = [&](float ny) { return cv.y + cv.h * ny; };

    // Stylized Continental Europe landmass polygons (Iberia, France, Central Europe, Italy boot, Balkans, Anatolia, UK)
    // Mainland Western/Central/Eastern block
    batcher.addTri(mx(0.24f), my(0.55f), mx(0.46f), my(0.34f), mx(0.56f), my(0.58f), 0.14f, 0.23f, 0.20f, 0.92f);
    batcher.addTri(mx(0.46f), my(0.34f), mx(0.84f), my(0.20f), mx(0.82f), my(0.62f), 0.14f, 0.24f, 0.20f, 0.92f);
    batcher.addTri(mx(0.46f), my(0.34f), mx(0.82f), my(0.62f), mx(0.56f), my(0.58f), 0.15f, 0.25f, 0.21f, 0.92f);
    // Iberia
    batcher.addTri(mx(0.05f), my(0.66f), mx(0.26f), my(0.58f), mx(0.22f), my(0.84f), 0.16f, 0.24f, 0.19f, 0.92f);
    batcher.addTri(mx(0.05f), my(0.66f), mx(0.22f), my(0.84f), mx(0.06f), my(0.84f), 0.16f, 0.24f, 0.19f, 0.92f);
    // Italy + Alpine belt
    batcher.addTri(mx(0.47f), my(0.56f), mx(0.57f), my(0.58f), mx(0.61f), my(0.82f), 0.17f, 0.26f, 0.21f, 0.92f);
    // Balkans & Turkey
    batcher.addTri(mx(0.60f), my(0.56f), mx(0.86f), my(0.60f), mx(0.74f), my(0.82f), 0.16f, 0.24f, 0.20f, 0.92f);
    batcher.addTri(mx(0.75f), my(0.69f), mx(0.95f), my(0.71f), mx(0.93f), my(0.84f), 0.17f, 0.24f, 0.19f, 0.92f);
    // Great Britain & Scandinavia hint
    batcher.addTri(mx(0.24f), my(0.24f), mx(0.33f), my(0.26f), mx(0.31f), my(0.42f), 0.16f, 0.25f, 0.22f, 0.92f);
    batcher.addTri(mx(0.22f), my(0.41f), mx(0.31f), my(0.42f), mx(0.26f), my(0.30f), 0.16f, 0.25f, 0.22f, 0.92f);
    batcher.addTri(mx(0.46f), my(0.08f), mx(0.66f), my(0.10f), mx(0.50f), my(0.28f), 0.15f, 0.24f, 0.22f, 0.90f);

    // Continental motorway network connecting our 11 hubs
    const auto& cities = GwtsCareerSystem::europeCities();
    static constexpr int kLinks[][2] = {
        {0, 1}, {1, 4}, {2, 3}, {3, 4}, {3, 5}, {4, 5}, {4, 7},
        {5, 6}, {6, 7}, {6, 9}, {7, 8}, {8, 10}, {9, 10}
    };
    for (const auto& ln : kLinks) {
        const auto& a = cities[ln[0]];
        const auto& b = cities[ln[1]];
        batcher.addLine(mx(a.mapNormX), my(a.mapNormY), mx(b.mapNormX), my(b.mapNormY),
                        dp(2.0f), 0.94f, 0.64f, 0.18f, 0.72f);
    }

    batcher.addRoundedRectOutline(cv.x, cv.y, cv.w, cv.h, dp(10.0f), 1.4f, 0.28f, 0.44f, 0.62f, 0.78f);
}
} // namespace

const std::array<EuropeCityHub, GwtsCareerSystem::kEuropeCityCount>& GwtsCareerSystem::europeCities() {
    static const std::array<EuropeCityHub, kEuropeCityCount> kCities = {{
        {"LISBON PORT",    "PORTUGAL",    "ATLANTIC COASTAL PORT",    0.07f, 0.77f, -5960.0,  16500.0, -5940.0,  16500.0},
        {"MADRID HUB",     "SPAIN",       "IBERIAN FREIGHT PLAINS",   0.17f, 0.74f, -2600.0,  15800.0, -2580.0,  15800.0},
        {"LONDON DOCKS",   "UK",          "THAMES LOGISTICS GATE",    0.29f, 0.34f, -5200.0, -19500.0, -5180.0, -19500.0},
        {"CALAIS PORT",    "FRANCE",      "RO-RO FERRY TERMINAL",     0.35f, 0.45f, -5960.0,   -100.0, -5940.0,   -100.0},
        {"PARIS METRO",    "FRANCE",      "WEST AIRPORT RING",        0.37f, 0.54f, -2400.0,  -3000.0, -2380.0,  -3000.0},
        {"BRUSSELS HQ",    "BELGIUM",     "RUHR CORRIDOR HUB",        0.46f, 0.40f, 11500.0, -12500.0, 11520.0, -12500.0},
        {"METRO CENTRAL",  "GERMANY",     "EU INTERCHANGE YARD",      0.55f, 0.46f,  -525.0,    210.0,  -485.0,    210.0},
        {"ZURICH ALPS",    "SWITZERLAND", "ALPINE PASS PIEDMONT",     0.52f, 0.60f, 14200.0,  12800.0, 14220.0,  12800.0},
        {"MILAN SOUTH",    "ITALY",       "LOMBARDY MOTORWAY",        0.57f, 0.72f, 17500.0,  22500.0, 17520.0,  22500.0},
        {"WARSAW EAST",    "POLAND",      "EASTERN EXPRESSWAY",       0.72f, 0.38f, 19500.0,  -6800.0, 19520.0,  -6800.0},
        {"ISTANBUL GATE",  "TURKEY",      "BOSPHORUS TRANSIT HUB",    0.86f, 0.75f, 23500.0,  14500.0, 23520.0,  14500.0}
    }};
    return kCities;
}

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

const EuropeCityHub& GwtsCareerSystem::currentCity() const {
    const auto& cities = europeCities();
    const int idx = std::clamp(startingCityIndex, 0, kEuropeCityCount - 1);
    return cities[idx];
}

double GwtsCareerSystem::activeHqX() const { return currentCity().worldX; }
double GwtsCareerSystem::activeHqZ() const { return currentCity().worldZ; }
double GwtsCareerSystem::activePickupBayX() const { return currentCity().bayX; }
double GwtsCareerSystem::activePickupBayZ() const { return currentCity().bayZ; }

std::vector<int32_t> GwtsCareerSystem::filteredShowroomIndices() const {
    std::vector<int32_t> out;
    for (int32_t i = 0; i < static_cast<int32_t>(catalog_.size()); ++i) {
        const FleetVehicleClass cls = catalog_[i].vehicleClass;
        const bool isAirOrSea = (cls == FleetVehicleClass::FERRY_SHIP || cls == FleetVehicleClass::AIRPLANE);
        switch (showroomFilterTab) {
            case ShowroomFilterTab::ALL_ROAD:
                if (!isAirOrSea) out.push_back(i);
                break;
            case ShowroomFilterTab::TRUCKS:
                if (cls == FleetVehicleClass::SEMI_TRUCK) out.push_back(i);
                break;
            case ShowroomFilterTab::VANS:
                if (cls == FleetVehicleClass::DELIVERY_VAN || cls == FleetVehicleClass::MINIVAN) out.push_back(i);
                break;
            case ShowroomFilterTab::CARS:
                if (cls == FleetVehicleClass::EXECUTIVE_SEDAN) out.push_back(i);
                break;
            case ShowroomFilterTab::BUSES:
                if (cls == FleetVehicleClass::CITY_BUS) out.push_back(i);
                break;
            case ShowroomFilterTab::MOTO:
                if (cls == FleetVehicleClass::MOTORCYCLE) out.push_back(i);
                break;
            case ShowroomFilterTab::AIR_SEA:
                if (isAirOrSea) out.push_back(i);
                break;
        }
    }
    if (out.empty() && !catalog_.empty()) out.push_back(0);
    return out;
}

void GwtsCareerSystem::setShowroomFilter(ShowroomFilterTab tab) {
    showroomFilterTab = tab;
    const auto indices = filteredShowroomIndices();
    if (std::find(indices.begin(), indices.end(), showroomIndex) == indices.end() && !indices.empty()) {
        showroomIndex = indices.front();
    }
}

void GwtsCareerSystem::cycleShowroom(int32_t delta) {
    const auto indices = filteredShowroomIndices();
    if (indices.empty()) return;
    int32_t pos = 0;
    for (int32_t i = 0; i < static_cast<int32_t>(indices.size()); ++i) {
        if (indices[i] == showroomIndex) { pos = i; break; }
    }
    const int32_t n = static_cast<int32_t>(indices.size());
    const int32_t nextPos = ((pos + delta) % n + n) % n;
    showroomIndex = indices[nextPos];
}

void GwtsCareerSystem::generateOffers() {
    const auto& cities = europeCities();
    const int origIdx = std::clamp(startingCityIndex, 0, kEuropeCityCount - 1);
    const auto& orig = cities[origIdx];

    struct OfferTemplate {
        int32_t id;
        const char* cargo;
        int32_t targetCityIdx;
        int32_t fallbackCityIdx;
        const char* facilityKind;
        float massTons;
    };
    static constexpr OfferTemplate kTemplates[5] = {
        {1, "PRECISION TURBINES",  7, 8, "FACTORY", 21.4f},
        {2, "PORT CONTAINERS",     3, 0, "PORT",    24.0f},
        {3, "LILLE DAIRY CHILLED", 2, 5, "MARKET",  16.8f},
        {4, "AUTOMOTIVE AXLES",    9, 6, "DEPOT",   19.2f},
        {5, "AVIONICS FREIGHT",    4, 1, "AIRPORT", 11.5f}
    };

    offers_.clear();
    offers_.reserve(5);
    for (const auto& t : kTemplates) {
        const int destIdx = (t.targetCityIdx == origIdx) ? t.fallbackCityIdx : t.targetCityIdx;
        const auto& dst = cities[destIdx];
        const float distKm = std::max(1.8f, static_cast<float>(std::hypot(dst.worldX - orig.worldX, dst.worldZ - orig.worldZ) / 1000.0));
        const int32_t payout = static_cast<int32_t>(7500.0f + distKm * 1650.0f + t.massTons * 280.0f);
        const int32_t xpReward = static_cast<int32_t>(220.0f + distKm * 36.0f);
        offers_.push_back({
            t.id,
            t.cargo,
            orig.name,
            dst.name,
            t.facilityKind,
            dst.worldX,
            dst.worldZ,
            t.massTons,
            distKm,
            payout,
            xpReward
        });
    }
}

bool GwtsCareerSystem::isVehicleOwned(FleetVehicleClass cls) const {
    const uint32_t bit = 1u << static_cast<uint32_t>(cls);
    return (ownedMask & bit) != 0;
}

void GwtsCareerSystem::markVehicleOwned(FleetVehicleClass cls) {
    ownedMask |= (1u << static_cast<uint32_t>(cls));
}

void GwtsCareerSystem::resetProgress() {
    driverName = "ALEX MERCER";
    driverAge = 28;
    driverCountry = "GERMANY";
    hiringCompany = "EUROTRANS LOGISTICS";
    companyName = "EUROTRANS LOGISTICS";
    startingCityIndex = kDefaultCityIndex;
    selectedMapCityIndex = kDefaultCityIndex;
    setupStep = 0;
    setupTextTarget = 0;
    selectedEmblemId = 0;
    balanceEur = 180000;
    xp = 0;
    level = 1;
    jobsCompleted = 0;
    companyFounded = false;
    ownedMask = 0;
    showroomFilterTab = ShowroomFilterTab::ALL_ROAD;
    showroomIndex = 4;
    hasSavedCareer = false;
    hasActiveJob = false;
    insidePickupBay = false;
    jobCompletionBannerVisible = false;
    lastCompletedPayout = 0;
    screenMode = CareerScreenMode::SPLASH_HOME;
}

std::string GwtsCareerSystem::toSaveJson(double wx, double wy, double wz, double yawDeg,
                                         int32_t activeCls, int32_t steerMode,
                                         bool pedalSwap, bool invertY, double steerSens,
                                         int32_t fpsMode, int32_t camPass, int32_t weatherPreset,
                                         int32_t transMode) const {
    char buf[1664];
    const auto& city = currentCity();
    std::snprintf(buf, sizeof(buf),
        "{\"companyFounded\":%s,"
        "\"driverName\":\"%s\","
        "\"driverAge\":%d,"
        "\"driverCountry\":\"%s\","
        "\"hiringCompany\":\"%s\","
        "\"companyName\":\"%s\","
        "\"startingCity\":\"%s\","
        "\"emblemId\":%d,"
        "\"balanceEur\":%lld,"
        "\"xp\":%d,"
        "\"level\":%d,"
        "\"jobsCompleted\":%d,"
        "\"ownedMask\":%u,"
        "\"activeVehicleClass\":%d,"
        "\"worldX\":%.3f,"
        "\"worldY\":%.3f,"
        "\"worldZ\":%.3f,"
        "\"worldYawDeg\":%.2f,"
        "\"steeringMode\":%d,"
        "\"pedalSwap\":%s,"
        "\"invertY\":%s,"
        "\"steeringSensitivity\":%.3f,"
        "\"targetFpsMode\":%d,"
        "\"cameraPassMode\":%d,"
        "\"weatherPreset\":%d,"
        "\"transMode\":%d}",
        companyFounded ? "true" : "false",
        jsonEscape(driverName).c_str(),
        driverAge,
        jsonEscape(driverCountry).c_str(),
        jsonEscape(hiringCompany).c_str(),
        jsonEscape(companyName).c_str(),
        jsonEscape(city.name).c_str(),
        selectedEmblemId,
        static_cast<long long>(balanceEur),
        xp,
        level,
        jobsCompleted,
        ownedMask,
        activeCls,
        wx, wy, wz, yawDeg,
        steerMode,
        pedalSwap ? "true" : "false",
        invertY ? "true" : "false",
        steerSens,
        fpsMode,
        camPass,
        weatherPreset,
        transMode
    );
    return std::string(buf);
}

bool GwtsCareerSystem::applySaveJson(const std::string& json,
                                     double& outWx, double& outWy, double& outWz, double& outYawDeg,
                                     int32_t& outActiveCls, int32_t& outSteerMode,
                                     bool& outPedalSwap, bool& outInvertY, double& outSteerSens,
                                     int32_t& outFpsMode, int32_t& outCamPass, int32_t& outWeatherPreset,
                                     int32_t* outTransMode) {
    if (json.empty()) return false;
    bool founded = false;
    std::string strVal;
    double numVal = 0.0;
    bool boolVal = false;

    if (extractJsonBool(json, "companyFounded", founded)) companyFounded = founded;
    if (extractJsonString(json, "driverName", strVal) && !strVal.empty()) driverName = strVal.substr(0, 24);
    if (extractJsonNumber(json, "driverAge", numVal)) driverAge = std::clamp(static_cast<int32_t>(std::llround(numVal)), 18, 99);
    if (extractJsonString(json, "driverCountry", strVal) && !strVal.empty()) driverCountry = strVal.substr(0, 24);
    if (extractJsonString(json, "hiringCompany", strVal) && !strVal.empty()) hiringCompany = strVal.substr(0, 28);
    if (extractJsonString(json, "companyName", strVal) && !strVal.empty()) companyName = strVal.substr(0, 28);
    if (extractJsonString(json, "startingCity", strVal) && !strVal.empty()) {
        const auto& cities = europeCities();
        for (int32_t i = 0; i < kEuropeCityCount; ++i) {
            if (strVal == cities[i].name) {
                startingCityIndex = i;
                selectedMapCityIndex = i;
                break;
            }
        }
    }
    if (extractJsonNumber(json, "emblemId", numVal)) selectedEmblemId = ((static_cast<int32_t>(std::llround(numVal)) % 16) + 16) % 16;
    if (extractJsonNumber(json, "balanceEur", numVal)) balanceEur = std::max<int64_t>(0, static_cast<int64_t>(std::llround(numVal)));
    if (extractJsonNumber(json, "xp", numVal)) xp = std::max(0, static_cast<int32_t>(std::llround(numVal)));
    if (extractJsonNumber(json, "level", numVal)) level = std::max(1, static_cast<int32_t>(std::llround(numVal)));
    if (extractJsonNumber(json, "jobsCompleted", numVal)) jobsCompleted = std::max(0, static_cast<int32_t>(std::llround(numVal)));
    if (extractJsonNumber(json, "ownedMask", numVal)) ownedMask = static_cast<uint32_t>(std::max(0.0, numVal));
    if (extractJsonNumber(json, "activeVehicleClass", numVal)) outActiveCls = std::clamp(static_cast<int32_t>(std::llround(numVal)), 0, 9);
    if (extractJsonNumber(json, "worldX", numVal)) outWx = std::clamp(numVal, -32000.0, 32000.0);
    if (extractJsonNumber(json, "worldY", numVal)) outWy = std::clamp(numVal, -500.0, 10000.0);
    if (extractJsonNumber(json, "worldZ", numVal)) outWz = std::clamp(numVal, -32000.0, 32000.0);
    if (extractJsonNumber(json, "worldYawDeg", numVal)) outYawDeg = std::clamp(numVal, -360.0, 360.0);
    if (extractJsonNumber(json, "steeringMode", numVal)) outSteerMode = std::clamp(static_cast<int32_t>(std::llround(numVal)), 0, 2);
    if (extractJsonBool(json, "pedalSwap", boolVal)) outPedalSwap = boolVal;
    if (extractJsonBool(json, "invertY", boolVal)) outInvertY = boolVal;
    if (extractJsonNumber(json, "steeringSensitivity", numVal)) outSteerSens = std::clamp(numVal, 0.25, 3.0);
    if (extractJsonNumber(json, "targetFpsMode", numVal)) outFpsMode = std::clamp(static_cast<int32_t>(std::llround(numVal)), 0, 2);
    if (extractJsonNumber(json, "cameraPassMode", numVal)) outCamPass = std::clamp(static_cast<int32_t>(std::llround(numVal)), 0, 2);
    if (extractJsonNumber(json, "weatherPreset", numVal)) outWeatherPreset = std::clamp(static_cast<int32_t>(std::llround(numVal)), 0, 5);
    if (outTransMode && extractJsonNumber(json, "transMode", numVal)) {
        *outTransMode = std::clamp(static_cast<int32_t>(std::llround(numVal)), 0, 3);
    }

    hasSavedCareer = true;
    return true;
}

void GwtsCareerSystem::updateProximityAndDeliveries(double playerX, double playerZ, double speedMps, double dtSec) {
    if (jobCompletionBannerVisible) {
        jobCompletionTimerSec -= static_cast<float>(dtSec);
        if (jobCompletionTimerSec <= 0.0f) {
            jobCompletionBannerVisible = false;
        }
    }

    const double bayDx = playerX - activePickupBayX();
    const double bayDz = playerZ - activePickupBayZ();
    const double bayDist = std::hypot(bayDx, bayDz);
    const bool wasInBay = insidePickupBay;
    insidePickupBay = (bayDist <= 12.5);

    if (screenMode == CareerScreenMode::IN_WORLD && !hasActiveJob && insidePickupBay && !wasInBay && speedMps < 5.5) {
        screenMode = CareerScreenMode::PICKUP_JOB_BOARD;
    }

    if (hasActiveJob) {
        const double dDx = playerX - activeJob.destX;
        const double dDz = playerZ - activeJob.destZ;
        if (std::hypot(dDx, dDz) <= 22.0 && speedMps < 3.0) {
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
        case 0:
            for (int k = 0; k < 6; ++k) {
                const float a = k * (kPiF / 3.0f) - kPiF * 0.5f;
                batcher.addTri(cx + std::cos(a) * r, cy + std::sin(a) * r,
                               cx + std::cos(a + 0.5f) * (r * 0.36f), cy + std::sin(a + 0.5f) * (r * 0.36f),
                               cx + std::cos(a - 0.5f) * (r * 0.36f), cy + std::sin(a - 0.5f) * (r * 0.36f),
                               0.96f, 0.98f, 1.0f, 1.0f);
            }
            break;
        case 1:
            batcher.addTri(cx, cy - r * 0.9f, cx - r * 0.85f, cy + r * 0.65f, cx + r * 0.85f, cy + r * 0.65f,
                           accentR, accentG, accentB, 0.96f);
            batcher.addTri(cx, cy - r * 0.9f, cx - r * 0.34f, cy - r * 0.25f, cx + r * 0.34f, cy - r * 0.25f,
                           0.96f, 0.98f, 1.0f, 1.0f);
            break;
        case 2:
            batcher.addCircle(cx, cy, r * 0.78f, accentR, accentG, accentB, 0.95f, r * 0.54f);
            batcher.addRect(cx - r * 0.85f, cy - r * 0.12f, r * 1.7f, r * 0.24f, 0.96f, 0.98f, 1.0f, 1.0f);
            batcher.addRect(cx - r * 0.12f, cy - r * 0.85f, r * 0.24f, r * 1.7f, 0.96f, 0.98f, 1.0f, 1.0f);
            break;
        case 3:
            batcher.addTri(cx + r * 0.15f, cy - r * 0.95f, cx - r * 0.55f, cy + r * 0.08f, cx + r * 0.12f, cy + r * 0.08f, 0.98f, 0.90f, 0.32f, 1.0f);
            batcher.addTri(cx - r * 0.15f, cy + r * 0.95f, cx + r * 0.55f, cy - r * 0.08f, cx - r * 0.12f, cy - r * 0.08f, 0.98f, 0.90f, 0.32f, 1.0f);
            break;
        case 4:
            batcher.addTri(cx + r * 0.7f, cy, cx - r * 0.15f, cy - r * 0.75f, cx - r * 0.15f, cy + r * 0.75f, accentR, accentG, accentB, 1.0f);
            batcher.addTri(cx + r * 0.1f, cy, cx - r * 0.75f, cy - r * 0.55f, cx - r * 0.75f, cy + r * 0.55f, 0.96f, 0.98f, 1.0f, 0.95f);
            break;
        case 5:
            batcher.addRect(cx - r * 0.75f, cy + r * 0.20f, r * 1.50f, r * 0.42f, accentR, accentG, accentB, 1.0f);
            for (int k = -1; k <= 1; ++k) {
                batcher.addTri(cx + k * r * 0.48f, cy - r * 0.72f, cx + k * r * 0.48f - r * 0.25f, cy + r * 0.22f,
                               cx + k * r * 0.48f + r * 0.25f, cy + r * 0.22f, 0.98f, 0.96f, 0.88f, 1.0f);
            }
            break;
        case 6:
            batcher.addRect(cx - r * 0.11f, cy - r * 0.78f, r * 0.22f, r * 1.48f, 0.95f, 0.98f, 1.0f, 1.0f);
            batcher.addRect(cx - r * 0.58f, cy - r * 0.42f, r * 1.16f, r * 0.20f, 0.95f, 0.98f, 1.0f, 1.0f);
            batcher.addArc(cx, cy + r * 0.15f, r * 0.62f, r * 0.20f, 0.15f, kPiF - 0.15f, 10, accentR, accentG, accentB, 1.0f);
            break;
        case 7:
            batcher.addTri(cx - r * 0.72f, cy - r * 0.60f, cx + r * 0.72f, cy - r * 0.60f, cx, cy + r * 0.92f, accentR, accentG, accentB, 0.96f);
            batcher.addRect(cx - r * 0.10f, cy - r * 0.58f, r * 0.20f, r * 1.25f, 0.98f, 0.98f, 1.0f, 1.0f);
            batcher.addRect(cx - r * 0.56f, cy - r * 0.18f, r * 1.12f, r * 0.20f, 0.98f, 0.98f, 1.0f, 1.0f);
            break;
        case 8:
            batcher.addCircle(cx - r * 0.34f, cy - r * 0.18f, r * 0.34f, accentR, accentG, accentB, 1.0f, r * 0.16f);
            batcher.addCircle(cx + r * 0.34f, cy + r * 0.18f, r * 0.34f, 0.96f, 0.98f, 1.0f, 1.0f, r * 0.16f);
            break;
        case 9:
            batcher.addTri(cx, cy - r * 0.92f, cx - r * 0.65f, cy + r * 0.10f, cx + r * 0.65f, cy + r * 0.10f, accentR, accentG, accentB, 1.0f);
            batcher.addTri(cx, cy - r * 0.35f, cx - r * 0.78f, cy + r * 0.65f, cx + r * 0.78f, cy + r * 0.65f, 0.92f, 0.98f, 0.94f, 0.95f);
            break;
        case 10:
            batcher.addCircle(cx, cy, r * 0.76f, accentR, accentG, accentB, 1.0f, r * 0.58f);
            batcher.addRect(cx - r * 0.76f, cy - r * 0.08f, r * 1.52f, r * 0.16f, 0.96f, 0.98f, 1.0f, 0.95f);
            batcher.addCircle(cx, cy, r * 0.24f, 0.96f, 0.98f, 1.0f, 1.0f, 0.0f);
            break;
        case 11:
            batcher.addTri(cx, cy + r * 0.35f, cx - r * 0.95f, cy - r * 0.55f, cx - r * 0.20f, cy - r * 0.15f, accentR, accentG, accentB, 1.0f);
            batcher.addTri(cx, cy + r * 0.35f, cx + r * 0.95f, cy - r * 0.55f, cx + r * 0.20f, cy - r * 0.15f, accentR, accentG, accentB, 1.0f);
            batcher.addTri(cx, cy - r * 0.65f, cx - r * 0.22f, cy + r * 0.65f, cx + r * 0.22f, cy + r * 0.65f, 0.96f, 0.98f, 1.0f, 1.0f);
            break;
        case 12:
            for (int t = 0; t < 8; ++t) {
                const float a = t * (kPiF / 4.0f);
                batcher.addLine(cx + std::cos(a) * (r * 0.45f), cy + std::sin(a) * (r * 0.45f),
                                cx + std::cos(a) * (r * 0.88f), cy + std::sin(a) * (r * 0.88f),
                                std::max(2.0f, r * 0.22f), accentR, accentG, accentB, 1.0f);
            }
            batcher.addCircle(cx, cy, r * 0.55f, 0.96f, 0.98f, 1.0f, 1.0f, r * 0.28f);
            break;
        case 13:
            batcher.addArc(cx, cy, r * 0.70f, r * 0.22f, 0.5f, kPiF * 1.45f, 10, accentR, accentG, accentB, 1.0f);
            batcher.addArc(cx, cy, r * 0.70f, r * 0.22f, -kPiF * 0.45f, 0.5f, 10, accentR, accentG, accentB, 1.0f);
            batcher.addTri(cx, cy - r * 0.55f, cx - r * 0.32f, cy + r * 0.55f, cx + r * 0.32f, cy + r * 0.55f, 0.96f, 0.98f, 1.0f, 1.0f);
            break;
        case 14:
            batcher.addArc(cx, cy + r * 0.35f, r * 0.75f, r * 0.22f, kPiF, kPiF * 2.0f, 10, accentR, accentG, accentB, 1.0f);
            batcher.addRect(cx - r * 0.82f, cy + r * 0.30f, r * 1.64f, r * 0.20f, 0.96f, 0.98f, 1.0f, 1.0f);
            batcher.addRect(cx - r * 0.35f, cy - r * 0.42f, r * 0.16f, r * 0.72f, 0.96f, 0.98f, 1.0f, 0.92f);
            batcher.addRect(cx + r * 0.19f, cy - r * 0.42f, r * 0.16f, r * 0.72f, 0.96f, 0.98f, 1.0f, 0.92f);
            break;
        default:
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
    const float mR = base.vpW - base.safeRight;
    const float mB = base.vpH - base.safeBottom;

    // 1. Splash Home CTA stack (cleanly anchored lower-left / bottom band showing transit art!)
    const float ctaW = std::min(dp(264.0f), usableW * 0.44f);
    const float ctaH = dp(48.0f);
    const float ctaX = mL + dp(24.0f);
    const float ctaY0 = std::max(mT + dp(130.0f), mB - dp(164.0f));
    r.homeResumeBtn = {ctaX, ctaY0 - dp(54.0f), ctaW, ctaH};
    r.homeGoogleBtn = {ctaX, ctaY0, ctaW, ctaH};
    r.homeGuestBtn  = {ctaX, ctaY0 + dp(56.0f), ctaW, ctaH};
    r.homePlayBtn   = r.homeGoogleBtn;

    // 2. Onboarding Setup Wizard Modal (3 Steps sharing clean non-overlapping panel bounds)
    const float cpW = std::min(dp(640.0f), usableW - dp(20.0f));
    const float cpH = std::min(dp(344.0f), usableH - dp(16.0f));
    const float cpX = mL + (usableW - cpW) * 0.5f;
    const float cpY = mT + (usableH - cpH) * 0.5f;
    r.companyPanel = {cpX, cpY, cpW, cpH};

    const float pad = dp(10.0f);
    // Step 0 Driver details
    r.setupDriverBoxBtn = {cpX + pad, cpY + dp(40.0f), cpW * 0.44f, dp(48.0f)};
    const float ageRowX = cpX + pad + cpW * 0.46f;
    r.setupAgeMinusBtn  = {ageRowX + dp(48.0f), cpY + dp(44.0f), dp(42.0f), dp(40.0f)};
    r.setupAgePlusBtn   = {ageRowX + dp(138.0f), cpY + dp(44.0f), dp(42.0f), dp(40.0f)};

    const float ctryW = (cpW - pad * 2.0f - dp(25.0f)) / 6.0f;
    for (int i = 0; i < 6; ++i) {
        r.setupCountryBtn[i] = {cpX + pad + i * (ctryW + dp(5.0f)), cpY + dp(96.0f), ctryW, dp(32.0f)};
    }

    // Step 1 Company & Emblem controls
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

    const float embAreaW = cpW - pad * 2.0f;
    const float embGap = dp(5.0f);
    const float embSize = std::min(dp(32.0f), (embAreaW - embGap * 7.0f) / 8.0f);
    const float embStartX = cpX + (cpW - (embSize * 8.0f + embGap * 7.0f)) * 0.5f;
    const float embY0 = cpY + dp(100.0f);
    for (int i = 0; i < 16; ++i) {
        const int col = i % 8;
        const int row = i / 8;
        r.companyEmblemBtn[i] = {
            embStartX + col * (embSize + embGap),
            embY0 + row * (embSize + dp(4.0f)),
            embSize, embSize
        };
    }

    const float navY = cpY + cpH - dp(46.0f);

    // 29-key 3-Row QWERTY Virtual Keyboard (Q..P / A..L / Z..M - SPC <)
    const float kbY0 = embY0 + (embSize + dp(4.0f)) * 2.0f + dp(4.0f);
    const float kbAvailW = cpW - pad * 2.0f;
    const float kbAvailH = std::max(dp(64.0f), navY - dp(6.0f) - kbY0);
    const float keyGap = dp(3.0f);
    const float keyGapY = dp(3.0f);
    const float keyW = (kbAvailW - keyGap * 9.0f) / 10.0f;
    const float keyH = std::clamp((kbAvailH - keyGapY * 2.0f) / 3.0f, dp(19.0f), dp(26.0f));
    for (int i = 0; i < 10; ++i) {
        r.companyKeyBtn[i] = {cpX + pad + i * (keyW + keyGap), kbY0, keyW, keyH};
    }
    const float row1X0 = cpX + pad + (keyW + keyGap) * 0.5f;
    for (int i = 0; i < 9; ++i) {
        r.companyKeyBtn[10 + i] = {row1X0 + i * (keyW + keyGap), kbY0 + (keyH + keyGapY), keyW, keyH};
    }
    for (int i = 0; i < 10; ++i) {
        r.companyKeyBtn[19 + i] = {cpX + pad + i * (keyW + keyGap), kbY0 + 2.0f * (keyH + keyGapY), keyW, keyH};
    }

    // Step 2 Starting City Interactive Europe Map
    const float mapX = cpX + pad;
    const float mapY = cpY + dp(40.0f);
    const float mapW = cpW * 0.62f - pad;
    const float mapH = cpH - dp(96.0f);
    const auto& cities = europeCities();
    for (int i = 0; i < kEuropeCityCount; ++i) {
        const float px = mapX + mapW * cities[i].mapNormX;
        const float py = mapY + mapH * cities[i].mapNormY;
        r.setupCityBtn[i] = {px - dp(22.0f), py - dp(22.0f), dp(44.0f), dp(44.0f)};
    }

    r.setupBackBtn      = {cpX + pad, navY, dp(112.0f), dp(38.0f)};
    r.setupNextBtn      = {cpX + cpW - pad - dp(220.0f), navY, dp(220.0f), dp(38.0f)};
    r.companyConfirmBtn = r.setupNextBtn;

    // 3. ETS2 Home Hub Menu (Right vertical tile menu framing center 3D garage truck)
    const float tileW = std::min(dp(218.0f), usableW * 0.34f);
    const float tileX = mR - dp(16.0f) - tileW;
    const float tileGap = dp(6.0f);
    const float tileH = std::clamp((usableH - dp(86.0f) - tileGap * 4.0f) / 5.0f, dp(36.0f), dp(48.0f));
    const float tileY0 = mT + dp(16.0f);
    r.homeHubDriveBtn    = {tileX, tileY0 + (tileH + tileGap) * 0.0f, tileW, tileH + dp(4.0f)};
    r.homeHubShowroomBtn = {tileX, tileY0 + dp(4.0f) + (tileH + tileGap) * 1.0f, tileW, tileH};
    r.homeHubMapBtn      = {tileX, tileY0 + dp(4.0f) + (tileH + tileGap) * 2.0f, tileW, tileH};
    r.homeHubJobsBtn     = {tileX, tileY0 + dp(4.0f) + (tileH + tileGap) * 3.0f, tileW, tileH};
    r.homeHubSettingsBtn = {tileX, tileY0 + dp(4.0f) + (tileH + tileGap) * 4.0f, tileW, tileH};
    const float idW = std::min(dp(224.0f), usableW * 0.34f);
    r.homeHubGoogleBtn   = {mL + dp(28.0f), mT + dp(142.0f), idW - dp(24.0f), dp(34.0f)};

    // 4. Showroom Dealership Bar & Ground Category Pills
    const float srW = std::min(dp(580.0f), usableW - dp(24.0f));
    const float srH = dp(108.0f);
    const float srX = mL + (usableW - srW) * 0.5f;
    const float srY = mB - srH - dp(10.0f);
    r.showroomPanel = {srX, srY, srW, srH};
    r.showroomPrevBtn = {srX + dp(10.0f), srY + dp(12.0f), dp(48.0f), dp(48.0f)};
    r.showroomNextBtn = {srX + srW - dp(58.0f), srY + dp(12.0f), dp(48.0f), dp(48.0f)};
    r.showroomActionBtn = {srX + srW - dp(192.0f), srY + srH - dp(44.0f), dp(180.0f), dp(36.0f)};
    r.showroomBackBtn = {srX + dp(12.0f), srY + srH - dp(44.0f), dp(126.0f), dp(36.0f)};

    const float catTotalW = std::min(dp(580.0f), usableW - dp(20.0f));
    const float catGap = dp(4.0f);
    const float catW = (catTotalW - catGap * 6.0f) / 7.0f;
    const float catX0 = mL + (usableW - catTotalW) * 0.5f;
    const float catY = mT + dp(56.0f);
    for (int c = 0; c < 7; ++c) {
        r.showroomCatBtn[c] = {catX0 + c * (catW + catGap), catY, catW, dp(30.0f)};
    }

    // 5. Full Pan-European Interactive Map Modal
    const float emW = std::min(dp(640.0f), usableW - dp(24.0f));
    const float emH = std::min(dp(344.0f), usableH - dp(20.0f));
    const float emX = mL + (usableW - emW) * 0.5f;
    const float emY = mT + (usableH - emH) * 0.5f;
    r.europeMapPanel = {emX, emY, emW, emH};
    r.europeMapCloseBtn = {emX + emW - dp(88.0f), emY + dp(8.0f), dp(78.0f), dp(30.0f)};
    r.europeMapCanvas = {emX + dp(10.0f), emY + dp(42.0f), emW * 0.65f - dp(14.0f), emH - dp(52.0f)};
    for (int i = 0; i < kEuropeCityCount; ++i) {
        const float px = r.europeMapCanvas.x + r.europeMapCanvas.w * cities[i].mapNormX;
        const float py = r.europeMapCanvas.y + r.europeMapCanvas.h * cities[i].mapNormY;
        r.europeMapCityBtn[i] = {px - dp(22.0f), py - dp(22.0f), dp(44.0f), dp(44.0f)};
    }
    r.europeMapTravelBtn = {emX + emW * 0.66f + dp(6.0f), emY + emH - dp(54.0f), emW * 0.34f - dp(16.0f), dp(42.0f)};

    // 6. In-World Pickup Bay Prompt & Job Board
    const float ppW = std::min(dp(280.0f), usableW * 0.65f);
    r.pickupPromptBtn = {
        mL + (usableW - ppW) * 0.5f,
        base.compassTape.y + base.compassTape.h + dp(10.0f),
        ppW, dp(42.0f)
    };
    r.showroomQuickBtn = {
        base.topLeftBadge.x,
        base.fleetSwitchBtn.y,
        dp(108.0f), base.fleetSwitchBtn.h
    };

    const float cGap = dp(2.5f);
    const float maxStripSpan = std::max(dp(180.0f), base.gaugeClusterRect.w);
    const float cBtnW = std::clamp((maxStripSpan - cGap * 6.0f) / 7.0f, dp(22.0f), dp(36.0f));
    const float cBtnH = dp(30.0f);
    const float totalStripW = cBtnW * 7.0f + cGap * 6.0f;
    const float stripX = base.gaugeClusterRect.cx() - totalStripW * 0.5f;
    const float stripY = base.gaugeClusterRect.y + base.gaugeClusterRect.h + dp(4.0f);
    r.blinkerLeftBtn  = {stripX + (cBtnW + cGap) * 0.0f, stripY, cBtnW, cBtnH};
    r.hazardBtn       = {stripX + (cBtnW + cGap) * 1.0f, stripY, cBtnW, cBtnH};
    r.blinkerRightBtn = {stripX + (cBtnW + cGap) * 2.0f, stripY, cBtnW, cBtnH};
    r.engineStartBtn  = {stripX + (cBtnW + cGap) * 3.0f, stripY, cBtnW, cBtnH};
    r.wiperQuickBtn   = {stripX + (cBtnW + cGap) * 4.0f, stripY, cBtnW, cBtnH};
    r.lightsQuickBtn  = {stripX + (cBtnW + cGap) * 5.0f, stripY, cBtnW, cBtnH};
    r.hornBtn         = {stripX + (cBtnW + cGap) * 6.0f, stripY, cBtnW, cBtnH};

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
                                           FleetVehicleClass activeClass, bool headlightsOn, bool highBeamOn,
                                           bool engineIgnitionOn, bool engineCranking,
                                           int32_t wiperModeInt) const {
    const float s = base.scale;
    auto dp = [s](float v) { return v * s; };
    const float titleH = dp(16.5f);
    const float textH  = dp(10.5f);
    const float smallH = dp(8.5f);
    const float microH = dp(7.0f);
    char buf[160];

    float embR = 0.22f, embG = 0.72f, embB = 1.00f;
    emblemPalette(selectedEmblemId, embR, embG, embB);

    if (screenMode == CareerScreenMode::SPLASH_HOME) {
        // Draw uploaded Transit & Driver splash image with center-crop aspect ratio
        if (batcher.hasSplashTexture()) {
            const float imgAspect = static_cast<float>(batcher.splashWidth()) /
                                    static_cast<float>(std::max(1, batcher.splashHeight()));
            const float vpAspect = base.vpW / std::max(1.0f, base.vpH);
            float u0 = 0.0f, v0 = 0.0f, u1 = 1.0f, v1 = 1.0f;
            if (vpAspect > imgAspect) {
                const float hCrop = imgAspect / vpAspect;
                v0 = 0.5f - hCrop * 0.5f;
                v1 = 0.5f + hCrop * 0.5f;
            } else {
                const float wCrop = vpAspect / imgAspect;
                u0 = 0.5f - wCrop * 0.5f;
                u1 = 0.5f + wCrop * 0.5f;
            }
            batcher.addSplashQuad(0.0f, 0.0f, base.vpW, base.vpH, u0, v0, u1, v1, 1.0f, 1.0f, 1.0f, 1.0f);
        } else {
            batcher.addRect(0.0f, 0.0f, base.vpW, base.vpH, 0.05f, 0.09f, 0.16f, 0.94f);
        }

        // Sleek ETS2 horizontal gradient scrim so hero title & action buttons read crisply while keeping artwork bright
        batcher.addGradientRect(0.0f, 0.0f, base.vpW, base.vpH,
                                0.02f, 0.04f, 0.08f, 0.80f,
                                0.02f, 0.04f, 0.08f, 0.08f, false);

        const float cardX = base.safeLeft + dp(24.0f);
        const float cardY = base.safeTop + dp(22.0f);
        const float cardW = std::min(dp(296.0f), base.vpW - base.safeLeft - base.safeRight - dp(40.0f));
        batcher.addEtsCard(cardX, cardY, cardW, dp(96.0f), dp(12.0f), true, 0.94f, 0.60f, 0.16f);
        drawVectorEmblem(batcher, cardX + dp(32.0f), cardY + dp(48.0f), dp(20.0f), selectedEmblemId, 0.96f, 0.66f, 0.18f);
        batcher.addText(cardX + dp(62.0f), cardY + dp(20.0f), titleH, "GWTS EUROPE", 0.98f, 0.99f, 1.00f, 1.0f);
        batcher.addText(cardX + dp(62.0f), cardY + dp(46.0f), microH,
                        "REAL-LIFE LOGISTICS & VEHICLE SIM", 0.78f, 0.88f, 0.98f, 0.95f);
        batcher.addText(cardX + dp(62.0f), cardY + dp(64.0f), microH * 0.92f,
                        googleSignedIn ? "GOOGLE PLAY CLOUD LINKED" : "SYNC CAREER VIA GOOGLE OR GUEST",
                        googleSignedIn ? 0.36f : 0.96f, googleSignedIn ? 0.94f : 0.78f, googleSignedIn ? 0.56f : 0.34f, 0.96f);

        if (hasSavedCareer || companyFounded) {
            const HudRect& rb = rects.homeResumeBtn;
            batcher.addEtsCard(rb.x, rb.y, rb.w, rb.h, dp(10.0f), true, 0.20f, 0.78f, 0.44f);
            std::snprintf(buf, sizeof(buf), "RESUME: %s", companyName.c_str());
            batcher.addText(rb.x, rb.y + (rb.h - smallH) * 0.5f, smallH, buf, 0.98f, 1.0f, 0.98f, 1.0f, true, rb.w);
        }

        const HudRect& gb = rects.homeGoogleBtn;
        batcher.addEtsCard(gb.x, gb.y, gb.w, gb.h, dp(10.0f), true, 0.22f, 0.62f, 0.98f);
        if (googleSignedIn) {
            std::snprintf(buf, sizeof(buf), "ENTER GARAGE (%s)",
                          googleDisplayName.empty() ? driverName.c_str() : googleDisplayName.c_str());
        } else {
            std::snprintf(buf, sizeof(buf), "CONTINUE WITH GOOGLE");
        }
        batcher.addText(gb.x, gb.y + (gb.h - smallH) * 0.5f, smallH, buf, 0.98f, 0.99f, 1.00f, 1.0f, true, gb.w);

        const HudRect& lb = rects.homeGuestBtn;
        batcher.addEtsCard(lb.x, lb.y, lb.w, lb.h, dp(10.0f), false, 0.46f, 0.56f, 0.68f);
        batcher.addText(lb.x, lb.y + (lb.h - smallH) * 0.5f, smallH,
                        (hasSavedCareer || companyFounded) ? "NEW COMPANY SETUP" : "CONTINUE AS GUEST",
                        0.92f, 0.96f, 1.00f, 0.98f, true, lb.w);
        return;
    }

    if (screenMode == CareerScreenMode::COMPANY_SETUP) {
        batcher.addRect(0.0f, 0.0f, base.vpW, base.vpH, 0.02f, 0.04f, 0.08f, 0.78f);
        const HudRect& cp = rects.companyPanel;
        batcher.addEtsCard(cp.x, cp.y, cp.w, cp.h, dp(14.0f), false, embR, embG, embB);

        const char* stepTitle = (setupStep == 0) ? "STEP 1/3  DRIVER LICENSE" :
                                (setupStep == 1 ? "STEP 2/3  COMPANY & EMBLEM" : "STEP 3/3  SELECT FIRST CITY HQ");
        batcher.addText(cp.x + dp(12.0f), cp.y + dp(10.0f), textH, stepTitle, 0.96f, 0.98f, 1.00f, 1.0f);
        std::snprintf(buf, sizeof(buf), "CAPITAL: EUR %lld", static_cast<long long>(balanceEur));
        batcher.addText(cp.x + cp.w - dp(152.0f), cp.y + dp(11.0f), smallH, buf, 0.34f, 0.92f, 0.54f, 1.0f);

        static const char* kKeys[29] = {
            "Q","W","E","R","T","Y","U","I","O","P",
            "A","S","D","F","G","H","J","K","L",
            "Z","X","C","V","B","N","M","-","SPC","<"
        };

        if (setupStep == 0) {
            const HudRect& db = rects.setupDriverBoxBtn;
            batcher.addEtsCard(db.x, db.y, db.w, db.h, dp(8.0f), true, 0.24f, 0.72f, 1.00f);
            batcher.addText(db.x + dp(10.0f), db.y + dp(6.0f), microH * 0.9f, "DRIVER FULL NAME", 0.58f, 0.80f, 0.98f, 0.95f);
            batcher.addText(db.x + dp(10.0f), db.y + dp(22.0f), smallH,
                            driverName.empty() ? "_" : driverName.c_str(), 0.98f, 0.99f, 1.00f, 1.0f);

            const HudRect& am = rects.setupAgeMinusBtn;
            const HudRect& ap = rects.setupAgePlusBtn;
            batcher.addText(am.x - dp(46.0f), am.y + dp(13.0f), microH, "AGE:", 0.72f, 0.84f, 0.96f, 1.0f);
            batcher.addEtsCard(am.x, am.y, am.w, am.h, dp(7.0f), false, 0.32f, 0.52f, 0.78f);
            batcher.addText(am.x, am.y + (am.h - textH) * 0.5f, textH, "-", 0.98f, 0.99f, 1.0f, 1.0f, true, am.w);
            std::snprintf(buf, sizeof(buf), "%d", driverAge);
            batcher.addText(am.x + am.w, am.y + (am.h - textH) * 0.5f, textH, buf, 0.98f, 0.92f, 0.42f, 1.0f, true, ap.x - (am.x + am.w));
            batcher.addEtsCard(ap.x, ap.y, ap.w, ap.h, dp(7.0f), false, 0.32f, 0.52f, 0.78f);
            batcher.addText(ap.x, ap.y + (ap.h - textH) * 0.5f, textH, "+", 0.98f, 0.99f, 1.0f, 1.0f, true, ap.w);

            static const char* kCountries[6] = {"GERMANY", "FRANCE", "UK", "ITALY", "SPAIN", "POLAND"};
            for (int i = 0; i < 6; ++i) {
                const HudRect& cr = rects.setupCountryBtn[i];
                const bool act = (driverCountry == kCountries[i]);
                batcher.addEtsCard(cr.x, cr.y, cr.w, cr.h, dp(6.0f), act, 0.24f, 0.72f, 1.00f);
                batcher.addText(cr.x, cr.y + (cr.h - microH) * 0.5f, microH, kCountries[i], 0.96f, 0.98f, 1.0f, 1.0f, true, cr.w);
            }

            for (int i = 0; i < 29; ++i) {
                const HudRect& kr = rects.companyKeyBtn[i];
                const bool isDel = (i == 28);
                const bool isSpc = (i == 27);
                batcher.addRoundedRect(kr.x, kr.y, kr.w, kr.h, dp(5.0f),
                                       isDel ? 0.36f : (isSpc ? 0.16f : 0.12f),
                                       isDel ? 0.14f : (isSpc ? 0.24f : 0.18f),
                                       isDel ? 0.16f : (isSpc ? 0.36f : 0.28f), 0.92f);
                batcher.addText(kr.x, kr.y + (kr.h - microH * 0.92f) * 0.5f, microH * 0.92f, kKeys[i], 0.96f, 0.98f, 1.0f, 1.0f, true, kr.w);
            }
        } else if (setupStep == 1) {
            const float boxW = cp.w * 0.31f;
            batcher.addRoundedRect(cp.x + dp(12.0f), cp.y + dp(34.0f), boxW, dp(58.0f), dp(8.0f), 0.05f, 0.08f, 0.14f, 0.92f);
            drawVectorEmblem(batcher, cp.x + dp(36.0f), cp.y + dp(63.0f), dp(18.0f), selectedEmblemId, embR, embG, embB);
            batcher.addText(cp.x + dp(60.0f), cp.y + dp(44.0f), microH, "COMPANY NAME", 0.55f, 0.75f, 0.95f, 0.9f);
            batcher.addText(cp.x + dp(60.0f), cp.y + dp(60.0f), smallH * 0.9f,
                            companyName.empty() ? "_" : companyName.c_str(), 0.98f, 0.99f, 1.00f, 1.0f);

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

            for (int i = 0; i < 16; ++i) {
                const HudRect& er = rects.companyEmblemBtn[i];
                float r, g, b;
                emblemPalette(i, r, g, b);
                const bool sel = (i == selectedEmblemId);
                batcher.addEtsCard(er.x, er.y, er.w, er.h, dp(7.0f), sel, r, g, b);
                drawVectorEmblem(batcher, er.cx(), er.cy(), er.w * 0.38f, i, r, g, b);
            }

            for (int i = 0; i < 29; ++i) {
                const HudRect& kr = rects.companyKeyBtn[i];
                const bool isDel = (i == 28);
                const bool isSpc = (i == 27);
                batcher.addRoundedRect(kr.x, kr.y, kr.w, kr.h, dp(5.0f),
                                       isDel ? 0.36f : (isSpc ? 0.16f : 0.12f),
                                       isDel ? 0.14f : (isSpc ? 0.24f : 0.18f),
                                       isDel ? 0.16f : (isSpc ? 0.36f : 0.28f), 0.92f);
                batcher.addText(kr.x, kr.y + (kr.h - microH * 0.92f) * 0.5f, microH * 0.92f, kKeys[i], 0.96f, 0.98f, 1.0f, 1.0f, true, kr.w);
            }
        } else {
            const float pad = dp(10.0f);
            const HudRect mapCv{cp.x + pad, cp.y + dp(40.0f), cp.w * 0.62f - pad, cp.h - dp(96.0f)};
            drawEuropeBackdrop(batcher, mapCv, s);

            static constexpr float kCityLabelDx[kEuropeCityCount] = {
                0.0f, 0.0f, 0.0f, -18.0f, -14.0f, 0.0f, 14.0f, 12.0f, 0.0f, 0.0f, -6.0f
            };
            static constexpr float kCityLabelDy[kEuropeCityCount] = {
                8.0f, 8.0f, -14.0f, -13.0f, 8.0f, -14.0f, -13.0f, 7.0f, 8.0f, -14.0f, 8.0f
            };

            const auto& cities = europeCities();
            for (int i = 0; i < kEuropeCityCount; ++i) {
                const HudRect& pb = rects.setupCityBtn[i];
                const bool sel = (i == startingCityIndex);
                const float rPin = sel ? dp(7.5f) : dp(5.0f);
                batcher.addCircle(pb.cx(), pb.cy(), rPin + dp(2.0f), 0.04f, 0.06f, 0.10f, 0.92f, 0.0f);
                batcher.addCircle(pb.cx(), pb.cy(), rPin,
                                  sel ? 0.26f : 0.96f, sel ? 0.94f : 0.66f, sel ? 0.54f : 0.20f, 1.0f, 0.0f);
                batcher.addText(pb.x - dp(12.0f) + dp(kCityLabelDx[i]), pb.cy() + dp(kCityLabelDy[i]), microH * 0.78f,
                                cities[i].name, sel ? 0.98f : 0.74f, sel ? 1.0f : 0.84f, sel ? 0.96f : 0.94f, 0.95f, true, pb.w + dp(24.0f));
            }

            const auto& selCity = currentCity();
            const float infoX = mapCv.x + mapCv.w + dp(10.0f);
            const float infoW = cp.x + cp.w - pad - infoX;
            batcher.addRoundedRect(infoX, mapCv.y, infoW, mapCv.h, dp(10.0f), 0.06f, 0.10f, 0.16f, 0.92f);
            batcher.addText(infoX + dp(10.0f), mapCv.y + dp(14.0f), microH, "SELECTED FIRST HQ CITY", 0.56f, 0.80f, 0.98f, 0.95f);
            batcher.addText(infoX + dp(10.0f), mapCv.y + dp(34.0f), textH, selCity.name, 0.98f, 0.99f, 1.00f, 1.0f);
            batcher.addText(infoX + dp(10.0f), mapCv.y + dp(56.0f), smallH, selCity.country, 0.34f, 0.92f, 0.54f, 1.0f);
            batcher.addText(infoX + dp(10.0f), mapCv.y + dp(80.0f), microH, selCity.regionDesc, 0.80f, 0.88f, 0.98f, 0.95f);
            std::snprintf(buf, sizeof(buf), "DRIVER: %s (%d)", driverName.c_str(), driverAge);
            batcher.addText(infoX + dp(10.0f), mapCv.y + dp(112.0f), microH * 0.9f, buf, 0.88f, 0.92f, 0.98f, 0.95f);
            std::snprintf(buf, sizeof(buf), "FIRM: %s", companyName.c_str());
            batcher.addText(infoX + dp(10.0f), mapCv.y + dp(130.0f), microH * 0.9f, buf, 0.96f, 0.78f, 0.34f, 0.95f);
        }

        const HudRect& bk = rects.setupBackBtn;
        batcher.addEtsCard(bk.x, bk.y, bk.w, bk.h, dp(8.0f), false, 0.44f, 0.56f, 0.70f);
        batcher.addText(bk.x, bk.y + (bk.h - smallH) * 0.5f, smallH,
                        setupStep == 0 ? "< SPLASH" : "< BACK", 0.94f, 0.96f, 1.0f, 1.0f, true, bk.w);

        const HudRect& nx = rects.setupNextBtn;
        batcher.addEtsCard(nx.x, nx.y, nx.w, nx.h, dp(8.0f), true, 0.20f, 0.78f, 0.46f);
        batcher.addText(nx.x, nx.y + (nx.h - smallH) * 0.5f, smallH,
                        setupStep < 2 ? "NEXT STEP >" : "ENTER GARAGE HUB",
                        0.98f, 1.0f, 0.98f, 1.0f, true, nx.w);
        return;
    }

    if (screenMode == CareerScreenMode::HOME_HUB) {
        // Left Company & Driver Identity Panel
        const float idW = std::min(dp(224.0f), (base.vpW - base.safeLeft - base.safeRight) * 0.34f);
        const float idH = dp(176.0f);
        const float idX = base.safeLeft + dp(16.0f);
        const float idY = base.safeTop + dp(16.0f);
        batcher.addEtsCard(idX, idY, idW, idH, dp(12.0f), false, embR, embG, embB);

        drawVectorEmblem(batcher, idX + dp(28.0f), idY + dp(32.0f), dp(16.5f), selectedEmblemId, embR, embG, embB);
        batcher.addText(idX + dp(52.0f), idY + dp(16.0f), smallH, companyName.c_str(), 0.98f, 0.99f, 1.0f, 1.0f);
        std::snprintf(buf, sizeof(buf), "HQ: %s", currentCity().name);
        batcher.addText(idX + dp(52.0f), idY + dp(34.0f), microH * 0.92f, buf, 0.58f, 0.84f, 1.00f, 0.96f);

        std::snprintf(buf, sizeof(buf), "DRIVER: %s (%s)", driverName.c_str(), driverCountry.c_str());
        batcher.addText(idX + dp(12.0f), idY + dp(62.0f), microH * 0.90f, buf, 0.86f, 0.92f, 0.98f, 0.95f);

        std::snprintf(buf, sizeof(buf), "BANK: EUR %lld", static_cast<long long>(balanceEur));
        batcher.addText(idX + dp(12.0f), idY + dp(82.0f), smallH, buf, 0.34f, 0.94f, 0.54f, 1.0f);

        std::snprintf(buf, sizeof(buf), "LEVEL %d  |  XP %d  |  JOBS %d", level, xp, jobsCompleted);
        batcher.addText(idX + dp(12.0f), idY + dp(104.0f), microH * 0.88f, buf, 0.96f, 0.78f, 0.34f, 0.98f);

        batcher.addRoundedRect(idX + dp(12.0f), idY + dp(126.0f), idW - dp(24.0f), dp(34.0f), dp(7.0f),
                               googleSignedIn ? 0.10f : 0.14f, googleSignedIn ? 0.24f : 0.18f, googleSignedIn ? 0.18f : 0.24f, 0.92f);
        std::snprintf(buf, sizeof(buf), "%s",
                      googleSignedIn ? "GOOGLE CLOUD SYNC ACTIVE" : "GUEST LOCAL SAVE (TAP TO LINK)");
        batcher.addText(idX + dp(12.0f), idY + dp(137.0f), microH * 0.82f, buf,
                        googleSignedIn ? 0.42f : 0.94f, googleSignedIn ? 0.96f : 0.82f, googleSignedIn ? 0.62f : 0.44f, 1.0f, true, idW - dp(24.0f));

        // Right Vertical ETS2 Home Tiles
        auto drawTile = [&](const HudRect& r, const char* title, bool primary, float ar, float ag, float ab) {
            batcher.addEtsCard(r.x, r.y, r.w, r.h, dp(10.0f), primary, ar, ag, ab);
            batcher.addText(r.x + dp(14.0f), r.y + (r.h - smallH) * 0.5f, smallH, title, 0.98f, 0.99f, 1.00f, 1.0f);
        };
        drawTile(rects.homeHubDriveBtn,    "DRIVE",             true,  0.20f, 0.78f, 0.46f);
        drawTile(rects.homeHubShowroomBtn, "TRUCK SHOWROOM",    false, 0.94f, 0.60f, 0.18f);
        drawTile(rects.homeHubMapBtn,      "EUROPE WORLD MAP",  false, 0.26f, 0.66f, 0.98f);
        drawTile(rects.homeHubJobsBtn,     "FREIGHT DISPATCH",  false, 0.34f, 0.84f, 0.62f);
        drawTile(rects.homeHubSettingsBtn, "SETTINGS & CLOUD",  false, 0.52f, 0.62f, 0.76f);

        // Bottom Fleet Summary Strip
        const auto& activeItem = catalog_[std::clamp(showroomIndex, 0, static_cast<int>(catalog_.size()) - 1)];
        const float botW = std::min(dp(380.0f), (base.vpW - base.safeLeft - base.safeRight) * 0.56f);
        const float botX = base.safeLeft + dp(16.0f);
        const float botY = base.vpH - base.safeBottom - dp(54.0f);
        batcher.addEtsCard(botX, botY, botW, dp(42.0f), dp(10.0f), false, 0.24f, 0.66f, 0.96f);
        std::snprintf(buf, sizeof(buf), "GARAGE RIG: %s  (%d HP)", activeItem.title, activeItem.powerHp);
        batcher.addText(botX + dp(14.0f), botY + dp(8.0f), microH, buf, 0.96f, 0.98f, 1.0f, 1.0f);
        std::snprintf(buf, sizeof(buf), "%s",
                      hasActiveJob ? activeJob.cargoName : "GARAGE READY - TAP DRIVE TO ROLL OUT");
        batcher.addText(botX + dp(14.0f), botY + dp(23.0f), microH * 0.88f, buf, 0.58f, 0.84f, 0.98f, 0.95f);
        return;
    }

    if (screenMode == CareerScreenMode::SHOWROOM) {
        const auto& item = catalog_[std::clamp(showroomIndex, 0, static_cast<int>(catalog_.size()) - 1)];
        const bool owned = isVehicleOwned(item.vehicleClass);
        const bool canAfford = (balanceEur >= item.priceEur);

        // Top showroom header ribbon
        const float topW = std::min(dp(380.0f), base.vpW - dp(24.0f));
        const float topX = (base.vpW - topW) * 0.5f;
        const float topY = base.safeTop + dp(8.0f);
        batcher.addEtsCard(topX, topY, topW, dp(42.0f), dp(10.0f), false, embR, embG, embB);
        drawVectorEmblem(batcher, topX + dp(22.0f), topY + dp(21.0f), dp(13.0f), selectedEmblemId, embR, embG, embB);
        batcher.addText(topX + dp(42.0f), topY + dp(8.0f), smallH, "EUROPEAN GARAGE & SHOWROOM", 0.96f, 0.98f, 1.0f, 1.0f);
        std::snprintf(buf, sizeof(buf), "BANK: EUR %lld", static_cast<long long>(balanceEur));
        batcher.addText(topX + dp(42.0f), topY + dp(23.0f), microH, buf, 0.34f, 0.92f, 0.54f, 1.0f);

        // Ground-only default filter tabs (ALL ROAD excludes Air & Sea unless AIR/SEA clicked)
        static const char* kCatNames[7] = {"ALL ROAD", "TRUCKS", "VANS", "CARS", "BUSES", "MOTO", "AIR/SEA"};
        for (int c = 0; c < 7; ++c) {
            const HudRect& cr = rects.showroomCatBtn[c];
            const bool active = (static_cast<int>(showroomFilterTab) == c);
            batcher.addEtsCard(cr.x, cr.y, cr.w, cr.h, dp(6.0f), active,
                               c == 6 ? 0.24f : 0.94f, c == 6 ? 0.64f : 0.60f, c == 6 ? 0.96f : 0.18f);
            batcher.addText(cr.x, cr.y + (cr.h - microH * 0.85f) * 0.5f, microH * 0.85f, kCatNames[c],
                            0.98f, 0.98f, 1.00f, 1.0f, true, cr.w);
        }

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

        batcher.addEtsCard(rects.showroomBackBtn.x, rects.showroomBackBtn.y, rects.showroomBackBtn.w, rects.showroomBackBtn.h, dp(8.0f), false, 0.42f, 0.56f, 0.72f);
        batcher.addText(rects.showroomBackBtn.x, rects.showroomBackBtn.y + dp(11.0f), microH, "HOME HUB", 0.92f, 0.96f, 1.0f, 1.0f, true, rects.showroomBackBtn.w);

        const HudRect& ab = rects.showroomActionBtn;
        if (owned) {
            batcher.addEtsCard(ab.x, ab.y, ab.w, ab.h, dp(8.0f), true, 0.20f, 0.76f, 0.46f);
            batcher.addText(ab.x, ab.y + dp(11.0f), smallH, "DRIVE THIS RIG", 0.98f, 1.0f, 0.98f, 1.0f, true, ab.w);
        } else {
            batcher.addEtsCard(ab.x, ab.y, ab.w, ab.h, dp(8.0f), canAfford,
                               canAfford ? 0.92f : 0.48f, canAfford ? 0.60f : 0.22f, canAfford ? 0.18f : 0.22f);
            std::snprintf(buf, sizeof(buf), "BUY EUR %d", item.priceEur);
            batcher.addText(ab.x, ab.y + dp(11.0f), smallH, buf, 0.98f, 0.98f, 1.0f, canAfford ? 1.0f : 0.55f, true, ab.w);
        }
        return;
    }

    if (screenMode == CareerScreenMode::EUROPE_MAP_MODAL) {
        batcher.addRect(0.0f, 0.0f, base.vpW, base.vpH, 0.02f, 0.04f, 0.08f, 0.74f);
        const HudRect& ep = rects.europeMapPanel;
        batcher.addEtsCard(ep.x, ep.y, ep.w, ep.h, dp(13.0f), false, 0.26f, 0.66f, 0.98f);
        batcher.addText(ep.x + dp(14.0f), ep.y + dp(12.0f), textH, "PAN-EUROPEAN LOGISTICS MAP", 0.96f, 0.98f, 1.00f, 1.0f);

        batcher.addEtsCard(rects.europeMapCloseBtn.x, rects.europeMapCloseBtn.y, rects.europeMapCloseBtn.w, rects.europeMapCloseBtn.h, dp(7.0f), true, 0.86f, 0.28f, 0.24f);
        batcher.addText(rects.europeMapCloseBtn.x, rects.europeMapCloseBtn.y + dp(8.0f), microH, "CLOSE", 0.98f, 0.98f, 1.0f, 1.0f, true, rects.europeMapCloseBtn.w);

        const HudRect& cv = rects.europeMapCanvas;
        drawEuropeBackdrop(batcher, cv, s);

        // Active GPS route guidance line from player live coordinate to target city / Freight Job destination
        {
            const float pxNorm = std::clamp(0.55f + static_cast<float>(playerX / 48000.0), 0.06f, 0.94f);
            const float pzNorm = std::clamp(0.46f + static_cast<float>(playerZ / 52000.0), 0.10f, 0.90f);
            const float startX = cv.x + cv.w * pxNorm;
            const float startY = cv.y + cv.h * pzNorm;

            const auto& citiesAll = europeCities();
            const double navTargetX = hasActiveJob
                ? activeJob.destX
                : citiesAll[std::clamp(selectedMapCityIndex, 0, kEuropeCityCount - 1)].worldX;
            const double navTargetZ = hasActiveJob
                ? activeJob.destZ
                : citiesAll[std::clamp(selectedMapCityIndex, 0, kEuropeCityCount - 1)].worldZ;
            const float dstNormX = std::clamp(0.55f + static_cast<float>(navTargetX / 48000.0), 0.06f, 0.94f);
            const float dstNormY = std::clamp(0.46f + static_cast<float>(navTargetZ / 52000.0), 0.10f, 0.90f);
            const float endX = cv.x + cv.w * dstNormX;
            const float endY = cv.y + cv.h * dstNormY;

            const float midX = (startX + endX) * 0.5f + (endY - startY) * 0.08f;
            const float midY = (startY + endY) * 0.5f - (endX - startX) * 0.08f;
            batcher.addLine(startX, startY, midX, midY, dp(3.0f), 0.16f, 0.94f, 0.96f, 0.92f);
            batcher.addLine(midX, midY, endX, endY, dp(3.0f), 0.16f, 0.94f, 0.96f, 0.92f);
            batcher.addCircle(endX, endY, dp(9.0f), 0.16f, 0.96f, 0.62f, 0.92f, dp(6.0f));
        }

        static constexpr float kMapLabelDx[kEuropeCityCount] = {
            0.0f, 0.0f, 0.0f, -18.0f, -14.0f, 0.0f, 14.0f, 12.0f, 0.0f, 0.0f, -6.0f
        };
        static constexpr float kMapLabelDy[kEuropeCityCount] = {
            8.0f, 8.0f, -14.0f, -13.0f, 8.0f, -14.0f, -13.0f, 7.0f, 8.0f, -14.0f, 8.0f
        };

        const auto& cities = europeCities();
        for (int i = 0; i < kEuropeCityCount; ++i) {
            const HudRect& cb = rects.europeMapCityBtn[i];
            const bool sel = (i == selectedMapCityIndex);
            const bool isHq = (i == startingCityIndex);
            const float pr = sel ? dp(7.5f) : dp(4.8f);
            batcher.addCircle(cb.cx(), cb.cy(), pr + dp(2.0f), 0.04f, 0.06f, 0.10f, 0.92f, 0.0f);
            batcher.addCircle(cb.cx(), cb.cy(), pr,
                              isHq ? 0.24f : (sel ? 0.98f : 0.56f),
                              isHq ? 0.92f : (sel ? 0.72f : 0.80f),
                              isHq ? 0.52f : (sel ? 0.20f : 0.98f), 1.0f, 0.0f);
            batcher.addText(cb.x - dp(12.0f) + dp(kMapLabelDx[i]), cb.cy() + dp(kMapLabelDy[i]), microH * 0.76f,
                            cities[i].name, sel ? 0.98f : 0.76f, sel ? 1.0f : 0.86f, 0.96f, 0.95f, true, cb.w + dp(24.0f));
        }

        // Player live coordinate & rotated directional heading chevron projected onto Europe canvas
        const float pxNorm = std::clamp(0.55f + static_cast<float>(playerX / 48000.0), 0.06f, 0.94f);
        const float pzNorm = std::clamp(0.46f + static_cast<float>(playerZ / 52000.0), 0.10f, 0.90f);
        const float pcx = cv.x + cv.w * pxNorm;
        const float pcy = cv.y + cv.h * pzNorm;
        const float dirX = std::cos(playerYawRad);
        const float dirY = -std::sin(playerYawRad);
        batcher.addCircle(pcx, pcy, dp(7.5f), 0.05f, 0.14f, 0.24f, 0.82f, dp(4.5f));
        batcher.addTri(pcx + dirX * dp(8.5f), pcy + dirY * dp(8.5f),
                       pcx - dirX * dp(4.5f) - dirY * dp(5.5f), pcy - dirY * dp(4.5f) + dirX * dp(5.5f),
                       pcx - dirX * dp(4.5f) + dirY * dp(5.5f), pcy - dirY * dp(4.5f) - dirX * dp(5.5f),
                       0.28f, 0.96f, 1.00f, 1.0f);

        const auto& sc = cities[std::clamp(selectedMapCityIndex, 0, kEuropeCityCount - 1)];
        const float sideX = cv.x + cv.w + dp(10.0f);
        const float sideW = ep.x + ep.w - dp(12.0f) - sideX;
        batcher.addRoundedRect(sideX, cv.y, sideW, cv.h - dp(48.0f), dp(10.0f), 0.06f, 0.10f, 0.16f, 0.92f);
        batcher.addText(sideX + dp(10.0f), cv.y + dp(14.0f), smallH, sc.name, 0.98f, 0.99f, 1.00f, 1.0f);
        batcher.addText(sideX + dp(10.0f), cv.y + dp(34.0f), microH, sc.country, 0.36f, 0.94f, 0.56f, 1.0f);
        batcher.addText(sideX + dp(10.0f), cv.y + dp(56.0f), microH * 0.9f, sc.regionDesc, 0.76f, 0.86f, 0.98f, 0.95f);
        const double distKm = std::hypot(sc.worldX - playerX, sc.worldZ - playerZ) / 1000.0;
        std::snprintf(buf, sizeof(buf), "DIST: %.1f KM", distKm);
        batcher.addText(sideX + dp(10.0f), cv.y + dp(82.0f), microH, buf, 0.98f, 0.76f, 0.28f, 1.0f);
        if (selectedMapCityIndex == startingCityIndex) {
            batcher.addText(sideX + dp(10.0f), cv.y + dp(104.0f), microH * 0.86f, "* YOUR COMPANY HQ *", 0.24f, 0.92f, 0.52f, 1.0f);
        }

        const HudRect& tb = rects.europeMapTravelBtn;
        batcher.addEtsCard(tb.x, tb.y, tb.w, tb.h, dp(9.0f), true, 0.20f, 0.76f, 0.46f);
        batcher.addText(tb.x, tb.y + (tb.h - smallH) * 0.5f, smallH, "TRAVEL / DRIVE", 0.98f, 1.0f, 0.98f, 1.0f, true, tb.w);
        return;
    }

    // In-World Career Home Hub Pill + stacked Bank / Level (fits 108dp box, zero overlap with Fleet Switcher!)
    {
        const HudRect& sq = rects.showroomQuickBtn;
        batcher.addEtsCard(sq.x, sq.y, sq.w, sq.h, dp(7.0f), false, 0.92f, 0.60f, 0.18f);
        drawVectorEmblem(batcher, sq.x + dp(13.0f), sq.cy(), dp(8.5f), selectedEmblemId, embR, embG, embB);
        batcher.addText(sq.x + dp(25.0f), sq.y + dp(9.0f), microH * 0.92f, "HOME HUB", 0.96f, 0.98f, 1.0f, 1.0f);

        if (balanceEur >= 1000000LL) {
            std::snprintf(buf, sizeof(buf), "EUR %.1fM|L%d", static_cast<double>(balanceEur) / 1000000.0, level);
        } else if (balanceEur >= 10000LL) {
            std::snprintf(buf, sizeof(buf), "EUR %lldK|L%d", static_cast<long long>(balanceEur / 1000LL), level);
        } else {
            std::snprintf(buf, sizeof(buf), "EUR %lld|L%d", static_cast<long long>(balanceEur), level);
        }
        batcher.addText(sq.x + dp(25.0f), sq.y + dp(26.0f), microH * 0.78f, buf, 0.38f, 0.94f, 0.56f, 0.98f);
    }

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
            batcher.addText(pp.x + dp(14.0f), pp.y + dp(8.0f), microH, buf, 0.96f, 0.98f, 1.0f, 1.0f);
            std::snprintf(buf, sizeof(buf), "PAYOUT EUR %d  |  REL %+.0f DEG", activeJob.payoutEur, relAng * 57.2958);
            batcher.addText(pp.x + dp(14.0f), pp.y + dp(23.0f), microH * 0.9f, buf, 0.36f, 0.92f, 0.56f, 0.95f);
        } else {
            const double bayDist = std::hypot(activePickupBayX() - playerX, activePickupBayZ() - playerZ);
            const bool pulse = std::sin(simTimeSec * 4.5) > 0.0;
            batcher.addEtsCard(pp.x, pp.y, pp.w, pp.h, dp(10.0f), insidePickupBay || pulse,
                               insidePickupBay ? 0.20f : 0.92f, insidePickupBay ? 0.86f : 0.62f, insidePickupBay ? 0.48f : 0.16f);
            if (insidePickupBay) {
                batcher.addText(pp.x, pp.y + dp(14.0f), smallH, "IN PICKUP BAY - TAP FOR JOBS", 0.98f, 1.0f, 0.98f, 1.0f, true, pp.w);
            } else {
                std::snprintf(buf, sizeof(buf), "HQ PICKUP BAY (%.0f M) - TAP FOR JOBS", bayDist);
                batcher.addText(pp.x, pp.y + dp(14.0f), microH * 0.92f, buf, 0.98f, 0.96f, 0.86f, 1.0f, true, pp.w);
            }
        }

        const bool blinkPhase = (std::fmod(simTimeSec, 0.72) < 0.36);
        const bool lLit = (leftBlinkerOn || hazardOn) && blinkPhase;
        const bool rLit = (rightBlinkerOn || hazardOn) && blinkPhase;
        batcher.addEtsCard(rects.blinkerLeftBtn.x, rects.blinkerLeftBtn.y, rects.blinkerLeftBtn.w, rects.blinkerLeftBtn.h, dp(7.0f), lLit, 0.98f, 0.68f, 0.12f);
        batcher.addText(rects.blinkerLeftBtn.x, rects.blinkerLeftBtn.y + dp(9.0f), smallH, "<", 0.98f, 0.98f, 1.0f, 1.0f, true, rects.blinkerLeftBtn.w);

        batcher.addEtsCard(rects.hazardBtn.x, rects.hazardBtn.y, rects.hazardBtn.w, rects.hazardBtn.h, dp(7.0f), hazardOn && blinkPhase, 0.96f, 0.24f, 0.20f);
        batcher.addText(rects.hazardBtn.x, rects.hazardBtn.y + dp(9.0f), microH * 0.85f, "HAZ", 0.98f, 0.92f, 0.92f, 1.0f, true, rects.hazardBtn.w);

        batcher.addEtsCard(rects.blinkerRightBtn.x, rects.blinkerRightBtn.y, rects.blinkerRightBtn.w, rects.blinkerRightBtn.h, dp(7.0f), rLit, 0.98f, 0.68f, 0.12f);
        batcher.addText(rects.blinkerRightBtn.x, rects.blinkerRightBtn.y + dp(9.0f), smallH, ">", 0.98f, 0.98f, 1.0f, 1.0f, true, rects.blinkerRightBtn.w);

        // Ignition / Engine Start Switch (ENG)
        {
            const float er = engineCranking ? 0.98f : (engineIgnitionOn ? 0.22f : 0.78f);
            const float eg = engineCranking ? 0.72f : (engineIgnitionOn ? 0.88f : 0.24f);
            const float eb = engineCranking ? 0.16f : (engineIgnitionOn ? 0.46f : 0.22f);
            batcher.addEtsCard(rects.engineStartBtn.x, rects.engineStartBtn.y, rects.engineStartBtn.w, rects.engineStartBtn.h,
                               dp(7.0f), engineIgnitionOn || engineCranking, er, eg, eb);
            const char* engTxt = engineCranking ? "CRK" : (engineIgnitionOn ? "ENG" : "OFF");
            batcher.addText(rects.engineStartBtn.x, rects.engineStartBtn.y + dp(9.0f), microH * 0.85f, engTxt, 0.98f, 0.99f, 1.0f, 1.0f, true, rects.engineStartBtn.w);
        }

        // Windshield Wiper Quick Switch (WIP)
        {
            static const char* kWipTxt[4] = {"WIP", "INT", "W1", "W2"};
            const int wm = std::clamp(wiperModeInt, 0, 3);
            batcher.addEtsCard(rects.wiperQuickBtn.x, rects.wiperQuickBtn.y, rects.wiperQuickBtn.w, rects.wiperQuickBtn.h,
                               dp(7.0f), wm > 0, 0.24f, 0.76f, 0.96f);
            batcher.addText(rects.wiperQuickBtn.x, rects.wiperQuickBtn.y + dp(9.0f), microH * 0.85f, kWipTxt[wm], 0.98f, 0.98f, 1.0f, 1.0f, true, rects.wiperQuickBtn.w);
        }

        batcher.addEtsCard(rects.lightsQuickBtn.x, rects.lightsQuickBtn.y, rects.lightsQuickBtn.w, rects.lightsQuickBtn.h, dp(7.0f), headlightsOn, highBeamOn ? 0.28f : 0.92f, highBeamOn ? 0.64f : 0.84f, highBeamOn ? 1.0f : 0.24f);
        batcher.addText(rects.lightsQuickBtn.x, rects.lightsQuickBtn.y + dp(9.0f), microH * 0.85f, highBeamOn ? "HI" : (headlightsOn ? "LO" : "LT"), 0.98f, 0.98f, 1.0f, 1.0f, true, rects.lightsQuickBtn.w);

        batcher.addEtsCard(rects.hornBtn.x, rects.hornBtn.y, rects.hornBtn.w, rects.hornBtn.h, dp(7.0f), hornHeld, 0.24f, 0.72f, 0.98f);
        batcher.addText(rects.hornBtn.x, rects.hornBtn.y + dp(9.0f), microH * 0.85f, "HRN", 0.98f, 0.98f, 1.0f, 1.0f, true, rects.hornBtn.w);
    }

    if (screenMode == CareerScreenMode::PICKUP_JOB_BOARD) {
        batcher.addRect(0.0f, 0.0f, base.vpW, base.vpH, 0.02f, 0.04f, 0.07f, 0.66f);
        const HudRect& jb = rects.jobBoardPanel;
        batcher.addEtsCard(jb.x, jb.y, jb.w, jb.h, dp(13.0f), false, 0.20f, 0.82f, 0.52f);
        batcher.addText(jb.x + dp(14.0f), jb.y + dp(12.0f), textH, "FREIGHT DISPATCH MARKET", 0.96f, 0.98f, 1.0f, 1.0f);

        batcher.addEtsCard(rects.jobCloseBtn.x, rects.jobCloseBtn.y, rects.jobCloseBtn.w, rects.jobCloseBtn.h, dp(7.0f), true, 0.86f, 0.28f, 0.24f);
        batcher.addText(rects.jobCloseBtn.x, rects.jobCloseBtn.y + dp(8.0f), microH, "CLOSE", 0.98f, 0.98f, 1.0f, 1.0f, true, rects.jobCloseBtn.w);

        (void)activeClass;
        for (int i = 0; i < 5 && i < static_cast<int>(offers_.size()); ++i) {
            const auto& job = offers_[i];
            const HudRect& jc = rects.jobCardBtn[i];
            batcher.addEtsCard(jc.x, jc.y, jc.w, jc.h, dp(8.0f), false, 0.24f, 0.64f, 0.96f);
            std::snprintf(buf, sizeof(buf), "[%s] %s -> %s", job.facilityKind, job.cargoName, job.destinationName);
            batcher.addText(jc.x + dp(10.0f), jc.y + dp(6.0f), microH * 0.92f, buf, 0.96f, 0.98f, 1.0f, 1.0f);
            std::snprintf(buf, sizeof(buf), "FROM %s  |  %.1fT  |  %.1f KM", job.originName, job.massTons, job.distanceKm);
            batcher.addText(jc.x + dp(10.0f), jc.y + dp(22.0f), microH * 0.80f, buf, 0.66f, 0.84f, 0.98f, 0.95f);
            std::snprintf(buf, sizeof(buf), "ACCEPT EUR %d", job.payoutEur);
            batcher.addText(jc.x + jc.w - dp(122.0f), jc.y + (jc.h - microH) * 0.5f, microH, buf, 0.34f, 0.94f, 0.56f, 1.0f);
        }
    }
}

} // namespace gwts
