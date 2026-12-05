#include "gwts_career_world.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <sstream>

namespace gwts {

namespace {

bool equalsIgnoreCase(const std::string& a, const char* b) {
    if (!b) return false;
    std::string sb(b);
    if (a.size() != sb.size()) return false;
    for (size_t i = 0; i < a.size(); ++i) {
        if (std::tolower(static_cast<unsigned char>(a[i])) !=
            std::tolower(static_cast<unsigned char>(sb[i]))) {
            return false;
        }
    }
    return true;
}

struct PointXZ {
    double x;
    double z;
};

struct SplineRouteDef {
    const char* id;
    const char* name;
    bool isRail;
    std::vector<PointXZ> points;
};

} // namespace

const std::vector<CareerCityHub>& CareerWorldEngine::cities() {
    static const std::vector<CareerCityHub> kCities = {
        {"lisbon", "Lisbon", "Portugal", "Atlantic Coast", -17800.0, 28.0, 14200.0, true, false, true, "Atlantic maritime gateway along the Tagus estuary."},
        {"madrid", "Madrid", "Spain", "Iberia Plateau", -12600.0, 65.0, 12800.0, false, false, true, "Central Iberian logistics hub on the A6 expressway."},
        {"london", "London", "United Kingdom", "Thames Basin", -10800.0, 22.0, -9600.0, false, true, true, "British Isles freight & Heathrow aviation terminal."},
        {"dover", "Dover", "United Kingdom", "English Channel", -8400.0, 34.0, -7600.0, true, false, true, "Cross-Channel ferry & bridge approach hub."},
        {"rotterdam", "Rotterdam", "Netherlands", "North Sea", -3200.0, 14.0, -4800.0, true, false, true, "North Sea container corridor connecting Benelux to Germany."},
        {"paris", "Paris / Metro", "France", "Ile-de-France", 0.0, 14.0, 0.0, false, true, true, "Central European E50/M1 interchange & orbital logistics ring."},
        {"seaport", "West Seaport", "France", "Bay of Biscay", -5960.0, 2.4, -100.0, true, false, true, "Deepwater Ro-Ro ferry quay & trans-Atlantic container berths."},
        {"airport", "Metro Airport", "France", "Paris Nord", -2400.0, 22.0, -3300.0, false, true, false, "2.2 km paved runway for ATR-72 regional freight & passenger flights."},
        {"zurich", "Zurich", "Switzerland", "Alpine Foothills", 4800.0, 185.0, 3200.0, false, false, true, "High-altitude Alpine logistics gateway near Mont Tunnel."},
        {"milan", "Milan", "Italy", "Po Valley", 6400.0, 82.0, 9800.0, false, false, true, "Northern Italian rail & industrial distribution corridor."},
        {"berlin", "Berlin", "Germany", "Central Europe", 6200.0, 38.0, -5200.0, false, true, true, "E40 continental rail, Brandenburg airfield & Nordic junction."},
        {"stockholm", "Stockholm", "Sweden", "Scandinavia", 7800.0, 26.0, -15800.0, true, false, true, "Baltic archipelago terminal north of the Oresund Strait Bridge."},
        {"warsaw", "Warsaw", "Poland", "Vistula Basin", 11200.0, 48.0, -6800.0, false, false, true, "Eastern European E40 motorway & freight rail junction."},
        {"kyiv", "Kyiv", "Ukraine", "Dnieper Plains", 15200.0, 62.0, -3800.0, false, false, true, "Broad steppe freight hub linking Warsaw to Moscow."},
        {"moscow", "Moscow", "Russia", "Eurasian Steppe", 18200.0, 88.0, -11800.0, false, false, true, "Northeastern continental terminus of the E40 corridor."},
        {"istanbul", "Istanbul", "Turkey", "Bosphorus Strait", 14800.0, 42.0, 11400.0, true, true, true, "Transcontinental Bosphorus Bridge & Mediterranean air-sea port."},
        {"ankara", "Ankara", "Turkey", "Anatolia", 18200.0, 120.0, 14600.0, false, false, true, "Southeastern Anatolian plateau terminus on the E80 highway."}
    };
    return kCities;
}

const CareerCityHub& CareerWorldEngine::cityById(const std::string& id) {
    const auto& list = cities();
    for (const auto& c : list) {
        if (equalsIgnoreCase(id, c.id)) return c;
    }
    return list[5]; // Paris fallback
}

const CareerCityHub& CareerWorldEngine::nearestCity(double x, double z) {
    const auto& list = cities();
    const CareerCityHub* best = &list[5];
    double bestDist = 1e18;
    for (const auto& c : list) {
        const double d = std::hypot(c.worldX - x, c.worldZ - z);
        if (d < bestDist) {
            bestDist = d;
            best = &c;
        }
    }
    return *best;
}

double CareerWorldEngine::distanceKmBetween(const CareerCityHub& a, const CareerCityHub& b) {
    return std::max(1.2, std::hypot(b.worldX - a.worldX, b.worldZ - a.worldZ) / 1000.0);
}

std::string CareerWorldEngine::exportWorldCatalogJson() {
    static const std::vector<PointXZ> kMainland = {
        {-18800.0, 15400.0}, {-18600.0, 11800.0}, {-13600.0, 9200.0}, {-6100.0, 1600.0},
        {-5800.0, -3900.0}, {-3200.0, -5200.0}, {1800.0, -6900.0}, {6350.0, -8600.0},
        {11800.0, -9800.0}, {18900.0, -14200.0}, {19600.0, 16800.0}, {14800.0, 13200.0},
        {6200.0, 12800.0}, {-1500.0, 13400.0}, {-10200.0, 15600.0}
    };
    static const std::vector<PointXZ> kBritain = {
        {-14600.0, -6800.0}, {-15000.0, -14600.0}, {-8800.0, -15200.0}, {-7600.0, -7400.0}, {-11200.0, -6100.0}
    };
    static const std::vector<PointXZ> kScandinavia = {
        {5200.0, -11800.0}, {6200.0, -18600.0}, {13400.0, -18800.0}, {11200.0, -11600.0}, {7050.0, -11400.0}
    };
    static const std::vector<SplineRouteDef> kRoutes = {
        {"e50", "E50 Trans-Europe", false, {{-5960.0,-100.0},{-2400.0,-3000.0},{-1350.0,0.0},{0.0,0.0},{1200.0,2240.0},{4600.0,6200.0},{5800.0,6200.0},{8400.0,8200.0}}},
        {"iberia", "A6 Iberia Corridor", false, {{0.0,0.0},{0.0,4500.0},{-5400.0,9200.0},{-12600.0,12800.0},{-17800.0,14200.0}}},
        {"channel_uk", "M2 Channel Crossing", false, {{-3500.0,-2200.0},{-5600.0,-4000.0},{-8400.0,-7600.0},{-10800.0,-9600.0},{-12400.0,-12200.0}}},
        {"e40", "E40 East Europe", false, {{-5600.0,-4000.0},{-3200.0,-4800.0},{0.0,-4500.0},{6200.0,-5200.0},{11200.0,-6800.0},{15200.0,-3800.0},{18200.0,-11800.0}}},
        {"nordic", "E4 Nordic Oresund", false, {{6200.0,-5200.0},{6350.0,-8600.0},{7050.0,-12100.0},{7800.0,-15800.0}}},
        {"e80", "E80 Alpine - Anatolia", false, {{4000.0,3000.0},{4800.0,3200.0},{6400.0,9800.0},{12200.0,10200.0},{14800.0,11400.0},{18200.0,14600.0}}},
        {"rail_main", "Trans-EU Freight Rail", true, {{-17800.0,14200.0},{-12600.0,12800.0},{-600.0,7000.0},{250.0,-250.0},{-3600.0,-2600.0},{-8400.0,-7600.0},{-10800.0,-9600.0}}},
        {"rail_east", "Berlin-Moscow-Istanbul Rail", true, {{250.0,-250.0},{6200.0,-5200.0},{11200.0,-6800.0},{15200.0,-3800.0},{18200.0,-11800.0}}}
    };

    auto writePoly = [](std::ostringstream& ss, const std::vector<PointXZ>& pts) {
        ss << "[";
        for (size_t i = 0; i < pts.size(); ++i) {
            if (i > 0) ss << ",";
            ss << "[" << pts[i].x << "," << pts[i].z << "]";
        }
        ss << "]";
    };

    std::ostringstream ss;
    ss << "{\"worldHalfExtentM\":" << kWorldHalfExtentM << ",\"cities\":[";
    const auto& list = cities();
    for (size_t i = 0; i < list.size(); ++i) {
        const auto& c = list[i];
        if (i > 0) ss << ",";
        ss << "{\"id\":\"" << c.id << "\",\"name\":\"" << c.name
           << "\",\"country\":\"" << c.country << "\",\"regionTag\":\"" << c.regionTag
           << "\",\"worldX\":" << c.worldX << ",\"worldY\":" << c.worldY << ",\"worldZ\":" << c.worldZ
           << ",\"hasPort\":" << (c.hasPort ? "true" : "false")
           << ",\"hasAirport\":" << (c.hasAirport ? "true" : "false")
           << ",\"hasRailTerminal\":" << (c.hasRailTerminal ? "true" : "false")
           << ",\"description\":\"" << c.description << "\"}";
    }
    ss << "],\"mainlandPolygonXZ\":";
    writePoly(ss, kMainland);
    ss << ",\"britishIslesPolygonXZ\":";
    writePoly(ss, kBritain);
    ss << ",\"scandinaviaPolygonXZ\":";
    writePoly(ss, kScandinavia);
    ss << ",\"mapRoutes\":[";
    for (size_t i = 0; i < kRoutes.size(); ++i) {
        const auto& r = kRoutes[i];
        if (i > 0) ss << ",";
        ss << "{\"id\":\"" << r.id << "\",\"name\":\"" << r.name
           << "\",\"isRail\":" << (r.isRail ? "true" : "false") << ",\"pointsXZ\":";
        writePoly(ss, r.points);
        ss << "}";
    }
    ss << "]}";
    return ss.str();
}

std::string CareerWorldEngine::generateFreightBoardJson(double currentX, double currentZ, int level) {
    struct CargoTemplate {
        const char* title;
        int vehicleClass;
        double ratePerKm;
    };
    static constexpr CargoTemplate kTemplates[8] = {
        {"Precision Machine Parts (18 t)", 0, 145.0},
        {"Medical Cold-Chain Priority (4.2 t)", 1, 120.0},
        {"Regional Shuttle Charter (14 pax)", 4, 95.0},
        {"VIP Diplomatic Escort Transfer", 3, 110.0},
        {"High-Speed Intermodal Rail Consist", 6, 175.0},
        {"Cross-Channel Container Ferry Run", 7, 190.0},
        {"Regional Air-Cargo Overnight Express", 8, 260.0},
        {"Alpine Courier Dispatch (Motorbike)", 5, 92.0}
    };

    const CareerCityHub& origin = nearestCity(currentX, currentZ);
    const double tierBonus = 1.0 + std::max(0, level - 1) * 0.08;

    std::vector<const CareerCityHub*> dests;
    for (const auto& c : cities()) {
        if (!equalsIgnoreCase(c.id, origin.id)) {
            dests.push_back(&c);
        }
    }
    std::sort(dests.begin(), dests.end(), [&](const CareerCityHub* a, const CareerCityHub* b) {
        return distanceKmBetween(origin, *a) > distanceKmBetween(origin, *b);
    });

    std::ostringstream ss;
    ss << "[";
    for (int i = 0; i < 8; ++i) {
        const auto& tpl = kTemplates[i];
        const CareerCityHub* dest = dests[(i * 2 + std::max(1, level)) % dests.size()];
        if (tpl.vehicleClass == 7) {
            for (const auto* d : dests) {
                if (d->hasPort) { dest = d; break; }
            }
        } else if (tpl.vehicleClass == 8) {
            for (const auto* d : dests) {
                if (d->hasAirport) { dest = d; break; }
            }
        }
        const double dist = distanceKmBetween(origin, *dest);
        const long long payout = std::llround((680.0 + dist * tpl.ratePerKm) * tierBonus);
        const long long xp = std::llround(120.0 + dist * 28.0);
        const double roundedDist = std::llround(dist * 10.0) / 10.0;
        const char* deadline = (dist > 25.0) ? "Long-Haul Charter"
                              : ((dist > 12.0) ? "Cross-Border Contract" : "Regional Express");

        if (i > 0) ss << ",";
        ss << "{\"offerId\":\"" << origin.id << "_" << dest->id << "_" << i << "\""
           << ",\"originCityId\":\"" << origin.id << "\""
           << ",\"destinationCityId\":\"" << dest->id << "\""
           << ",\"cargoTitle\":\"" << tpl.title << "\""
           << ",\"requiredVehicleClass\":" << tpl.vehicleClass
           << ",\"distanceKm\":" << roundedDist
           << ",\"payoutEur\":" << payout
           << ",\"xpReward\":" << xp
           << ",\"deadlineLabel\":\"" << deadline << "\"}";
    }
    ss << "]";
    return ss.str();
}

std::string CareerWorldEngine::evaluateCareerStepJson(
    double liveX,
    double liveZ,
    double deltaKm,
    double prevFuelRatio,
    double engineFuelRatio,
    long long prevBankEur,
    long long prevXp,
    const std::string& activeDestCityId,
    double activeJobDistKm,
    long long activeJobPayoutEur
) {
    const double safeDeltaKm = std::max(0.0, deltaKm);
    long long newBank = std::max(0LL, prevBankEur);
    long long newXp = std::max(0LL, prevXp) + std::llround(safeDeltaKm * 35.0);

    const double fuelDrop = std::clamp(safeDeltaKm * 0.012, 0.0, 0.25);
    const double validEngineFuel = (engineFuelRatio >= 0.02 && engineFuelRatio <= 1.0) ? engineFuelRatio : prevFuelRatio;
    const double newFuel = std::clamp(std::min(validEngineFuel, prevFuelRatio - fuelDrop), 0.02, 1.0);

    const CareerCityHub& nearestHub = nearestCity(liveX, liveZ);

    bool delivered = false;
    std::string destCityName;
    if (!activeDestCityId.empty()) {
        const CareerCityHub& dest = cityById(activeDestCityId);
        const double distToDest = std::hypot(liveX - dest.worldX, liveZ - dest.worldZ);
        if (distToDest <= 1200.0) {
            delivered = true;
            destCityName = dest.name;
            newBank = std::clamp(newBank + std::max(0LL, activeJobPayoutEur), 0LL, 1000000000LL);
            newXp += (150LL + std::llround(std::max(0.0, activeJobDistKm)) * 25LL);
        }
    }

    const int newLevel = std::clamp(1 + static_cast<int>(newXp / 1500LL), 1, 200);

    std::ostringstream ss;
    ss << "{\"bankEur\":" << newBank
       << ",\"xp\":" << newXp
       << ",\"level\":" << newLevel
       << ",\"fuelRatio\":" << newFuel
       << ",\"nearestCityId\":\"" << nearestHub.id << "\""
       << ",\"nearestCityName\":\"" << nearestHub.name << "\""
       << ",\"delivered\":" << (delivered ? "true" : "false")
       << ",\"destCityName\":\"" << destCityName << "\"}";
    return ss.str();
}

} // namespace gwts
