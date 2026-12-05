#pragma once

#include <string>
#include <vector>

namespace gwts {

struct CareerCityHub {
    const char* id;
    const char* name;
    const char* country;
    const char* regionTag;
    double worldX;
    double worldY;
    double worldZ;
    bool hasPort;
    bool hasAirport;
    bool hasRailTerminal;
    const char* description;
};

class CareerWorldEngine {
public:
    static constexpr double kWorldHalfExtentM = 20000.0;

    static const std::vector<CareerCityHub>& cities();
    static const CareerCityHub& cityById(const std::string& id);
    static const CareerCityHub& nearestCity(double x, double z);
    static double distanceKmBetween(const CareerCityHub& a, const CareerCityHub& b);

    // Serializes the Pan-European cities, landmass polygons, and road/rail spline routes as JSON for Android Map UI.
    static std::string exportWorldCatalogJson();

    // Generates dynamic multi-modal European freight contracts in C++ around the player's current position & level.
    static std::string generateFreightBoardJson(double currentX, double currentZ, int level);

    // Evaluates live trip XP, leveling, fuel economy, nearest city, and freight delivery completion in C++.
    static std::string evaluateCareerStepJson(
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
    );
};

} // namespace gwts
