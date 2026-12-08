#pragma once

#include "gwts_intersections.hpp"
#include "gwts_traffic_mass.hpp"
#include <cstdint>
#include <vector>

namespace gwts {

struct SpeedRadarCamera {
    int32_t cameraId = 0;
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
    float yawRad = 0.0f;
    int32_t speedLimitKmh = 80;
    float flashTimerSec = 0.0f;
    float cooldownSec = 0.0f;
};

enum class TrafficOffenseKind : uint8_t {
    NONE = 0,
    SPEEDING_RADAR = 1,
    RED_LIGHT_RUN = 2,
    NIGHT_NO_HEADLIGHTS = 3,
    AT_FAULT_COLLISION = 4
};

class TrafficLawSystem {
public:
    bool trafficOffensesEnabled = true;
    std::vector<SpeedRadarCamera> cameras;

    int32_t finesIssuedCount = 0;
    int32_t totalFinesEur = 0;
    int32_t speedingFines = 0;
    int32_t redLightFines = 0;
    int32_t headlightFines = 0;
    int32_t collisionFines = 0;
    int32_t shutterPulseCount = 0;

    float activeFlashTimerSec = 0.0f;
    float bannerTimerSec = 0.0f;
    char activeBannerText[96]{};

    void initFromWorld(const ContinentalTerrainWorld& world);

    // Evaluates player driving legality; returns EUR fine charged this tick (0 if compliant or disabled)
    int32_t step(double dtSec,
                 double playerX, double playerY, double playerZ,
                 double playerFwdX, double playerFwdZ,
                 double playerSpeedMps,
                 bool playerInVehicle,
                 bool isPlaneOrShip,
                 bool playerHeadlightsOn,
                 bool nightOrFogRequiresLights,
                 const IntersectionController& intersections,
                 int64_t* ioCareerBalanceEur = nullptr);

    // Estimates collision fault cleanly: fines only if player is driving & at-fault (not stationary victim)
    int32_t evaluateCollisionFault(double playerVelX, double playerVelZ,
                                   double playerX, double playerZ,
                                   double aiX, double aiZ,
                                   double aiVelX, double aiVelZ,
                                   int64_t* ioCareerBalanceEur = nullptr);

private:
    double redLightCooldownSec_ = 0.0;
    double headlightCooldownSec_ = 0.0;
    double collisionCooldownSec_ = 0.0;
    int32_t lastRedJuncId_ = -1;

    int32_t issueFine(TrafficOffenseKind kind, int32_t amountEur, const char* msg,
                      int64_t* ioCareerBalanceEur);
};

} // namespace gwts
