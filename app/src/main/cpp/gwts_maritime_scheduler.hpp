#pragma once

#include "gwts_moving_platform.hpp"
#include "gwts_world.hpp"
#include <array>
#include <cstdint>
#include <vector>

namespace gwts {

enum class MaritimeVesselKind : uint8_t {
    RORO_FERRY = 0,
    CONTAINER_SHIP = 1,
    RIVER_BARGE = 2
};

enum class FerryBerthPhase : uint8_t {
    CRUISING = 0,
    APPROACHING = 1,
    BERTHING_ALIGN = 2,
    DOCKED_RAMP_DOWN = 3, // 20s real-time stern ramp window
    RAMP_RAISING = 4,
    DEPARTING = 5
};

struct MaritimeVesselState {
    int32_t vesselId = 0;
    MaritimeVesselKind kind = MaritimeVesselKind::RORO_FERRY;
    FerryBerthPhase phase = FerryBerthPhase::CRUISING;

    std::vector<std::array<double, 2>> waypoints;
    int32_t nextWpIdx = 1;
    bool reverseLeg = false;

    double posX = -6250.0;
    double posY = 0.0;
    double posZ = 0.0;
    double yawRad = 0.0;
    double speedMps = 0.0;
    double cruiseSpeedMps = 11.5;

    float lengthM = 64.0f;
    float halfWidthM = 9.0f;
    float deckHeightY = 2.55f;
    float sternRampOpen01 = 0.0f; // 1.0 = lowered onto Seaport ramp
    double dwellTimerSec = 0.0;
    float wakeEmitPhase = 0.0f;
    bool navLightsOn = false;
};

class MaritimeSchedulerSystem {
public:
    static constexpr double kFerryDwellWindowSec = 20.0; // 20s real-time ramp dwell
    static constexpr double kSeaportBerthX = -6256.0;    // Stern aligns flush with HubSeaport::kRampMinX (-6225)
    static constexpr double kSeaportBerthZ = -10.0;

    std::vector<MaritimeVesselState> vessels;
    int32_t departureHornCount = 0;
    int32_t completedSailingsCount = 0;

    void initFromWorld();

    void step(double dtSec, double simTimeSec, bool nightOrFogLights);

    double nextFerryEtaSec() const;
    bool isAnyFerryRampLowered(int32_t* outVesselId = nullptr) const;
    void buildWalkableFerryDecks(std::vector<WalkablePlatform>& outPlatforms) const;
};

} // namespace gwts
