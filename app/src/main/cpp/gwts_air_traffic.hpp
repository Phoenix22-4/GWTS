#pragma once

#include "gwts_world.hpp"
#include <array>
#include <cstdint>
#include <vector>

namespace gwts {

enum class AiFlightClass : uint8_t {
    AIRLINER_NARROWBODY = 0, // A320-class
    CARGO_TURBOPROP = 1
};

enum class AiFlightPhase : uint8_t {
    CRUISE_HIGH = 0,    // 3,200 m continental airway with contrails
    PATTERN_APPROACH = 1,
    ILS_GLIDESLOPE = 2, // 3-deg glideslope to Runway 09 (-3500..-1300, Z=-3600)
    FLARE_TOUCHDOWN = 3,
    ROLLOUT = 4,
    TAXI_TO_APRON = 5,
    GATE_HOLD = 6,
    TAXI_TO_RUNWAY = 7,
    TAKEOFF_ROLL = 8,
    INITIAL_CLIMB = 9,
    GO_AROUND = 10
};

struct ContrailSegmentPoint {
    double x = 0.0;
    double y = 3200.0;
    double z = 0.0;
    float ageSec = 0.0f;
};

struct AiAircraftState {
    int32_t flightId = 0;
    AiFlightClass flightClass = AiFlightClass::AIRLINER_NARROWBODY;
    AiFlightPhase phase = AiFlightPhase::CRUISE_HIGH;
    bool isPatternFlight = false;

    double posX = 0.0;
    double posY = 3200.0;
    double posZ = 0.0;
    double yawRad = 0.0;
    double pitchRad = 0.0;
    double rollRad = 0.0;
    double speedMps = 215.0;

    float gearExtended01 = 0.0f; // Dynamically extends < 400 m AGL
    float beaconStrobePhase = 0.0f;
    double patternPhaseSec = 0.0;
    double gateHoldTimerSec = 0.0;
    double cruiseHeadingRad = 0.0;

    static constexpr int32_t kMaxContrailPts = 18;
    std::vector<ContrailSegmentPoint> contrailPts;
    double contrailEmitAccumSec = 0.0;
};

class AirTrafficSystem {
public:
    static constexpr double kCruiseAltM = 3200.0;
    static constexpr double kGearExtendAglM = 400.0;

    std::vector<AiAircraftState> flights;
    int32_t runwayOccupiedByFlightId = -1;
    int32_t landingsCompleted = 0;
    int32_t takeoffsCompleted = 0;
    int32_t simultaneousRunwayConflicts = 0;
    int32_t goAroundCount = 0;

    bool atcProximityWarning = false;
    char atcWarningText[96]{};

    void initFromWorld();

    void step(double dtSec,
              double simTimeSec,
              bool playerIsFlying,
              double playerX, double playerY, double playerZ);
};

} // namespace gwts
