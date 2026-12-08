#pragma once

#include "gwts_moving_platform.hpp"
#include "gwts_train_dynamics.hpp"
#include "gwts_world.hpp"
#include <cstdint>
#include <string>
#include <vector>

namespace gwts {

enum class RailBlockSignal : uint8_t {
    CLEAR = 0,
    CAUTION = 1,
    OCCUPIED = 2
};

enum class ScheduledConsistKind : uint8_t {
    EXPRESS_PASSENGER = 0, // 4 coaches
    HEAVY_INTERMODAL = 1,  // 10 flatcars
    TANKER_FREIGHT = 2     // 8 tankers
};

struct ScheduledTrainConsist {
    int32_t trainId = 0;
    ScheduledConsistKind kind = ScheduledConsistKind::HEAVY_INTERMODAL;
    int32_t carCount = 8;
    double headArcSM = 0.0;
    double totalConsistLenM = 140.0;
    double speedMps = 0.0;
    double targetSpeedMps = 22.0;
    double dwellTimerSec = 0.0;
    int32_t nextStationIdx = 0;
    RailBlockSignal signalAhead = RailBlockSignal::CLEAR;
    bool emergencyBrakePlayerOnTrack = false;
    double distanceToPlayerM = 1e9;
    std::vector<RailCarState> cars;
};

class RailSchedulerSystem {
public:
    static constexpr double kBlockLengthM = 800.0;
    static constexpr double kStationDwellSec = 45.0; // Scheduled station dwell
    static constexpr double kDistantLod2RadiusM = 650.0;

    RailTrackChain mainlineChain;
    std::vector<double> stationArcPositionsM;
    std::vector<RailBlockSignal> blockStates;
    std::vector<ScheduledTrainConsist> trains;
    std::vector<double> crossingArcPositionsM;
    std::vector<double> crossingEtaSec;

    int32_t emergencyHornCount = 0;
    int32_t stationStopsCompleted = 0;
    int32_t blockCollisionViolations = 0;

    void initFromWorld(const ContinentalTerrainWorld& world);

    void step(double dtSec,
              const ContinentalTerrainWorld& world,
              double playerX, double playerY, double playerZ,
              bool playerOnRailHazard);

    void appendBumperColliders(std::vector<MovingVehicleBumper>& outBumpers) const;

    const char* consistLabel(ScheduledConsistKind k) const;
};

} // namespace gwts
