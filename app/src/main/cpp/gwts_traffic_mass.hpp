#pragma once

#include "gwts_door_animator.hpp"
#include "gwts_world.hpp"
#include <array>
#include <cstdint>
#include <vector>

namespace gwts {

enum class TrafficArchetype : uint8_t {
    SEDAN_VAN = 0, // 50%
    TRUCK = 1,     // 25%
    BUS = 2,       // 10%
    MOTO = 3,      // 10%
    SERVICE = 4    // 5%
};

enum class TrafficLodTier : uint8_t {
    RING0_PHYSICS = 0, // <90m, max 18 active
    RING1_BICYCLE = 1, // 90..350m
    RING2_SPLINE  = 2  // >350m
};

struct TrafficSegLink {
    int32_t nextForwardSeg = -1;
    bool nextForwardSameDir = true;
    int32_t nextBackwardSeg = -1;
    bool nextBackwardSameDir = true;
};

struct TrafficMassSoA {
    static constexpr int32_t kMaxVehicles = 320;
    static constexpr int32_t kDefaultVehicles = 250;
    static constexpr int32_t kMaxRing0Physics = 18;
    static constexpr double kRing0RadiusM = 90.0;
    static constexpr double kRing1RadiusM = 350.0;

    int32_t count = 0;

    // Flat Structure-of-Arrays for cache-coherent Mass simulation
    std::vector<int32_t> vehicleId;
    std::vector<TrafficArchetype> archetype;
    std::vector<TrafficLodTier> lodTier;
    std::vector<uint8_t> colorVariant;

    std::vector<int32_t> segmentIdx;
    std::vector<double> segArcM;
    std::vector<int8_t> segDirSign;     // +1 along segment dir, -1 opposite
    std::vector<float> baseLaneOffsetM; // positive = right-hand EU outer lane
    std::vector<float> laneOffsetM;
    std::vector<float> targetLaneOffsetM;
    std::vector<float> laneChangeTimerSec;
    std::vector<float> laneChangeDurationSec;
    std::vector<float> startLaneOffsetM;

    std::vector<double> posX;
    std::vector<double> posY;
    std::vector<double> posZ;
    std::vector<double> velX;
    std::vector<double> velZ;
    std::vector<double> yawRad;
    std::vector<float> pitchRad;
    std::vector<float> rollRad;
    std::vector<float> steerAngleRad;

    std::vector<float> speedMps;
    std::vector<float> desiredSpeedMps;
    std::vector<float> idmAccelMps2;
    std::vector<float> maxAccelMps2;
    std::vector<float> maxDecelMps2;
    std::vector<float> lengthM;
    std::vector<float> halfWidthM;
    std::vector<float> heightM;
    std::vector<float> wheelRadiusM;
    std::vector<float> wheelSpinRad;

    // 4-corner suspension deflections for Ring0 vehicles (<90m)
    std::vector<std::array<float, 4>> suspCompM;

    // Lighting, Signals, Overtake & Watchdog Telemetry
    std::vector<uint8_t> braking;
    std::vector<uint8_t> leftSignal;
    std::vector<uint8_t> rightSignal;
    std::vector<uint8_t> hazardBlinkers;
    std::vector<uint8_t> headlightsOn;
    std::vector<uint8_t> crashed;

    std::vector<float> slowBlockedSec;
    std::vector<float> signalPreWaitSec;
    std::vector<float> stuckNonRedSec;
    std::vector<float> offCameraSec;
    std::vector<float> priorityYieldTimerSec;
    std::vector<float> priorityBoostTimerSec;

    // Segment connectivity graph & O(1) Ring2 occupancy buckets
    std::vector<TrafficSegLink> segLinks;
    std::vector<std::vector<int32_t>> segOccupants;

    int32_t ring0ActiveCount = 0;
    int32_t ring1ActiveCount = 0;
    int32_t ring2ActiveCount = 0;

    void init(const ContinentalTerrainWorld& world, int32_t desiredCount = kDefaultVehicles);

    void stepKinematicsAndLod(double dtSec,
                              const ContinentalTerrainWorld& world,
                              double camX, double camZ,
                              double camFwdX, double camFwdZ,
                              float densityScale,
                              float weatherSpeedScale,
                              bool autoHeadlights);

    void rebuildSegmentOccupancy();
    FleetVehicleClass toFleetClass(int32_t idx) const;
    void markCrashed(int32_t idx);
    void recycleVehicleToClearSegment(int32_t idx, const ContinentalTerrainWorld& world,
                                      double avoidX, double avoidZ);

    double currentSpeedLimitMps(int32_t idx, const RoadNetwork& net) const;
    int32_t nextConnectedSegment(int32_t segIdx, int8_t dirSign, int8_t& outNewDirSign) const;
    float outerRightLaneOffset(const RoadPolySegment& seg) const;
    float passingLeftLaneOffset(const RoadPolySegment& seg) const;

private:
    uint32_t rng_ = 0x8421A9C3u;
    std::vector<int32_t> eligibleSegs_;
    std::vector<std::pair<double, int32_t>> ringSortScratch_;

    float nextRand01();
    void buildSegmentGraph(const RoadNetwork& net);
    void spawnVehicleAtSeg(int32_t idx, int32_t segIdx, int8_t dirSign,
                           TrafficArchetype arch, double arcFrac, const RoadNetwork& net);
};

} // namespace gwts
