#pragma once

#include "gwts_world.hpp"
#include <cstdint>
#include <vector>

namespace gwts {

struct RailBogiePose {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
    double yawRad = 0.0;
    double gradeSlope = 0.0;
    double bogieToRailGapM = 0.0;
};

struct RailCarState {
    double carLengthM = 18.0;
    double bogieHalfSpanM = 6.2;
    double massKg = 52000.0;
    double airBrakeBar = 5.0;
    RailBogiePose frontBogie{};
    RailBogiePose rearBogie{};
    double centerX = 0.0;
    double centerY = 0.0;
    double centerZ = 0.0;
    double yawRad = 0.0;
    double pitchRad = 0.0;
};

struct RailTrackChain {
    std::vector<int32_t> segmentIndices;
    std::vector<double> cumArcStartM;
    double totalLengthM = 0.0;
    bool turnoutBranchSelected = false;
    int32_t switchCountTraversed = 0;

    void buildMainlineChain(const RailNetwork& rail, bool takeBranchTurnout = false);
    bool samplePoseAtArc(const RailNetwork& rail, double arcS, RailBogiePose& outPose) const;
};

class TrainDynamicsSystem {
public:
    static constexpr double kDistantScalarRadiusM = 800.0;

    std::vector<RailCarState> cars;
    RailTrackChain chain;
    double headArcSM = 120.0;
    double speedMps = 0.0;
    int32_t throttleNotch = 0;      // 0..8
    double dynamicBrake01 = 0.0;    // 0..1
    double pneumaticBrakeCmd01 = 0.0; // 0..1 (propagates down cars)
    double trainLineFrontBar = 5.0;
    bool bogiesInstantiated = true;
    double maxBogieGapM = 0.0;

    void configureFreightConsist(const RailNetwork& rail, int carCount = 8, double startArcM = 80.0);

    // Advances coupled train strictly along RailNetwork spline arc-length `s` using Notch 0-8 tractive effort,
    // rolling resistance, grade gravity `m*g*sin(theta)`, dynamic + delayed pneumatic braking, and turnout switching.
    void step(const RailNetwork& rail, double camX, double camZ, double dtSec);
};

} // namespace gwts
