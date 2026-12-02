#include "gwts_train_dynamics.hpp"
#include "gwts_physics_rb.hpp"
#include <algorithm>
#include <cmath>

namespace gwts {

void RailTrackChain::buildMainlineChain(const RailNetwork& rail, bool takeBranchTurnout) {
    segmentIndices.clear();
    cumArcStartM.clear();
    totalLengthM = 0.0;
    turnoutBranchSelected = takeBranchTurnout;
    switchCountTraversed = 0;

    if (rail.segments.empty()) return;

    std::vector<uint8_t> visited(rail.segments.size(), 0);
    // Start near West Seaport freight yard railhead (smallest x0)
    int32_t cur = 0;
    double bestX = rail.segments[0].x0;
    for (size_t i = 1; i < rail.segments.size(); ++i) {
        if (rail.segments[i].x0 < bestX) {
            bestX = rail.segments[i].x0;
            cur = static_cast<int32_t>(i);
        }
    }

    while (cur >= 0 && segmentIndices.size() < rail.segments.size()) {
        visited[cur] = 1;
        segmentIndices.push_back(cur);
        cumArcStartM.push_back(totalLengthM);
        totalLengthM += rail.segments[cur].lengthM;

        const auto& sCur = rail.segments[cur];
        int32_t candBest = -1;
        int32_t candBranch = -1;
        double bestDot = -1.0;
        double secondDot = -1.0;

        for (size_t i = 0; i < rail.segments.size(); ++i) {
            if (visited[i]) continue;
            const auto& sNext = rail.segments[i];
            const double d = std::hypot(sNext.x0 - sCur.x1, sNext.z0 - sCur.z1);
            if (d <= 2.5) {
                const double dot = sCur.dirX * sNext.dirX + sCur.dirZ * sNext.dirZ;
                if (dot > 0.2) {
                    if (dot > bestDot) {
                        candBranch = candBest;
                        secondDot = bestDot;
                        candBest = static_cast<int32_t>(i);
                        bestDot = dot;
                    } else if (dot > secondDot) {
                        candBranch = static_cast<int32_t>(i);
                        secondDot = dot;
                    }
                }
            }
        }
        if (candBranch >= 0) {
            switchCountTraversed++;
            cur = takeBranchTurnout ? candBranch : candBest;
        } else {
            cur = candBest;
        }
    }
}

bool RailTrackChain::samplePoseAtArc(const RailNetwork& rail, double arcS, RailBogiePose& outPose) const {
    if (segmentIndices.empty() || totalLengthM <= 1e-4) return false;
    const double sClamped = std::clamp(arcS, 0.0, totalLengthM);

    // Binary search on cumArcStartM
    auto it = std::upper_bound(cumArcStartM.begin(), cumArcStartM.end(), sClamped);
    size_t idx = (it == cumArcStartM.begin()) ? 0 : static_cast<size_t>(std::distance(cumArcStartM.begin(), it) - 1);
    if (idx >= segmentIndices.size()) idx = segmentIndices.size() - 1;

    const auto& seg = rail.segments[segmentIndices[idx]];
    const double localS = std::clamp(sClamped - cumArcStartM[idx], 0.0, seg.lengthM);
    const double t = (seg.lengthM > 1e-6) ? (localS / seg.lengthM) : 0.0;

    outPose.x = seg.x0 + (seg.x1 - seg.x0) * t;
    outPose.y = seg.y0 + (seg.y1 - seg.y0) * t + RailNetwork::kBallastHeightM + RailNetwork::kRailCrownOffsetM;
    outPose.z = seg.z0 + (seg.z1 - seg.z0) * t;
    outPose.yawRad = std::atan2(-seg.dirZ, seg.dirX);
    outPose.gradeSlope = (seg.y1 - seg.y0) / std::max(0.01, seg.lengthM);

    // Verify zero gap against continuous RailNetwork track crown height
    RailSample rs;
    if (rail.sampleRailAt(outPose.x, outPose.z, rs)) {
        outPose.bogieToRailGapM = std::abs(outPose.y - rs.railheadY);
        outPose.y = rs.railheadY;
    } else {
        outPose.bogieToRailGapM = 0.0;
    }
    return true;
}

void TrainDynamicsSystem::configureFreightConsist(const RailNetwork& rail, int carCount, double startArcM) {
    chain.buildMainlineChain(rail, false);
    cars.clear();
    const int n = std::clamp(carCount, 1, 16);
    for (int i = 0; i < n; ++i) {
        RailCarState c;
        c.carLengthM = (i == 0) ? 19.2 : 16.4;
        c.bogieHalfSpanM = (i == 0) ? 6.5 : 5.4;
        c.massKg = (i == 0) ? 88000.0 : 54000.0; // Vectron loco (88t) + 54t loaded wagons
        c.airBrakeBar = 5.0;
        cars.push_back(c);
    }
    headArcSM = std::clamp(startArcM, 60.0, std::max(60.0, chain.totalLengthM - 10.0));
    speedMps = 0.0;
    throttleNotch = 0;
    dynamicBrake01 = 0.0;
    pneumaticBrakeCmd01 = 0.0;
    trainLineFrontBar = 5.0;
    maxBogieGapM = 0.0;
    step(rail, cars.empty() ? 0.0 : cars[0].centerX, cars.empty() ? 0.0 : cars[0].centerZ, 0.001);
}

void TrainDynamicsSystem::step(const RailNetwork& rail, double camX, double camZ, double dtSec) {
    if (cars.empty() || chain.segmentIndices.empty() || dtSec <= 1e-6) return;

    double totalMassKg = 0.0;
    double weightedSlope = 0.0;
    for (const auto& c : cars) {
        totalMassKg += c.massKg;
        weightedSlope += c.massKg * 0.5 * (c.frontBogie.gradeSlope + c.rearBogie.gradeSlope);
    }
    const double avgSlope = (totalMassKg > 1.0) ? (weightedSlope / totalMassKg) : 0.0;
    const double sinTheta = avgSlope / std::sqrt(1.0 + avgSlope * avgSlope);

    // Diesel-electric traction (Notch 0..8, 300 kN starting tractive effort / 6.4 MW power cap)
    const double notchFrac = static_cast<double>(std::clamp(throttleNotch, 0, 8)) / 8.0;
    const double speedAbs = std::max(0.5, std::abs(speedMps));
    const double tractiveForceN = (notchFrac > 0.0)
        ? std::min(320000.0 * notchFrac, (6400000.0 * notchFrac) / speedAbs)
        : 0.0;

    // Pneumatic train-line propagation delay (~240 m/s wave speed down train)
    const double targetLineBar = 5.0 - std::clamp(pneumaticBrakeCmd01, 0.0, 1.0) * 1.6;
    trainLineFrontBar += (targetLineBar - trainLineFrontBar) * std::min(1.0, dtSec * 3.5);

    double totalPneumaticBrakeN = 0.0;
    for (size_t i = 0; i < cars.size(); ++i) {
        const double delayRate = 3.2 / (1.0 + static_cast<double>(i) * 0.25);
        cars[i].airBrakeBar += (trainLineFrontBar - cars[i].airBrakeBar) * std::min(1.0, dtSec * delayRate);
        const double brakeLevel01 = std::clamp((5.0 - cars[i].airBrakeBar) / 1.6, 0.0, 1.0);
        totalPneumaticBrakeN += brakeLevel01 * cars[i].massKg * 1.15;
    }

    const double dynBrakeN = std::clamp(dynamicBrake01, 0.0, 1.0) * 180000.0 * std::clamp(speedAbs / 5.0, 0.0, 1.0);
    const double rollingDragN = totalMassKg * (0.012 + 0.00018 * speedAbs);
    const double gradeForceN = -totalMassKg * RigidBodyWorld::kGravityMps2 * sinTheta;

    const double brakeDir = (speedMps > 0.05) ? -1.0 : ((speedMps < -0.05) ? 1.0 : 0.0);
    const double netForceN = tractiveForceN + gradeForceN + brakeDir * (totalPneumaticBrakeN + dynBrakeN + rollingDragN);

    const double prevSpd = speedMps;
    speedMps += (netForceN / std::max(1000.0, totalMassKg)) * dtSec;
    if (throttleNotch == 0 && (totalPneumaticBrakeN + dynBrakeN) > std::abs(gradeForceN) &&
        ((prevSpd > 0.0 && speedMps <= 0.0) || std::abs(speedMps) < 0.03)) {
        speedMps = 0.0;
    }
    speedMps = std::clamp(speedMps, 0.0, 38.0); // Freight limit ~136 km/h

    headArcSM = std::clamp(headArcSM + speedMps * dtSec, 20.0, std::max(20.0, chain.totalLengthM - 5.0));

    // Distant LOD check: track 1D arc-length scalar when >800 m from camera, solve full 3D bogies inside 800 m (or first update)
    RailBogiePose headProbe{};
    chain.samplePoseAtArc(rail, headArcSM, headProbe);
    const double distToCam = std::hypot(headProbe.x - camX, headProbe.z - camZ);
    bogiesInstantiated = (distToCam <= kDistantScalarRadiusM);

    double curArc = headArcSM;
    maxBogieGapM = 0.0;
    for (size_t i = 0; i < cars.size(); ++i) {
        auto& c = cars[i];
        const double frontS = curArc - (c.carLengthM * 0.5 - c.bogieHalfSpanM);
        const double rearS  = curArc - (c.carLengthM * 0.5 + c.bogieHalfSpanM);
        chain.samplePoseAtArc(rail, std::max(0.0, frontS), c.frontBogie);
        chain.samplePoseAtArc(rail, std::max(0.0, rearS),  c.rearBogie);
        maxBogieGapM = std::max(maxBogieGapM, std::max(c.frontBogie.bogieToRailGapM, c.rearBogie.bogieToRailGapM));

        c.centerX = 0.5 * (c.frontBogie.x + c.rearBogie.x);
        c.centerY = 0.5 * (c.frontBogie.y + c.rearBogie.y);
        c.centerZ = 0.5 * (c.frontBogie.z + c.rearBogie.z);
        const double dx = c.frontBogie.x - c.rearBogie.x;
        const double dy = c.frontBogie.y - c.rearBogie.y;
        const double dz = c.frontBogie.z - c.rearBogie.z;
        const double horiz = std::max(0.01, std::hypot(dx, dz));
        c.yawRad = std::atan2(-dz, dx);
        c.pitchRad = std::atan2(dy, horiz);

        curArc -= (c.carLengthM + 0.85);
    }
}

} // namespace gwts
