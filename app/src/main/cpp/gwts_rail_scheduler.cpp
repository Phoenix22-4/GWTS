#include "gwts_rail_scheduler.hpp"
#include <algorithm>
#include <cmath>

namespace gwts {

const char* RailSchedulerSystem::consistLabel(ScheduledConsistKind k) const {
    switch (k) {
        case ScheduledConsistKind::EXPRESS_PASSENGER: return "EURO EXPRESS (4C)";
        case ScheduledConsistKind::HEAVY_INTERMODAL:  return "INTERMODAL (10F)";
        case ScheduledConsistKind::TANKER_FREIGHT:    return "TANKER FREIGHT (8T)";
    }
    return "FREIGHT";
}

void RailSchedulerSystem::initFromWorld(const ContinentalTerrainWorld& world) {
    trains.clear();
    stationArcPositionsM.clear();
    blockStates.clear();
    crossingArcPositionsM.clear();
    crossingEtaSec.assign(world.railNetwork.levelCrossings.size(), 999.0);
    emergencyHornCount = 0;
    stationStopsCompleted = 0;
    blockCollisionViolations = 0;

    mainlineChain.buildMainlineChain(world.railNetwork, false);
    const double totalLen = std::max(1000.0, mainlineChain.totalLengthM);

    const int32_t numBlocks = std::max(8, static_cast<int32_t>(std::ceil(totalLen / kBlockLengthM)));
    blockStates.assign(numBlocks, RailBlockSignal::CLEAR);

    // 4 major European continental station platforms spaced evenly along mainline loop
    for (int s = 0; s < 4; ++s) {
        stationArcPositionsM.push_back((totalLen * (0.12 + 0.24 * s)));
    }

    // Precompute arc-length position along mainlineChain for every railway level crossing
    crossingArcPositionsM.assign(world.railNetwork.levelCrossings.size(), -1.0);
    for (size_t ci = 0; ci < world.railNetwork.levelCrossings.size(); ++ci) {
        const auto& lc = world.railNetwork.levelCrossings[ci];
        double bestDist = 1e9;
        double bestArc = -1.0;
        for (double a = 0.0; a < totalLen; a += 18.0) {
            RailBogiePose p{};
            if (mainlineChain.samplePoseAtArc(world.railNetwork, a, p)) {
                const double d = std::hypot(p.x - lc.x, p.z - lc.z);
                if (d < bestDist) {
                    bestDist = d;
                    bestArc = a;
                }
            }
        }
        crossingArcPositionsM[ci] = bestArc;
    }

    // Spawn 8 scheduled continental trains separated cleanly along the 800m block grid
    static constexpr int32_t kTrainCount = 8;
    for (int32_t ti = 0; ti < kTrainCount; ++ti) {
        ScheduledTrainConsist tc{};
        tc.trainId = ti + 1;
        if (ti % 3 == 0) {
            tc.kind = ScheduledConsistKind::EXPRESS_PASSENGER;
            tc.carCount = 5; // 1 loco + 4 coaches
            tc.targetSpeedMps = 31.0; // ~112 km/h
        } else if (ti % 3 == 1) {
            tc.kind = ScheduledConsistKind::HEAVY_INTERMODAL;
            tc.carCount = 11; // 1 loco + 10 flatcars
            tc.targetSpeedMps = 22.5; // ~81 km/h
        } else {
            tc.kind = ScheduledConsistKind::TANKER_FREIGHT;
            tc.carCount = 9; // 1 loco + 8 tankers
            tc.targetSpeedMps = 21.0; // ~76 km/h
        }
        tc.headArcSM = std::fmod(static_cast<double>(ti) * (totalLen / kTrainCount) + 180.0, totalLen);
        tc.speedMps = tc.targetSpeedMps * 0.72;
        tc.cars.resize(tc.carCount);
        double carSpan = 18.4;
        tc.totalConsistLenM = tc.carCount * carSpan;
        for (int ci = 0; ci < tc.carCount; ++ci) {
            tc.cars[ci].carLengthM = (ci == 0) ? 19.2 : 17.6;
            tc.cars[ci].bogieHalfSpanM = (ci == 0) ? 6.4 : 5.8;
            tc.cars[ci].massKg = (ci == 0) ? 118000.0 : 54000.0;
        }
        for (size_t si = 0; si < stationArcPositionsM.size(); ++si) {
            if (stationArcPositionsM[si] > tc.headArcSM) {
                tc.nextStationIdx = static_cast<int32_t>(si);
                break;
            }
        }
        // Populate initial poses
        for (int ci = 0; ci < tc.carCount; ++ci) {
            const double carCenterArc = tc.headArcSM - ci * carSpan;
            RailBogiePose frontB{}, rearB{};
            mainlineChain.samplePoseAtArc(world.railNetwork, carCenterArc + tc.cars[ci].bogieHalfSpanM, frontB);
            mainlineChain.samplePoseAtArc(world.railNetwork, carCenterArc - tc.cars[ci].bogieHalfSpanM, rearB);
            auto& car = tc.cars[ci];
            car.frontBogie = frontB;
            car.rearBogie = rearB;
            car.centerX = 0.5 * (frontB.x + rearB.x);
            car.centerY = 0.5 * (frontB.y + rearB.y) + 0.42;
            car.centerZ = 0.5 * (frontB.z + rearB.z);
            const double dx = frontB.x - rearB.x;
            const double dz = frontB.z - rearB.z;
            car.yawRad = std::atan2(-dz, dx);
            car.pitchRad = std::atan2(frontB.y - rearB.y, std::max(1.0, std::hypot(dx, dz)));
        }
        trains.push_back(std::move(tc));
    }
}

void RailSchedulerSystem::step(double dtSec,
                                 const ContinentalTerrainWorld& world,
                                 double playerX, double playerY, double playerZ,
                                 bool playerOnRailHazard) {
    if (trains.empty() || mainlineChain.totalLengthM <= 1.0) return;
    const double dt = std::clamp(dtSec, 0.001, 0.15);
    const double totalLen = mainlineChain.totalLengthM;
    const int32_t nBlocks = static_cast<int32_t>(blockStates.size());

    // 1. Mark all 800m signaling blocks OCCUPIED / CAUTION / CLEAR
    std::fill(blockStates.begin(), blockStates.end(), RailBlockSignal::CLEAR);
    for (const auto& t : trains) {
        const int32_t headBlk = static_cast<int32_t>(std::floor(t.headArcSM / kBlockLengthM)) % nBlocks;
        const double tailArc = std::fmod(t.headArcSM - t.totalConsistLenM + totalLen * 2.0, totalLen);
        const int32_t tailBlk = static_cast<int32_t>(std::floor(tailArc / kBlockLengthM)) % nBlocks;

        blockStates[headBlk] = RailBlockSignal::OCCUPIED;
        blockStates[tailBlk] = RailBlockSignal::OCCUPIED;
        const int32_t prevBlk = (tailBlk - 1 + nBlocks) % nBlocks;
        if (blockStates[prevBlk] == RailBlockSignal::CLEAR) {
            blockStates[prevBlk] = RailBlockSignal::CAUTION;
        }
    }

    std::fill(crossingEtaSec.begin(), crossingEtaSec.end(), 999.0);

    // 2. Step each scheduled consist with block signal braking, 45s station dwell, & player obstacle check
    for (size_t ti = 0; ti < trains.size(); ++ti) {
        auto& tc = trains[ti];
        const int32_t curBlk = static_cast<int32_t>(std::floor(tc.headArcSM / kBlockLengthM)) % nBlocks;
        const int32_t nextBlk = (curBlk + 1) % nBlocks;
        const double distToNextBlock = ((curBlk + 1) * kBlockLengthM) - tc.headArcSM;

        // Check if another train currently occupies the block directly ahead
        bool nextBlockOccupiedByOther = false;
        for (size_t oj = 0; oj < trains.size(); ++oj) {
            if (oj == ti) continue;
            const int32_t oHead = static_cast<int32_t>(std::floor(trains[oj].headArcSM / kBlockLengthM)) % nBlocks;
            const double oTailArc = std::fmod(trains[oj].headArcSM - trains[oj].totalConsistLenM + totalLen * 2.0, totalLen);
            const int32_t oTail = static_cast<int32_t>(std::floor(oTailArc / kBlockLengthM)) % nBlocks;
            if (oHead == nextBlk || oTail == nextBlk) {
                nextBlockOccupiedByOther = true;
                break;
            }
        }
        tc.signalAhead = nextBlockOccupiedByOther ? RailBlockSignal::OCCUPIED : blockStates[(nextBlk + 1) % nBlocks];

        double limitSpd = tc.targetSpeedMps;
        if (tc.signalAhead == RailBlockSignal::OCCUPIED && distToNextBlock < 420.0) {
            limitSpd = (distToNextBlock < 120.0) ? 0.0 : std::min(limitSpd, 7.0);
        } else if (tc.signalAhead == RailBlockSignal::CAUTION) {
            limitSpd = std::min(limitSpd, 13.0);
        }

        // Handle scheduled 45s station dwell timer & station approach braking curve
        if (tc.dwellTimerSec > 0.0) {
            tc.dwellTimerSec = std::max(0.0, tc.dwellTimerSec - dt);
            tc.speedMps = 0.0;
        } else {
            if (!stationArcPositionsM.empty()) {
                const double stArc = stationArcPositionsM[tc.nextStationIdx % stationArcPositionsM.size()];
                double distToSt = stArc - tc.headArcSM;
                if (distToSt < -20.0) distToSt += totalLen;
                if (distToSt < 4.5 && distToSt > -10.0 && tc.speedMps < 2.2) {
                    tc.dwellTimerSec = kStationDwellSec;
                    tc.speedMps = 0.0;
                    tc.nextStationIdx = (tc.nextStationIdx + 1) % static_cast<int32_t>(stationArcPositionsM.size());
                    stationStopsCompleted++;
                } else if (distToSt > 0.0 && distToSt < 360.0) {
                    const double brkSpd = std::sqrt(2.0 * 0.65 * distToSt);
                    limitSpd = std::min(limitSpd, brkSpd);
                }
            }

            // Check player parked illegally on railway track ahead of train
            tc.emergencyBrakePlayerOnTrack = false;
            if (!tc.cars.empty()) {
                const auto& loco = tc.cars[0];
                const double dxP = playerX - loco.centerX;
                const double dzP = playerZ - loco.centerZ;
                const double dP = std::hypot(dxP, dzP);
                tc.distanceToPlayerM = dP;
                if (playerOnRailHazard && dP < 210.0 && std::abs(playerY - loco.centerY) < 4.5) {
                    const double lFwdX = std::cos(loco.yawRad);
                    const double lFwdZ = -std::sin(loco.yawRad);
                    const double along = dxP * lFwdX + dzP * lFwdZ;
                    const double lat = std::abs(-dxP * lFwdZ + dzP * lFwdX);
                    if (along > 0.0 && along < 190.0 && lat < 4.2) {
                        tc.emergencyBrakePlayerOnTrack = true;
                        limitSpd = 0.0;
                        emergencyHornCount++;
                    }
                }
            }

            // Apply traction / braking integration
            if (tc.emergencyBrakePlayerOnTrack) {
                tc.speedMps = std::max(0.0, tc.speedMps - 2.4 * dt);
            } else if (tc.speedMps < limitSpd) {
                tc.speedMps = std::min(limitSpd, tc.speedMps + 0.55 * dt);
            } else if (tc.speedMps > limitSpd) {
                tc.speedMps = std::max(limitSpd, tc.speedMps - 1.15 * dt);
            }

            tc.headArcSM = std::fmod(tc.headArcSM + tc.speedMps * dt, totalLen);
        }

        // Update car poses along mainlineChain (LOD2 distant trains keep head/tail cheap or update cars cleanly)
        const double carSpan = 18.4;
        for (int ci = 0; ci < tc.carCount; ++ci) {
            const double carArc = tc.headArcSM - ci * carSpan;
            RailBogiePose fB{}, rB{};
            mainlineChain.samplePoseAtArc(world.railNetwork, carArc + tc.cars[ci].bogieHalfSpanM, fB);
            mainlineChain.samplePoseAtArc(world.railNetwork, carArc - tc.cars[ci].bogieHalfSpanM, rB);
            auto& car = tc.cars[ci];
            car.frontBogie = fB;
            car.rearBogie = rB;
            car.centerX = 0.5 * (fB.x + rB.x);
            car.centerY = 0.5 * (fB.y + rB.y) + 0.42;
            car.centerZ = 0.5 * (fB.z + rB.z);
            const double dx = fB.x - rB.x;
            const double dz = fB.z - rB.z;
            car.yawRad = std::atan2(-dz, dx);
            car.pitchRad = std::atan2(fB.y - rB.y, std::max(1.0, std::hypot(dx, dz)));
        }

        // Broadcast ETA to every level crossing for IntersectionController gate closing (14s lead, keep shut until rear clears)
        const double spdEff = std::max(8.0, tc.speedMps);
        for (size_t ci = 0; ci < crossingArcPositionsM.size(); ++ci) {
            const double cArc = crossingArcPositionsM[ci];
            if (cArc < 0.0) continue;
            double aheadDist = cArc - tc.headArcSM;
            if (aheadDist < -tc.totalConsistLenM - 35.0) aheadDist += totalLen;
            if (aheadDist >= -(tc.totalConsistLenM + 26.0) && aheadDist <= 28.0) {
                // Train currently occupying or clearing crossing!
                crossingEtaSec[ci] = 0.0;
            } else if (aheadDist > 0.0) {
                const double eta = aheadDist / spdEff;
                if (eta < crossingEtaSec[ci]) crossingEtaSec[ci] = eta;
            }
        }
    }

    // Check head-to-tail arc gap between trains on shared loop
    for (size_t a = 0; a < trains.size(); ++a) {
        for (size_t b = 0; b < trains.size(); ++b) {
            if (a == b) continue;
            double gap = trains[b].headArcSM - trains[a].headArcSM;
            if (gap < 0.0) gap += totalLen;
            if (gap < trains[b].totalConsistLenM + 4.0) {
                blockCollisionViolations++;
            }
        }
    }
}

void RailSchedulerSystem::appendBumperColliders(std::vector<MovingVehicleBumper>& outBumpers) const {
    for (const auto& t : trains) {
        for (size_t ci = 0; ci < t.cars.size(); ++ci) {
            const auto& car = t.cars[ci];
            MovingVehicleBumper mb{};
            mb.vehicleId = 5000 + t.trainId * 32 + static_cast<int32_t>(ci);
            mb.centerX = car.centerX;
            mb.centerY = car.centerY + 1.8;
            mb.centerZ = car.centerZ;
            mb.yawRad = car.yawRad;
            mb.halfWidthX = 1.65f;
            mb.halfHeightY = 2.0f;
            mb.halfLengthZ = 8.4f;
            mb.velX = std::cos(car.yawRad) * t.speedMps;
            mb.velZ = -std::sin(car.yawRad) * t.speedMps;
            outBumpers.push_back(mb);
        }
    }
}

} // namespace gwts
