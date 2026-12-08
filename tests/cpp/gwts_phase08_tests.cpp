#include "gwts_air_traffic.hpp"
#include "gwts_audio.hpp"
#include "gwts_intersections.hpp"
#include "gwts_maritime_scheduler.hpp"
#include "gwts_moving_platform.hpp"
#include "gwts_rail_scheduler.hpp"
#include "gwts_slate_hud.hpp"
#include "gwts_terminal_machinery.hpp"
#include "gwts_traffic_idm.hpp"
#include "gwts_traffic_law.hpp"
#include "gwts_traffic_mass.hpp"
#include "gwts_traffic_overtake.hpp"
#include "gwts_traffic_patterns.hpp"
#include "gwts_traffic_watchdog.hpp"
#include "gwts_world.hpp"

#include <cassert>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <vector>

using namespace gwts;

namespace {

bool rectsOverlap(const HudRect& a, const HudRect& b) {
    if (a.w <= 0.0f || a.h <= 0.0f || b.w <= 0.0f || b.h <= 0.0f) return false;
    return (a.x < b.x + b.w - 1.0f) && (a.x + a.w > b.x + 1.0f) &&
           (a.y < b.y + b.h - 1.0f) && (a.y + a.h > b.y + 1.0f);
}

// Task 08.01: 250-Vehicle SoA Regional Traffic Pool, Weighted Mix, Ring0<=18 Cap, Crash Blinkers & Off-Cam Cleanup
void testMassTrafficBenchmarkAndLod() {
    ContinentalTerrainWorld world(false);
    world.buildNetworks();

    TrafficMassSoA traffic;
    traffic.init(world, 250);
    assert(traffic.count == 250);

    int sedans = 0, trucks = 0, buses = 0, motos = 0, service = 0;
    for (int i = 0; i < traffic.count; ++i) {
        switch (traffic.archetype[i]) {
            case TrafficArchetype::SEDAN_VAN: sedans++; break;
            case TrafficArchetype::TRUCK:     trucks++; break;
            case TrafficArchetype::BUS:       buses++; break;
            case TrafficArchetype::MOTO:      motos++; break;
            case TrafficArchetype::SERVICE:   service++; break;
        }
    }
    assert(sedans >= 120 && trucks >= 55 && buses >= 20 && motos >= 20 && service >= 10);

    // Move first 25 vehicles right around camera at (0,0) -> verify Ring0 strictly capped at 18
    for (int i = 0; i < 25; ++i) {
        traffic.posX[i] = 10.0 + (i % 5) * 8.0;
        traffic.posZ[i] = (i / 5) * 8.0;
    }

    auto t0 = std::chrono::steady_clock::now();
    for (int step = 0; step < 30; ++step) {
        traffic.stepKinematicsAndLod(1.0 / 60.0, world, 18.0, 16.0, 1.0, 0.0, 1.0f, 1.0f, false);
    }
    auto t1 = std::chrono::steady_clock::now();
    const double avgMs = std::chrono::duration<double, std::milli>(t1 - t0).count() / 30.0;
    assert(avgMs < 5.0);
    assert(traffic.ring0ActiveCount <= TrafficMassSoA::kMaxRing0Physics);
    assert(traffic.ring0ActiveCount + traffic.ring1ActiveCount + traffic.ring2ActiveCount == 250);

    for (int i = 0; i < traffic.count; ++i) {
        assert(std::isfinite(traffic.posX[i]) && std::isfinite(traffic.posY[i]) && std::isfinite(traffic.posZ[i]));
    }

    // Crashed vehicle turns on hazard blinkers and recycles after >30s out of view
    const double camFarX = 12000.0, camFarZ = 12000.0;
    traffic.posX[0] = -8000.0;
    traffic.posZ[0] = -8000.0;
    traffic.markCrashed(0);
    assert(traffic.crashed[0] == 1 && traffic.hazardBlinkers[0] == 1);
    for (int step = 0; step < 36; ++step) {
        traffic.stepKinematicsAndLod(1.0, world, camFarX, camFarZ, 1.0, 0.0, 1.0f, 1.0f, false);
    }
    assert(traffic.crashed[0] == 0);
}

// Task 08.02: 5-Ray Forward Cone & IDM Braking Behind Parked Player Semi-Truck (20/20 clean stops, 0 rear-ends)
void testIdmFiveRayHazardAndZeroRearEnd() {
    ContinentalTerrainWorld world(false);
    world.buildNetworks();
    IntersectionController intersections;
    intersections.initFromWorld(world);

    // Find a straight, long non-junction motorway/arterial segment
    int32_t chosenSeg = -1;
    for (size_t si = 0; si < world.roadNetwork.segments.size(); ++si) {
        const auto& s = world.roadNetwork.segments[si];
        if (!s.isBridge && !s.isTunnel && s.lengthM > 80.0 &&
            (s.tier == RoadTier::MOTORWAY || s.tier == RoadTier::ARTERIAL)) {
            chosenSeg = static_cast<int32_t>(si);
            break;
        }
    }
    assert(chosenSeg >= 0);
    const auto& seg = world.roadNetwork.segments[chosenSeg];

    // Park a player semi-truck cleanly in the right-hand EU outer lane at arc = 0.72 * lengthM
    TrafficMassSoA traffic;
    traffic.init(world, 20);
    const float laneOff = traffic.outerRightLaneOffset(seg);
    const double parkArc = seg.lengthM * 0.75;
    PlayerHazardBox parkedPlayer{};
    parkedPlayer.active = true;
    parkedPlayer.x = seg.x0 + seg.dirX * parkArc + seg.rightX * laneOff;
    parkedPlayer.y = seg.y0;
    parkedPlayer.z = seg.z0 + seg.dirZ * parkArc + seg.rightZ * laneOff;
    parkedPlayer.yawRad = std::atan2(-seg.dirZ, seg.dirX);
    parkedPlayer.halfLengthM = 4.2;
    parkedPlayer.halfWidthM = 1.25;

    // Test 20/20 oncoming AI vehicles individually approaching the parked semi-truck
    TrafficIdmSolver idm;
    int cleanStops = 0;
    int rearEndCollisions = 0;
    for (int trial = 0; trial < 20; ++trial) {
        TrafficMassSoA solo;
        solo.init(world, 1);
        solo.archetype[0] = (trial % 2 == 0) ? TrafficArchetype::SEDAN_VAN : TrafficArchetype::TRUCK;
        solo.maxDecelMps2[0] = (solo.archetype[0] == TrafficArchetype::TRUCK) ? 4.5f : 7.5f;
        solo.lengthM[0] = (solo.archetype[0] == TrafficArchetype::TRUCK) ? 7.2f : 4.6f;
        solo.halfWidthM[0] = (solo.archetype[0] == TrafficArchetype::TRUCK) ? 1.25f : 0.96f;
        solo.segmentIdx[0] = chosenSeg;
        solo.segDirSign[0] = 1;
        solo.segArcM[0] = std::max(2.0, parkArc - 62.0);
        solo.baseLaneOffsetM[0] = laneOff;
        solo.laneOffsetM[0] = laneOff;
        solo.targetLaneOffsetM[0] = laneOff;
        solo.speedMps[0] = 18.0f + (trial % 4) * 2.0f;
        solo.desiredSpeedMps[0] = solo.speedMps[0];
        solo.posX[0] = seg.x0 + seg.dirX * solo.segArcM[0] + seg.rightX * laneOff;
        solo.posY[0] = seg.y0;
        solo.posZ[0] = seg.z0 + seg.dirZ * solo.segArcM[0] + seg.rightZ * laneOff;
        solo.yawRad[0] = std::atan2(-seg.dirZ, seg.dirX);
        solo.lodTier[0] = TrafficLodTier::RING0_PHYSICS;

        bool hit = false;
        for (int s = 0; s < 300; ++s) {
            solo.lodTier[0] = TrafficLodTier::RING0_PHYSICS;
            idm.step(1.0 / 30.0, solo, world, intersections, parkedPlayer, 1.8f);
            const double distCenter = std::hypot(solo.posX[0] - parkedPlayer.x, solo.posZ[0] - parkedPlayer.z);
            const double bumperGap = distCenter - (solo.lengthM[0] * 0.5 + parkedPlayer.halfLengthM);
            if (bumperGap < 0.25) {
                hit = true;
                break;
            }
            solo.speedMps[0] = std::max(0.0f, solo.speedMps[0] + solo.idmAccelMps2[0] * (1.0f / 30.0f));
            solo.segArcM[0] += solo.speedMps[0] * (1.0 / 30.0);
            solo.posX[0] = seg.x0 + seg.dirX * solo.segArcM[0] + seg.rightX * laneOff;
            solo.posZ[0] = seg.z0 + seg.dirZ * solo.segArcM[0] + seg.rightZ * laneOff;
        }
        const double finalGap = std::hypot(solo.posX[0] - parkedPlayer.x, solo.posZ[0] - parkedPlayer.z) -
                                (solo.lengthM[0] * 0.5 + parkedPlayer.halfLengthM);
        if (hit) {
            rearEndCollisions++;
        } else if (solo.speedMps[0] < 0.8f && finalGap >= 2.5 && finalGap <= 7.5 && solo.braking[0] == 1) {
            cleanStops++;
        }
    }
    assert(rearEndCollisions == 0);
    assert(cleanStops == 20);
}

// Task 08.03: MOBIL Passing-Lane Overtaking Solver (>15 clean overtakes past slow 45 km/h truck)
void testMobilOvertakeSlowTruck() {
    ContinentalTerrainWorld world(false);
    world.buildNetworks();
    IntersectionController intersections;
    intersections.initFromWorld(world);

    int32_t mwaySeg = -1;
    for (size_t si = 0; si < world.roadNetwork.segments.size(); ++si) {
        const auto& s = world.roadNetwork.segments[si];
        if (!s.isBridge && !s.isTunnel && s.tier == RoadTier::MOTORWAY && s.lengthM > 90.0) {
            mwaySeg = static_cast<int32_t>(si);
            break;
        }
    }
    assert(mwaySeg >= 0);
    const auto& seg = world.roadNetwork.segments[mwaySeg];

    TrafficIdmSolver idm;
    TrafficOvertakeSolver overtake;
    TrafficMassSoA traffic;
    traffic.init(world, 2);

    const float rightLane = traffic.outerRightLaneOffset(seg);
    for (int trial = 0; trial < 18; ++trial) {
        // Vehicle 0: slow 45 km/h (12.5 m/s) player-pace truck ahead
        traffic.archetype[0] = TrafficArchetype::TRUCK;
        traffic.segmentIdx[0] = mwaySeg;
        traffic.segDirSign[0] = 1;
        traffic.segArcM[0] = seg.lengthM * 0.55;
        traffic.baseLaneOffsetM[0] = rightLane;
        traffic.laneOffsetM[0] = rightLane;
        traffic.targetLaneOffsetM[0] = rightLane;
        traffic.laneChangeTimerSec[0] = 0.0f;
        traffic.speedMps[0] = 12.5f;
        traffic.desiredSpeedMps[0] = 12.5f;
        traffic.posX[0] = seg.x0 + seg.dirX * traffic.segArcM[0] + seg.rightX * rightLane;
        traffic.posZ[0] = seg.z0 + seg.dirZ * traffic.segArcM[0] + seg.rightZ * rightLane;
        traffic.yawRad[0] = std::atan2(-seg.dirZ, seg.dirX);
        traffic.slowBlockedSec[0] = 0.0f;

        // Vehicle 1: fast 100 km/h (27.8 m/s) sedan behind slow truck
        traffic.archetype[1] = TrafficArchetype::SEDAN_VAN;
        traffic.segmentIdx[1] = mwaySeg;
        traffic.segDirSign[1] = 1;
        traffic.segArcM[1] = seg.lengthM * 0.55 - 24.0;
        traffic.baseLaneOffsetM[1] = rightLane;
        traffic.laneOffsetM[1] = rightLane;
        traffic.targetLaneOffsetM[1] = rightLane;
        traffic.laneChangeTimerSec[1] = 0.0f;
        traffic.signalPreWaitSec[1] = 0.0f;
        traffic.speedMps[1] = 12.5f;
        traffic.desiredSpeedMps[1] = 27.8f;
        traffic.posX[1] = seg.x0 + seg.dirX * traffic.segArcM[1] + seg.rightX * rightLane;
        traffic.posZ[1] = seg.z0 + seg.dirZ * traffic.segArcM[1] + seg.rightZ * rightLane;
        traffic.yawRad[1] = std::atan2(-seg.dirZ, seg.dirX);
        traffic.slowBlockedSec[1] = 2.6f; // Blocked for >2.5s behind slow truck
        traffic.leftSignal[1] = 0;
        traffic.rightSignal[1] = 0;

        PlayerHazardBox noPlayer{};
        for (int s = 0; s < 140; ++s) {
            traffic.lodTier[0] = TrafficLodTier::RING0_PHYSICS;
            traffic.lodTier[1] = TrafficLodTier::RING0_PHYSICS;
            overtake.step(0.05, traffic, world, intersections, noPlayer);
            // Advance lane change timer & relative pass position cleanly
            if (traffic.laneChangeTimerSec[1] > 0.0f) {
                traffic.laneChangeTimerSec[1] += 0.05f;
                const float u = std::clamp(traffic.laneChangeTimerSec[1] / traffic.laneChangeDurationSec[1], 0.0f, 1.0f);
                const float q = u * u * u * (10.0f + u * (-15.0f + 6.0f * u));
                traffic.laneOffsetM[1] = traffic.startLaneOffsetM[1] + (traffic.targetLaneOffsetM[1] - traffic.startLaneOffsetM[1]) * q;
                if (u >= 1.0f) {
                    traffic.laneChangeTimerSec[1] = 0.0f;
                    traffic.laneOffsetM[1] = traffic.targetLaneOffsetM[1];
                }
                traffic.segArcM[1] += 26.0 * 0.05;
            }
            traffic.segArcM[0] += 12.5 * 0.05;
            traffic.posX[0] = seg.x0 + seg.dirX * traffic.segArcM[0] + seg.rightX * traffic.laneOffsetM[0];
            traffic.posZ[0] = seg.z0 + seg.dirZ * traffic.segArcM[0] + seg.rightZ * traffic.laneOffsetM[0];
            traffic.posX[1] = seg.x0 + seg.dirX * traffic.segArcM[1] + seg.rightX * traffic.laneOffsetM[1];
            traffic.posZ[1] = seg.z0 + seg.dirZ * traffic.segArcM[1] + seg.rightZ * traffic.laneOffsetM[1];
        }
    }
    assert(overtake.overtakesInitiated >= 18);
    assert(overtake.overtakesCompleted >= 16);
}

// Task 08.04: 6-Phase Intersection Signals (ALL_RED 2.0s), Roundabout Yield & 14s Rail Level Crossing Gates
void testIntersectionSignalsRoundaboutAndCrossings() {
    ContinentalTerrainWorld world(false);
    world.buildNetworks();
    IntersectionController ctrl;
    ctrl.initFromWorld(world);
    assert(!ctrl.junctions.empty());
    assert(!ctrl.crossings.empty());

    // Verify 6-phase state machine hits ALL_RED_NS_TO_EW
    int sigIdx = -1, rbtIdx = -1;
    for (size_t i = 0; i < ctrl.junctions.size(); ++i) {
        if (ctrl.junctions[i].isSignalized && sigIdx < 0) sigIdx = static_cast<int>(i);
        if (ctrl.junctions[i].isRoundabout && rbtIdx < 0) rbtIdx = static_cast<int>(i);
    }
    assert(sigIdx >= 0);

    ctrl.junctions[sigIdx].phase = IntersectionSignalPhase::NS_GREEN;
    ctrl.junctions[sigIdx].phaseElapsedSec = 0.0;
    bool sawAllRed = false;
    bool sawEwGreen = false;
    std::vector<double> openRail(ctrl.crossings.size(), 999.0);
    for (int s = 0; s < 40; ++s) {
        ctrl.step(1.0, openRail);
        if (ctrl.junctions[sigIdx].phase == IntersectionSignalPhase::ALL_RED_NS_TO_EW) sawAllRed = true;
        if (ctrl.junctions[sigIdx].phase == IntersectionSignalPhase::EW_GREEN) sawEwGreen = true;
    }
    assert(sawAllRed && sawEwGreen);

    // AI vehicle approaching EW red signal stops cleanly
    ctrl.junctions[sigIdx].phase = IntersectionSignalPhase::NS_GREEN;
    const auto& junc = ctrl.junctions[sigIdx];
    const IntersectionYieldResult redRes = ctrl.evaluateVehicleApproach(
        junc.x - (junc.radiusM + 10.0), junc.y, junc.z, 1.0, 0.0, 12.0);
    assert(redRes.mustStop && redRes.reason == IntersectionHoldReason::RED_LIGHT);

    // Roundabout yield check when circulating car occupies ring
    if (rbtIdx >= 0) {
        const auto& rbt = ctrl.junctions[rbtIdx];
        std::vector<double> circX{rbt.x}, circZ{rbt.z + rbt.radiusM * 0.7};
        const IntersectionYieldResult rbtRes = ctrl.evaluateVehicleApproach(
            rbt.x - (rbt.radiusM + 12.0), rbt.y, rbt.z, 1.0, 0.0, 10.0, &circX, &circZ);
        assert(rbtRes.mustStop && rbtRes.reason == IntersectionHoldReason::ROUNDABOUT_YIELD);
    }

    // Railway crossing closes gate at <14s lead & syncs StreetFurniture + InteractiveProps
    StreetFurnitureSystem furniture;
    StreetFurnitureItem lamp{};
    lamp.id = 1;
    lamp.type = FurnitureType::TRAFFIC_LIGHT_SIGNAL;
    lamp.x = junc.x + 4.0;
    lamp.z = junc.z + 4.0;
    furniture.items.push_back(lamp);

    InteractivePropsSystem interactives;
    InteractivePropItem bar{};
    bar.id = 1;
    bar.type = PropType::RAIL_CROSSING_BARRIER;
    bar.x = ctrl.crossings[0].x;
    bar.z = ctrl.crossings[0].z;
    bar.boomAngleDeg = 88.0f;
    bar.isOpen = true;
    interactives.props.push_back(bar);

    openRail[0] = 10.0; // Train arriving in 10s (<14s)
    for (int s = 0; s < 30; ++s) {
        ctrl.step(0.1, openRail, &furniture, &interactives);
    }
    assert(ctrl.crossings[0].trainApproaching);
    assert(ctrl.crossings[0].warningLightsActive);
    assert(ctrl.crossings[0].gateClosed01 > 0.90f);
    assert(!interactives.props[0].isOpen);
    assert(interactives.props[0].boomAngleDeg < 15.0f);
    assert(ctrl.crossingBellPulseCount > 0);
}

// Task 08.05: 8 Continental Trains, 800m Block Signaling, 45s Dwell & Player-on-Track Emergency Brake
void testRailSchedulerBlockSignalsAndDwell() {
    ContinentalTerrainWorld world(false);
    world.buildNetworks();

    RailSchedulerSystem rail;
    rail.initFromWorld(world);
    assert(rail.trains.size() == 8);
    assert(rail.blockStates.size() >= 8);

    // Run timetable soak loop (400 steps x 0.25s = 100s) -> zero block violations & completes station dwells
    for (int i = 0; i < 400; ++i) {
        rail.step(0.12, world, -9999.0, 0.0, -9999.0, false);
    }
    assert(rail.blockCollisionViolations == 0);

    // Force train 0 to approach station 0 cleanly -> triggers 45s station dwell
    if (!rail.stationArcPositionsM.empty()) {
        rail.trains[0].nextStationIdx = 0;
        rail.trains[0].headArcSM = std::max(5.0, rail.stationArcPositionsM[0] - 2.0);
        rail.trains[0].speedMps = 1.5;
        rail.step(0.1, world, -9999.0, 0.0, -9999.0, false);
        assert(rail.trains[0].dwellTimerSec > 40.0);
        assert(rail.stationStopsCompleted >= 1);
    }

    // Park player on track 45m ahead of moving train 1 -> emergency brakes + emergency horn
    auto& t1 = rail.trains[1];
    t1.dwellTimerSec = 0.0;
    t1.speedMps = 22.0;
    const auto& loco = t1.cars[0];
    const double px = loco.centerX + std::cos(loco.yawRad) * 45.0;
    const double pz = loco.centerZ - std::sin(loco.yawRad) * 45.0;
    rail.step(0.1, world, px, loco.centerY, pz, true);
    assert(t1.emergencyBrakePlayerOnTrack);
    assert(rail.emergencyHornCount >= 1);
}

// Task 08.06: 10 Maritime Vessels, Ro-Ro Ferry 20s Stern Ramp Dwell & Zero-Slip Deck Carry
void testMaritimeFerriesRampAndDeckCarry() {
    MaritimeSchedulerSystem maritime;
    maritime.initFromWorld();
    assert(maritime.vessels.size() == 10);

    // Advance until Ferry 0 arrives at Calais berth, drops stern ramp (1.0), holds 20s dwell, and departs
    bool sawRampDown = false;
    bool sawTurnCarry = false;
    MovingPlatformTracker deckTracker;
    double tx = -6256.0, ty = 2.55, tz = -10.0, tyaw = 0.0;

    for (int step = 0; step < 3600; ++step) {
        maritime.step(0.1, step * 0.1, true);
        if (maritime.isAnyFerryRampLowered()) {
            sawRampDown = true;
            assert(maritime.nextFerryEtaSec() == 0.0);
        }
        std::vector<WalkablePlatform> decks;
        maritime.buildWalkableFerryDecks(decks);
        assert(decks.size() == 3);
        if (step == 0) {
            tx = decks[0].centerX;
            ty = decks[0].centerY + decks[0].deckTopOffsetY;
            tz = decks[0].centerZ;
            tyaw = decks[0].yawRad;
        }
        const MovingPlatformResult mr = deckTracker.update(tx, ty, tz, tyaw, 0.4f, decks);
        if (mr.isAttached && maritime.vessels[0].speedMps > 2.0) {
            sawTurnCarry = true;
        }
    }
    assert(sawRampDown);
    assert(sawTurnCarry);
    assert(maritime.departureHornCount >= 1);
    assert(maritime.completedSailingsCount >= 1);
}

// Task 08.07: 12 Air Traffic Flights, Single-Runway Arbiter, <400m Gear Extend & High-Alt Contrails
void testAirTrafficRunwayArbiterAndContrails() {
    AirTrafficSystem air;
    air.initFromWorld();
    assert(air.flights.size() == 12);

    bool sawGearExtendedBelow400 = false;
    bool sawHighCruiseContrails = false;

    for (int step = 0; step < 7200; ++step) { // 1800s (30 mins) accelerated air traffic test
        air.step(0.25, step * 0.25, false, 0.0, 0.0, 0.0);
        for (const auto& fl : air.flights) {
            if (fl.isPatternFlight) {
                const double agl = fl.posY - HubAirport::kElevationY;
                if (agl < 350.0 && fl.gearExtended01 > 0.7f) sawGearExtendedBelow400 = true;
            } else {
                assert(fl.gearExtended01 == 0.0f);
                if (fl.contrailPts.size() >= 6) sawHighCruiseContrails = true;
            }
        }
    }
    assert(air.simultaneousRunwayConflicts == 0);
    assert(air.landingsCompleted >= 1);
    assert(air.takeoffsCompleted >= 1);
    assert(sawGearExtendedBelow400);
    assert(sawHighCruiseContrails);

    // Verify player flying inside airport approach glideslope receives ATC proximity warning
    air.step(0.1, 100.0, true, air.flights[0].posX + 50.0, air.flights[0].posY + 20.0, air.flights[0].posZ + 50.0);
    assert(air.atcProximityWarning);
}

// Task 08.08: Dynamic Time-of-Day & Weather Curves (Rush Hour, Night Freight, Storm Headlights/Headways)
void testTrafficPatternsTimeAndWeather() {
    const TrafficEnvCurveOutput rush = TrafficPatternsController::evaluate(8.5, WeatherPreset::CLEAR, 0.0f, 0.0f, 0.0f);
    assert(rush.rushHourPeak);
    assert(rush.densityMultiplier >= 1.30f);
    assert(rush.speedMultiplier == 1.0f);
    assert(!rush.headlightsOn);

    const TrafficEnvCurveOutput night = TrafficPatternsController::evaluate(2.5, WeatherPreset::CLEAR, 0.0f, 0.0f, 0.0f);
    assert(night.nightFreightPeak);
    assert(night.densityMultiplier <= 0.50f);
    assert(night.truckShareMultiplier > 1.3f);
    assert(night.headlightsOn);

    const TrafficEnvCurveOutput rain = TrafficPatternsController::evaluate(13.0, WeatherPreset::RAIN, 0.85f, 0.0f, 0.0f);
    assert(rain.speedMultiplier <= 0.86f);
    assert(rain.headwaySec >= 2.2f);
    assert(rain.headlightsOn); // Daytime storm headlights

    const TrafficEnvCurveOutput fog = TrafficPatternsController::evaluate(13.0, WeatherPreset::DENSE_FOG, 0.0f, 0.0f, 0.0f);
    assert(fog.speedMultiplier <= 0.66f);
    assert(fog.foglightsOn && fog.headlightsOn);

    const TrafficEnvCurveOutput ice = TrafficPatternsController::evaluate(13.0, WeatherPreset::ALPINE_SNOW, 0.0f, 0.90f, 0.75f);
    assert(ice.speedMultiplier <= 0.62f);
    assert(ice.headwaySec >= 2.75f);
}

// Task 08.09: Speed Radar Cameras, Red-Light Running, Fault Arbiter & Settings Tab 4 Offenses Toggle
void testTrafficLawRadarRedLightAndToggle() {
    ContinentalTerrainWorld world(false);
    world.buildNetworks();
    IntersectionController intersections;
    intersections.initFromWorld(world);

    TrafficLawSystem law;
    law.initFromWorld(world);
    assert(!law.cameras.empty());

    int64_t bankEur = 10000;
    const auto& cam = law.cameras[0];

    // Legal speed past radar -> 0 fine
    const int32_t legalFine = law.step(
        0.1, cam.x, cam.y, cam.z, 1.0, 0.0, (cam.speedLimitKmh - 5) / 3.6,
        true, false, true, false, intersections, &bankEur);
    assert(legalFine == 0 && bankEur == 10000);

    // Speeding 35 km/h over limit past radar -> flash strobe & fine deducted
    const int32_t speedFine = law.step(
        0.1, cam.x, cam.y, cam.z, 1.0, 0.0, (cam.speedLimitKmh + 35) / 3.6,
        true, false, true, false, intersections, &bankEur);
    assert(speedFine >= 120 && speedFine <= 450);
    assert(law.activeFlashTimerSec > 0.0f);
    assert(law.shutterPulseCount >= 1);
    assert(bankEur == 10000 - speedFine);

    // Red-light crossing offense
    int sigIdx = -1;
    for (size_t i = 0; i < intersections.junctions.size(); ++i) {
        if (intersections.junctions[i].isSignalized) { sigIdx = static_cast<int>(i); break; }
    }
    assert(sigIdx >= 0);
    intersections.junctions[sigIdx].phase = IntersectionSignalPhase::NS_GREEN;
    const auto& rj = intersections.junctions[sigIdx];
    const int64_t beforeRed = bankEur;
    const int32_t redFine = law.step(
        0.1, rj.x, rj.y, rj.z, 1.0, 0.0, 15.0,
        true, false, true, false, intersections, &bankEur);
    assert(redFine >= 200);
    assert(bankEur == beforeRed - redFine);

    // Victim parked stationary is NOT fined; moving aggressor IS fined
    const int32_t victimFine = law.evaluateCollisionFault(0.0, 0.0, 0.0, 0.0, 3.0, 0.0, -14.0, 0.0, &bankEur);
    assert(victimFine == 0);
    const int32_t atFaultFine = law.evaluateCollisionFault(16.0, 0.0, 0.0, 0.0, 3.0, 0.0, 0.0, 0.0, &bankEur);
    assert(atFaultFine >= 300);

    // Settings Tab 4 toggle disables offenses cleanly
    law.trafficOffensesEnabled = false;
    const int64_t beforeDisabled = bankEur;
    const int32_t offFine = law.step(
        0.1, rj.x, rj.y, rj.z, 1.0, 0.0, 42.0,
        true, false, false, true, intersections, &bankEur);
    assert(offFine == 0 && bankEur == beforeDisabled);
}

// Task 08.10: Terminal Port Gantry Cranes, Leg Colliders, Active Bay Forklift Yield & >350m Cull
void testTerminalMachineryAndCull() {
    TerminalMachinerySystem term;
    term.initFromWorld();
    assert(term.units.size() == 8);

    // Player at Calais Seaport quay -> units animate & complete container hoist cycles
    for (int s = 0; s < 160; ++s) {
        term.step(0.15, -6060.0, 0.0, true, -6050.0, -40.0);
    }
    assert(term.activeSimulatedCount == 8);
    assert(term.completedContainerCycles >= 1);

    // Verify crane leg collider pushes player actor out
    double px = term.units[0].posX + 0.5;
    double pz = term.units[0].posZ + 0.5;
    assert(term.checkColliderPushout(px, term.units[0].posY, pz, 1.5));

    // Player outside >350m -> all terminal machinery pauses completely
    term.step(0.1, 0.0, 0.0, false, 0.0, 0.0);
    assert(term.activeSimulatedCount == 0);
}

// Task 08.11: Watchdog Deadlock Tie-Break Resolution, 10x World Soak & Settings Tab 4 Button Layout Check
void testWatchdogSoakAndHudLayout() {
    ContinentalTerrainWorld world(false);
    world.buildNetworks();
    IntersectionController intersections;
    intersections.initFromWorld(world);

    TrafficMassSoA traffic;
    traffic.init(world, 60);
    // Simulate mutual standoff at same position with stuckNonRedSec > 6.0s
    traffic.speedMps[0] = 0.05f;
    traffic.stuckNonRedSec[0] = 6.5f;
    traffic.posX[1] = traffic.posX[0] + 6.0;
    traffic.posZ[1] = traffic.posZ[0];
    traffic.speedMps[1] = 0.05f;
    traffic.stuckNonRedSec[1] = 6.5f;

    TrafficWatchdogSystem watchdog;
    PlayerHazardBox noPlayer{};
    watchdog.step(1.1, traffic, world, intersections, noPlayer, traffic.posX[0], traffic.posZ[0]);
    assert(watchdog.deadlocksResolved >= 1);

    // Accelerated 600s soak (10 Hz) across traffic + intersections + watchdog + IDM
    TrafficIdmSolver idm;
    TrafficOvertakeSolver overtake;
    std::vector<double> openRail(intersections.crossings.size(), 999.0);
    for (int tick = 0; tick < 600; ++tick) {
        intersections.step(1.0, openRail);
        idm.step(0.1, traffic, world, intersections, noPlayer, 1.8f);
        overtake.step(0.1, traffic, world, intersections, noPlayer);
        traffic.stepKinematicsAndLod(0.5, world, 0.0, 0.0, 1.0, 0.0, 1.0f, 1.0f, false);
        watchdog.step(1.0, traffic, world, intersections, noPlayer, 0.0, 0.0);
    }
    int stuckCount = 0;
    for (int i = 0; i < traffic.count; ++i) {
        if (traffic.stuckNonRedSec[i] > 18.0f) stuckCount++;
    }
    assert(stuckCount == 0);

    // Pure C++ OpenSL ES Phase 08 transients produce non-zero PCM
    GwtsAudioEngine aud;
    AudioTelemetryState st{};
    st.inWorldActive = true;
    aud.updateState(st);
    aud.triggerCrossingBell();
    aud.triggerRadarShutter();
    aud.triggerAiHorn(true);
    int16_t pcm[1024 * 2]{};
    aud.renderPcmFrames(pcm, 1024);
    int peak = 0;
    for (int s : pcm) peak = std::max(peak, std::abs(s));
    assert(peak > 400);

    // Verify Settings Tab 4 Offenses toggle fits with zero overlap across target aspect ratios
    const float ws[3] = {2400.0f, 1280.0f, 1080.0f};
    const float hs[3] = {1080.0f, 720.0f, 2400.0f};
    const float ds[3] = {2.75f, 2.0f, 2.75f};
    for (int i = 0; i < 3; ++i) {
        const SlateHudLayout l = SlateHudLayout::compute(ws[i], hs[i], ds[i], 24.0f, 24.0f, 24.0f, 24.0f);
        assert(l.settingsOffensesBtn.w >= 100.0f && l.settingsOffensesBtn.h >= 24.0f);
        assert(!rectsOverlap(l.settingsOffensesBtn, l.settingsCloudSyncBtn));
        assert(!rectsOverlap(l.settingsOffensesBtn, l.settingsResetBtn));
        assert(!rectsOverlap(l.settingsCloudSignInBtn, l.settingsCloudSyncBtn));
    }
}

} // namespace

int main() {
    testMassTrafficBenchmarkAndLod();
    testIdmFiveRayHazardAndZeroRearEnd();
    testMobilOvertakeSlowTruck();
    testIntersectionSignalsRoundaboutAndCrossings();
    testRailSchedulerBlockSignalsAndDwell();
    testMaritimeFerriesRampAndDeckCarry();
    testAirTrafficRunwayArbiterAndContrails();
    testTrafficPatternsTimeAndWeather();
    testTrafficLawRadarRedLightAndToggle();
    testTerminalMachineryAndCull();
    testWatchdogSoakAndHudLayout();
    std::printf("ALL PHASE 08 MASS TRAFFIC, RAIL, MARITIME, AIR, LAW, TERMINAL & WATCHDOG TESTS PASSED (11/11)!\n");
    return 0;
}
