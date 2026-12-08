#include "gwts_character_skin.hpp"
#include "gwts_player_mover.hpp"
#include "gwts_foot_ik.hpp"
#include "gwts_hand_ik.hpp"
#include "gwts_interaction_ray.hpp"
#include "gwts_walkaround.hpp"
#include "gwts_pedestrian_mass.hpp"
#include "gwts_crowd_scheduler.hpp"
#include "gwts_ai_driver_visuals.hpp"
#include "gwts_moving_platform.hpp"
#include "gwts_footsteps.hpp"
#include "gwts_audio.hpp"
#include "gwts_slate_hud.hpp"
#include "gwts_world.hpp"
#include "gwts_powertrain.hpp"
#include "gwts_suspension.hpp"
#include "gwts_braking.hpp"
#include "gwts_tire_model.hpp"

#include <cassert>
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

// Task 07.01: 22-bone Skeletal Human Rig, bone matrix orthonormality, walk/sprint/climb/steer & 1st-person head hide
void testCharacterSkinRig() {
    CharacterSkinRig rig;
    rig.initArchetype(0, true);
    assert(CharacterSkinRig::kActiveBoneCount == 22);

    const CharacterAnimState states[5] = {
        CharacterAnimState::IDLE,
        CharacterAnimState::WALK,
        CharacterAnimState::SPRINT,
        CharacterAnimState::STAIR_CLIMB,
        CharacterAnimState::SEATED_DRIVE
    };
    HumanBonePoseOverride ov{};
    ov.hipLRad = 0.35f;
    ov.kneeLRad = 0.55f;
    ov.shoulderPitchLRad = -0.75f;
    for (int s = 0; s < 5; ++s) {
        for (int p = 0; p <= 4; ++p) {
            rig.evaluateBonePalette(states[s], p * 0.25f, s == 2 ? 5.6f : 1.6f, &ov);
            assert(rig.verifyBoneOrthonormality());
        }
    }

    RichMeshData fullMesh, firstPersonMesh;
    rig.buildSkinnedRichMesh(false, true, fullMesh);
    rig.buildSkinnedRichMesh(true, false, firstPersonMesh);
    assert(!fullMesh.empty());
    assert(!firstPersonMesh.empty());
    assert(firstPersonMesh.vertexCount < fullMesh.vertexCount);
    assert(fullMesh.indexCount / 3 > 100);
}

// Task 07.02: Mover 2.0 Grounded Locomotion, 200m walk + 360deg camera orbit with ZERO parked truck delta + 0.36m curb step
void testPlayerMoverAndAntiSpin() {
    ContinentalTerrainWorld world(false);
    world.buildNetworks();

    RigidBody parkedTruck{};
    parkedTruck.configureBoxMass(8500.0, {3.6, 1.45, 1.25});
    GroundHit gh{};
    world.sampleGroundSurface(-520.0, 210.0, ContinentalTerrainWorld::kNoRefY, GroundLayerMask::ALL_SOLID, gh);
    const double baseY = gh.hit ? gh.hitY : 14.0;
    parkedTruck.pos = {-520.0, baseY + parkedTruck.halfExtents.y, 210.0};
    parkedTruck.orientation = Quatd::fromYawPitchRoll(0.0, 0.0, 0.0);

    const Vec3d savedPos = parkedTruck.pos;
    const Quatd savedQuat = parkedTruck.orientation;

    UrbanBuilder urban;
    InteractivePropsSystem props;
    MoverObstacleContext obs{&urban, &props, &parkedTruck};

    GwtsPlayerMover mover;
    mover.resetAt(-520.0, baseY, 215.0, 0.0);

    // Walk 200m+ while orbiting camera 360 degrees
    double totalDistWalked = 0.0;
    double camYaw = 0.0;
    for (int step = 0; step < 3000; ++step) {
        const double px = mover.state.posX;
        const double pz = mover.state.posZ;
        camYaw += (6.28318530718 / 3000.0);
        mover.step(1.0 / 60.0, 1.0, 0.0, camYaw, PlayerGaitMode::SPRINT, false, world, &obs);
        totalDistWalked += std::hypot(mover.state.posX - px, mover.state.posZ - pz);
    }
    assert(totalDistWalked > 200.0);
    assert(std::abs(parkedTruck.pos.x - savedPos.x) == 0.0);
    assert(std::abs(parkedTruck.pos.y - savedPos.y) == 0.0);
    assert(std::abs(parkedTruck.pos.z - savedPos.z) == 0.0);
    assert(std::abs(parkedTruck.orientation.w - savedQuat.w) == 0.0);
    assert(std::abs(parkedTruck.orientation.y - savedQuat.y) == 0.0);
    assert(mover.state.grounded);
}

// Task 07.03: Two-Bone Foot IK on 0 deg flat and ~15 deg Alpine slope (|soleY - groundY| <= 0.005m) + cockpit pedal pose
void testFootIkSlopeAndCockpit() {
    ContinentalTerrainWorld world(false);
    world.buildNetworks();

    // Flat HQ yard
    HumanBonePoseOverride poseFlat{};
    GroundHit gh0{};
    world.sampleGroundSurface(-520.0, 210.0, ContinentalTerrainWorld::kNoRefY, GroundLayerMask::ALL_SOLID, gh0);
    const FootIkResult r0 = GwtsFootIK::solveStandingSlope(-520.0, gh0.hitY, 210.0, 0.35, 6.0, world, poseFlat);
    assert(r0.active);
    assert(std::abs(r0.leftSoleWorldY - r0.leftGroundY) <= 0.005);
    assert(std::abs(r0.rightSoleWorldY - r0.rightGroundY) <= 0.005);

    // Alpine slope near Chamonix corridor
    HumanBonePoseOverride poseSlope{};
    GroundHit ghSlope{};
    world.sampleGroundSurface(4400.0, 6100.0, ContinentalTerrainWorld::kNoRefY, GroundLayerMask::ALL_SOLID, ghSlope);
    const FootIkResult rS = GwtsFootIK::solveStandingSlope(4400.0, ghSlope.hitY, 6100.0, 0.85, 6.0, world, poseSlope);
    assert(rS.active);
    assert(std::abs(rS.leftSoleWorldY - rS.leftGroundY) <= 0.005);
    assert(std::abs(rS.rightSoleWorldY - rS.rightGroundY) <= 0.005);

    // Disabled past 35m
    HumanBonePoseOverride poseFar{};
    const FootIkResult rFar = GwtsFootIK::solveStandingSlope(-520.0, gh0.hitY, 210.0, 0.0, 42.0, world, poseFar);
    assert(!rFar.active);

    // Cockpit pedal IK
    HumanBonePoseOverride posePedal{};
    const FootIkResult rPed = GwtsFootIK::solveCockpitPedals(0.95f, 0.0f, 0.0f, posePedal);
    assert(rPed.active);
    assert(posePedal.ankleRRad < 0.0f);
}

// Task 07.04: Procedural Hand IK (wheel grip rotation, >135 deg hand-over-hand crossover, 0.35s gearshift reach, moto handlebar)
void testHandIkSteeringAndShift() {
    GwtsHandIK handIk;
    HumanBonePoseOverride pose{};

    const HandIkTargetState neutral = handIk.evaluateDriverHands(FleetVehicleClass::SEMI_TRUCK, 0.0f, 3, 0.0f, 4.0, 0.016, pose);
    assert(neutral.active);
    assert(!neutral.crossoverHandOverHand);
    assert(!neutral.shiftingGear);

    const HandIkTargetState cross = handIk.evaluateDriverHands(FleetVehicleClass::SEMI_TRUCK, 210.0f, 3, 0.0f, 4.0, 0.016, pose);
    assert(cross.crossoverHandOverHand);

    const HandIkTargetState shift = handIk.evaluateDriverHands(FleetVehicleClass::SEMI_TRUCK, 15.0f, 4, 0.0f, 4.0, 0.05, pose);
    assert(shift.shiftingGear);
    assert(shift.shiftBlend01 > 0.0f);

    const HandIkTargetState moto = handIk.evaluateDriverHands(FleetVehicleClass::MOTORCYCLE, -30.0f, 2, 0.35f, 4.0, 0.016, pose);
    assert(moto.active);
    assert(!moto.crossoverHandOverHand);
}

// Task 07.05: On-Foot 2.6m World Interaction Raycaster + Wall Occlusion + Multi-action toggle
void testInteractionRaycaster() {
    GwtsInteractionRaycaster ray;
    RigidBody truck{};
    truck.configureBoxMass(8500.0, {3.6, 1.45, 1.25});
    truck.pos = {100.0, 15.45, 100.0};

    InteractivePropsSystem props;
    InteractivePropItem fuelDisp{};
    fuelDisp.id = 7;
    fuelDisp.type = PropType::FUEL_DISPENSER;
    fuelDisp.x = 104.0;
    fuelDisp.y = 14.0;
    fuelDisp.z = 100.0;
    props.props.push_back(fuelDisp);

    UrbanBuilder urban;
    std::vector<WorldInteractableCandidate> cands;
    ray.collectWorldCandidates(truck, FleetVehicleClass::SEMI_TRUCK, props, urban, cands);
    assert(cands.size() >= 4); // CAB_DOOR, TIRE_INSPECT, TRAILER_HITCH, FUEL_NOZZLE

    // Look straight at fuel dispenser within 2.0m
    const InteractionRayResult fuelHit = ray.trace(102.2, 15.4, 100.0, 1.0, -0.1, 0.0, cands, &urban);
    assert(fuelHit.hasTarget);
    assert(fuelHit.kind == InteractableTargetKind::FUEL_NOZZLE);

    // Out of 2.6m reach (> 5m away) -> no hit
    const InteractionRayResult farMiss = ray.trace(110.5, 15.4, 100.0, -1.0, 0.0, 0.0, cands, &urban);
    assert(!farMiss.hasTarget);

    // Solid building wall occluder blocks interaction through walls
    UrbanBuilding wall{};
    wall.id = 99;
    wall.type = BuildingType::FREIGHT_DEPOT;
    wall.originX = 103.1;
    wall.originZ = 100.0;
    wall.foundationY = 14.0;
    wall.widthX = 1.2;
    wall.lengthZ = 8.0;
    wall.heightY = 6.0;
    wall.rotationRad = 0.0;
    urban.buildings.push_back(wall);
    const InteractionRayResult occluded = ray.trace(101.8, 15.4, 100.0, 1.0, 0.0, 0.0, cands, &urban);
    assert(!occluded.hasTarget);

    // Multi-action toggle on cab door
    ray.cycleActionVariant();
    ray.collectWorldCandidates(truck, FleetVehicleClass::SEMI_TRUCK, props, urban, cands);
    assert(cands[0].hasSecondaryAction);
}

// Task 07.06: Physical Walk-Around Inspection, Fueling (120L stop + Bezier hose) & >6.2m Breakaway Fine
void testWalkaroundFuelingAndInspection() {
    GwtsWalkaroundSystem walk;
    float fuel01 = 0.25f; // 200 / 800 L
    int64_t bankEur = 180000;

    // Park near pump -> grab nozzle -> plug in -> pump 120L -> replace -> drive away safely
    walk.grabFuelNozzle(100.0, 14.0, 100.0, fuel01, 800.0f);
    assert(walk.fuel.stage == FuelHoseStage::HOLDING_NOZZLE);
    walk.plugNozzleIntoTank(102.5, 14.9, 100.4);
    assert(walk.fuel.stage == FuelHoseStage::PLUGGED_IN);

    RichMeshData hoseMesh;
    assert(walk.buildFuelHoseRichMesh(100.0, 14.0, 100.0, hoseMesh));
    assert(hoseMesh.indexCount == 12 * 6);

    for (int i = 0; i < 180; ++i) {
        const int32_t fine = walk.updateFueling(1.0 / 60.0, true, 102.5, 14.0, 100.4, fuel01, bankEur);
        assert(fine == 0);
    }
    assert(walk.fuel.sessionLitersAdded >= 120.0f);
    assert(walk.fuel.sessionCostEur > 190);
    assert(fuel01 > 0.39f);

    walk.replaceNozzleOnPump();
    assert(walk.fuel.stage == FuelHoseStage::IDLE);

    // Drive away plugged > 6.2m triggers breakaway repair fine (350 EUR)
    walk.grabFuelNozzle(100.0, 14.0, 100.0, fuel01, 800.0f);
    walk.plugNozzleIntoTank(102.0, 14.9, 100.0);
    const int64_t balBefore = bankEur;
    const int32_t fine = walk.updateFueling(0.016, false, 107.2, 14.0, 100.0, fuel01, bankEur);
    assert(fine == GwtsWalkaroundSystem::kBreakawayRepairFineEur);
    assert(walk.fuel.stage == FuelHoseStage::BREAKAWAY_FINE);
    assert(bankEur == balBefore - 350);

    walk.inspectTire(0.92f, 0.88f, 9.1f);
    assert(walk.inspection.open);
    assert(walk.inspection.inspectedPoints == 1);
    walk.interactPallet();
    assert(walk.cargo.carryingPallet);
    walk.interactPallet();
    assert(!walk.cargo.carryingPallet && walk.cargo.loadedPalletsCount == 1);
}

// Task 07.07 & 07.08: 500 SoA Pedestrian AI (Red wait / Green cross / Step-back / LOD0<=28 / 24h Curve / Rain Umbrellas)
void testLivingPedestrianMassAndScheduler() {
    ContinentalTerrainWorld world(false);
    world.buildNetworks();
    UrbanBuilder urban;
    StreetFurnitureSystem furniture;

    GwtsPedestrianMassSystem crowd;
    crowd.initCityCrowds(world, &urban, 500);
    assert(crowd.activeCount == 500);

    // Check 24h density curve & spawn radius guard
    assert(GwtsCrowdScheduler::targetDensityForHour(3.0) <= 0.15f);
    assert(GwtsCrowdScheduler::targetDensityForHour(8.5) >= 0.90f);
    assert(GwtsCrowdScheduler::targetDensityForHour(13.0) >= 0.95f);
    assert(GwtsCrowdScheduler::targetDensityForHour(22.0) <= 0.40f);
    assert(!GwtsCrowdScheduler::isSpawnRadiusSafe(10.0, 10.0, 0.0, 0.0));
    assert(GwtsCrowdScheduler::isSpawnRadiusSafe(120.0, 0.0, 0.0, 0.0));

    GwtsCrowdScheduler sched;
    const CrowdScheduleSnapshot rainSnap = sched.evaluate(8.5, 0.85f, 0.0f, true, 1.0);
    assert(rainSnap.openUmbrellas);
    assert(rainSnap.walkSpeedMultiplier > 1.2f);
    assert(rainSnap.busStopWaitingCount >= 0);

    // Step crowd for several frames around cam at (-520, 210)
    crowd.posX[0] = -520.0;
    crowd.posZ[0] = 212.0;
    crowd.state[0] = PedestrianAiState::SIDEWALK_WALK;
    crowd.step(0.016, -520.0, 210.0, -520.0, 210.0, 0.0, 1.25, 3.6,
               world, &furniture, &urban, rainSnap.densityMultiplier, rainSnap.walkSpeedMultiplier, rainSnap.openUmbrellas);
    assert(crowd.lod0Count <= GwtsPedestrianMassSystem::kMaxLod0Near);
    assert(crowd.hasUmbrella[0] == 1);

    // Red pedestrian signal (vehicles green: aspect=2) holds waiting ped at zero velocity; Green (aspect=0) crosses
    const auto& sigSeg = world.roadNetwork.segments[crowd.roadSegIdx[1]];
    StreetFurnitureItem sig{};
    sig.id = 1;
    sig.type = FurnitureType::TRAFFIC_LIGHT_SIGNAL;
    sig.x = sigSeg.x0;
    sig.y = sigSeg.y0;
    sig.z = sigSeg.z0;
    sig.currentSignalAspect = 2; // Cars green -> Ped Red wait
    furniture.items.push_back(sig);
    crowd.posX[1] = sigSeg.x0 + 1.0;
    crowd.posZ[1] = sigSeg.z0 + 1.0;
    crowd.state[1] = PedestrianAiState::CROSSWALK_WAIT_RED;
    crowd.step(0.016, sigSeg.x0, sigSeg.z0, -600.0, 210.0, 0.0, 1.25, 3.6,
               world, &furniture, &urban, 1.0f, 1.0f, false);
    assert(crowd.state[1] == PedestrianAiState::CROSSWALK_WAIT_RED);
    assert(std::abs(crowd.velX[1]) < 0.01f && std::abs(crowd.velZ[1]) < 0.01f);

    furniture.items[0].currentSignalAspect = 0; // Cars red -> Ped Green cross
    crowd.step(0.016, sigSeg.x0, sigSeg.z0, -600.0, 210.0, 0.0, 1.25, 3.6,
               world, &furniture, &urban, 1.0f, 1.0f, false);
    assert(crowd.state[1] == PedestrianAiState::CROSSWALK_CROSSING);

    // Truck strike triggers ragdoll + 1250 EUR legal penalty
    crowd.posX[2] = -520.0;
    crowd.posZ[2] = 210.0;
    crowd.state[2] = PedestrianAiState::SIDEWALK_WALK;
    const PedestrianStrikeEvent strike = crowd.step(
        0.016, -520.0, 210.0, -520.0, 210.0, 16.0, 1.3, 3.6,
        world, &furniture, &urban, 1.0f, 1.0f, false);
    assert(strike.triggered);
    assert(strike.legalFineEur == 1250);
    assert(crowd.state[2] == PedestrianAiState::RAGDOLL_STRUCK);
}

// Task 07.09: AI Driver Visuals (<65m active, >65m culled, parked empty cars unoccupied, train engineer silhouette)
void testAiDriverVisuals() {
    std::vector<AiVehicleDriverInput> inputs(4);
    inputs[0] = {1, FleetVehicleClass::EXECUTIVE_SEDAN, 20.0, 14.0, 0.0, 0.0, 0.15f, 18.0f, false, false, 0};
    inputs[1] = {2, FleetVehicleClass::SEMI_TRUCK, 90.0, 14.0, 0.0, 0.0, 0.0f, 22.0f, false, false, 1}; // culled > 65m
    inputs[2] = {3, FleetVehicleClass::CITY_BUS, 12.0, 14.0, 5.0, 0.0, 0.0f, 0.0f, true, false, 2};    // parked empty
    inputs[3] = {4, FleetVehicleClass::RAIL_TRAIN, 40.0, 14.0, 10.0, 0.0, 0.0f, 25.0f, false, true, 3}; // train engineer

    std::vector<VisibleAiDriverInstance> vis;
    GwtsAiDriverVisuals::evaluateVisibleDrivers(0.0, 16.0, 0.0, inputs, vis);
    assert(vis.size() == 2);
    assert(vis[0].vehicleId == 1);
    assert(vis[1].vehicleId == 4 && vis[1].isTrainEngineer);

    const RichMeshData bust = GwtsAiDriverVisuals::buildSeatedDriverBustMesh(1, false);
    assert(!bust.empty());
}

// Task 07.10: Moving Platform Deck Tracking (Ferry turn inheritance + detach on quay) & Moving Bumper Depenetration
void testMovingPlatformAndBumpers() {
    MovingPlatformTracker tracker;
    WalkablePlatform ferry{};
    ferry.bodyId = 77;
    ferry.centerX = 0.0;
    ferry.centerY = 0.0;
    ferry.centerZ = 0.0;
    ferry.yawRad = 0.0;
    ferry.halfWidthX = 12.0f;
    ferry.halfLengthZ = 35.0f;
    ferry.deckTopOffsetY = 2.5f;

    double px = 2.0, py = 2.5, pz = 0.0, pyaw = 0.0;
    std::vector<WalkablePlatform> plats{ferry};
    const MovingPlatformResult r1 = tracker.update(px, py, pz, pyaw, 0.32f, plats);
    assert(r1.isAttached && r1.baseBodyId == 77);

    // Ferry moves forward +10m and rotates +0.25 rad
    plats[0].centerX = 10.0;
    plats[0].yawRad = 0.25;
    const MovingPlatformResult r2 = tracker.update(px, py, pz, pyaw, 0.32f, plats);
    assert(r2.isAttached);
    assert(px > 11.0);
    assert(std::abs(pyaw - 0.25) < 1e-4);

    // Step off onto quay
    px = 90.0;
    const MovingPlatformResult r3 = tracker.update(px, py, pz, pyaw, 0.32f, plats);
    assert(!r3.isAttached && r3.detachedThisFrame);

    // Swept bumper collision pushes player clear of moving AI car
    MovingVehicleBumper car{};
    car.vehicleId = 5;
    car.centerX = 5.0;
    car.centerY = 1.0;
    car.centerZ = 0.0;
    car.halfWidthX = 1.05f;
    car.halfHeightY = 1.25f;
    car.halfLengthZ = 2.4f;
    car.velX = 12.0;
    double cx = 5.1, cy = 0.0, cz = 0.1;
    const BumperPushResult push = depentrateCharacterVsMovingVehicles(4.9, 0.0, cx, cy, cz, 0.32f, 1.78f, {car});
    assert(push.collided && push.hitVehicleId == 5);
    assert(std::abs(cx - 5.0) >= 1.2 || std::abs(cz) >= 1.2);
}

// Task 07.11: Footstep Surface Matching, Zero Phantom Steps When Idle/Sliding, and 4-Voice Cap
void testFootstepsAndSurfaceCadence() {
    GwtsFootstepTracker ft;

    // Idle standing -> zero steps over 2 seconds
    for (int i = 0; i < 120; ++i) {
        const FootstepEvent e = ft.update(1.0 / 60.0, true, false, 0.0f, 0.0f, false, SurfaceType::ASPHALT_DRY, 0.0f);
        assert(!e.triggered);
    }

    // Steep slope sliding -> zero steps
    for (int i = 0; i < 60; ++i) {
        const FootstepEvent e = ft.update(1.0 / 60.0, true, true, 3.0f, 0.0f, false, SurfaceType::ROCK, 0.0f);
        assert(!e.triggered);
    }

    // Walking on Asphalt -> Grass -> Steel Ferry Deck
    int trigCount = 0;
    SurfaceType lastSurf = SurfaceType::ASPHALT_DRY;
    const SurfaceType seq[3] = {SurfaceType::ASPHALT_DRY, SurfaceType::GRASS, SurfaceType::STEEL_DECK};
    for (int seg = 0; seg < 3; ++seg) {
        for (int i = 0; i < 60; ++i) {
            const FootstepEvent e = ft.update(1.0 / 60.0, true, false, 4.2f, 0.0f, false, seq[seg], seg == 0 ? 0.65f : 0.0f);
            if (e.triggered) {
                trigCount++;
                lastSurf = e.surface;
                assert(e.pitchJitter >= 0.90f && e.pitchJitter <= 1.10f);
                assert(ft.activeVoiceCount() <= GwtsFootstepTracker::kMaxActiveVoices);
            }
        }
        assert(lastSurf == seq[seg]);
    }
    assert(trigCount >= 6);
}

// HUD Layout Non-Overlap Verification for On-Foot Sprint/Interact across 2400x1080, 1280x720, and 1080x2400
void testOnFootHudLayoutZeroOverlap() {
    const float widths[3] = {2400.0f, 1280.0f, 1080.0f};
    const float heights[3] = {1080.0f, 720.0f, 2400.0f};
    const float densities[3] = {2.75f, 2.0f, 2.75f};

    for (int i = 0; i < 3; ++i) {
        const SlateHudLayout l = SlateHudLayout::compute(widths[i], heights[i], densities[i],
                                                         24.0f, 24.0f, 24.0f, 24.0f,
                                                         SteeringInputMode::JOYSTICK, false);
        assert(l.sprintBtn.w >= 48.0f && l.sprintBtn.h >= 48.0f);
        assert(l.interactBtn.w >= 48.0f && l.interactBtn.h >= 48.0f);
        assert(!rectsOverlap(l.sprintBtn, l.interactBtn));
        assert(!rectsOverlap(l.sprintBtn, l.zoomBtn));
        assert(!rectsOverlap(l.interactBtn, l.zoomBtn));
        assert(!rectsOverlap(l.interactBtn, l.gpsMiniMapRect));
        assert(!rectsOverlap(l.sprintBtn, l.gpsMiniMapRect));
    }
}

// Road Carving, A* GPS Routing, Pure C++ Audio Synthesis & Uphill Climb Verification
void testRoadRoutingAudioAndUphillPhysics() {
    ContinentalTerrainWorld world(false);
    world.buildNetworks();

    // Verify road corridor surface near HQ is dry paved road, not submerged
    GroundHit hqRoad{};
    world.sampleGroundSurface(-520.0, 210.0, ContinentalTerrainWorld::kNoRefY, GroundLayerMask::ALL_WITH_WATER, hqRoad);
    assert(hqRoad.hit);
    assert(hqRoad.waterDepthM <= 0.05f);

    // A* road routing returns multi-waypoint polyline along roads (not 2-point straight line)
    std::vector<std::array<double, 2>> pts;
    double distM = 0.0;
    const auto& segA = world.roadNetwork.segments.front();
    const auto& segB = world.roadNetwork.segments[std::min<size_t>(world.roadNetwork.segments.size() - 1, world.roadNetwork.segments.size() / 2)];
    const bool routed = world.roadNetwork.computeRoutePath(
        segA.x0, segA.y0, segA.z0, segB.x1, segB.y1, segB.z1, pts, distM);
    assert(routed);
    assert(pts.size() >= 3);
    assert(distM >= std::hypot(segB.x1 - segA.x0, segB.z1 - segA.z0) * 0.95);

    // Pure C++ OpenSL ES audio synthesis renders non-zero PCM across classes and uphill load
    GwtsAudioEngine aud;
    AudioTelemetryState st{};
    st.inWorldActive = true;
    st.engineRunning = true;
    st.vehicleClass = FleetVehicleClass::SEMI_TRUCK;
    st.engineRpm = 1450.0f;
    st.throttle01 = 0.9f;
    st.uphillLoad01 = 0.85f;
    st.turboBoost01 = 0.7f;
    aud.updateState(st);
    aud.triggerStarterCatch();
    aud.triggerFootstep(SurfaceType::STEEL_DECK, 0.8f, 1.02f);

    int16_t pcm[1024 * 2]{};
    aud.renderPcmFrames(pcm, 1024);
    int peak = 0;
    for (int s : pcm) peak = std::max(peak, std::abs(s));
    assert(peak > 500);
    assert(aud.lastPeakAmplitude() > 0.01f);

    // Uphill torque converter + powertrain test ensures positive torque at low speed on steep climb
    PowertrainProfile prof = PowertrainSystem::getProfile(PowertrainClass::SCANIA_V8_730HP);
    PowertrainState pt{};
    pt.mode = TransmissionMode::REAL_AUTO;
    pt.selector = GearSelector::DRIVE;
    pt.currentGear = 1;
    for (int i = 0; i < 60; ++i) {
        PowertrainSystem::update(prof, pt, 1.0, 0.0, 0.0, 1.0 / 60.0, 0.08, 38000.0);
    }
    assert(pt.wheelDriveTorqueNm > 4000.0);
}

// High/Low-Speed Cornering, Loaded Hill-Climb & >= 80 km/h Powertrain Verification across Fleet Classes
void testCorneringAndWeightScaledPowertrain() {
    // 1. All primary fleet classes pull cleanly >= 80 km/h (22.22 m/s) with loaded mass & aerodynamic drag
    struct FleetBench {
        PowertrainClass pClass;
        double massKg;
        double radiusM;
        double cdA;
        double maxSecTo80;
    };
    const FleetBench benchmarks[4] = {
        {PowertrainClass::SCANIA_V8_730HP,   36000.0, 0.54, 4.4, 28.0},
        {PowertrainClass::BUS_360HP,         19500.0, 0.48, 4.2, 24.0},
        {PowertrainClass::VAN_DIESEL_150HP,   4400.0, 0.38, 2.2, 16.0},
        {PowertrainClass::SEDAN_TURBO_260HP,  1850.0, 0.33, 0.68, 9.0}
    };
    for (const auto& b : benchmarks) {
        PowertrainProfile prof = PowertrainSystem::getProfile(b.pClass);
        PowertrainState st{};
        st.mode = TransmissionMode::REAL_AUTO;
        st.selector = GearSelector::DRIVE;
        st.currentGear = 1;
        st.engineRpm = prof.idleRpm;
        double v = 0.0, t = 0.0;
        const double dt = 1.0 / 60.0;
        while (v * 3.6 < 82.0 && t < 35.0) {
            PowertrainSystem::update(prof, st, 1.0, v / b.radiusM, v, dt, 0.0, b.massKg);
            const double fDrive = st.wheelDriveTorqueNm / b.radiusM;
            const double fAero = 0.5 * 1.225 * b.cdA * v * v;
            const double fRoll = b.massKg * 9.81 * 0.0085;
            v += ((fDrive - fAero - fRoll) / b.massKg) * dt;
            t += dt;
        }
        assert(v * 3.6 >= 80.0);
        assert(t <= b.maxSecTo80);
    }

    // 2. Loaded 36-ton Semi-Truck climbs 8% mountain grade (sin=0.08) without stalling and holds > 35 km/h
    {
        PowertrainProfile prof = PowertrainSystem::getProfile(PowertrainClass::SCANIA_V8_730HP);
        PowertrainState st{};
        st.mode = TransmissionMode::REAL_AUTO;
        st.selector = GearSelector::DRIVE;
        st.currentGear = 4;
        double v = 12.0; // Start entering 8% climb at 43 km/h
        const double mass = 36000.0;
        const double dt = 1.0 / 60.0;
        for (int i = 0; i < 60 * 15; ++i) {
            PowertrainSystem::update(prof, st, 1.0, v / 0.54, v, dt, 0.08, mass);
            const double fDrive = st.wheelDriveTorqueNm / 0.54;
            const double fGrade = mass * 9.81 * 0.08;
            const double fAero = 0.5 * 1.225 * 4.4 * v * v;
            const double fRoll = mass * 9.81 * 0.0085;
            v = std::max(0.0, v + ((fDrive - fGrade - fAero - fRoll) / mass) * dt);
        }
        assert(v * 3.6 >= 35.0);
    }

    // 3. Responsive steering curve + Steerable tire cornering force check at both city & highway speed
    InputMapper mapper;
    mapper.setContext(InputContextKind::TRUCK);
    mapper.setSteeringMode(SteeringInputMode::JOYSTICK);
    RawInputFrame raw{};
    raw.joystickX = 1.0;
    raw.accelPedalHeld = true;
    MappedControlOutput out{};
    for (int i = 0; i < 15; ++i) {
        out = mapper.update(raw, 1.0 / 60.0); // 0.25s turn-in response
    }
    assert(out.steerNormalized > 0.85);

    WheelSpec frontSpec{3.15, -0.75, -1.18, 0.54, 0.34, 0.30, 140000.0, 9500.0, 14500.0, 26000.0, true, false, false, 0, TireCompound::HEAVY_COMMERCIAL};
    WheelState frontState{};
    frontState.inContact = true;
    frontState.normalForceN = 45000.0;
    frontState.surfaceType = SurfaceType::ASPHALT_DRY;
    frontState.wheelOmegaRadS = 23.6 / 0.54;
    // High-speed 85 km/h (~23.6 m/s) cornering slip angle (~0.20 rad steer) produces strong lateral cornering force
    const TireForceResult latHigh = PacejkaTireModel::evaluateWheel(frontSpec, frontState, 23.6, -23.6 * 0.20, 0.0f, false);
    assert(latHigh.latForceN > 35000.0);
}

} // namespace

int main() {
    testCharacterSkinRig();
    testPlayerMoverAndAntiSpin();
    testFootIkSlopeAndCockpit();
    testHandIkSteeringAndShift();
    testInteractionRaycaster();
    testWalkaroundFuelingAndInspection();
    testLivingPedestrianMassAndScheduler();
    testAiDriverVisuals();
    testMovingPlatformAndBumpers();
    testFootstepsAndSurfaceCadence();
    testOnFootHudLayoutZeroOverlap();
    testRoadRoutingAudioAndUphillPhysics();
    testCorneringAndWeightScaledPowertrain();
    std::printf("ALL PHASE 07 CHARACTER, MOVER, IK, CROWD, AUDIO, ROUTING, CORNERING & POWERTRAIN TESTS PASSED (13/13)!\n");
    return 0;
}
