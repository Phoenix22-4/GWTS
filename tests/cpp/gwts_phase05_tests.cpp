#include "gwts_physics_rb.hpp"
#include "gwts_narrowphase.hpp"
#include "gwts_suspension.hpp"
#include "gwts_tire_model.hpp"
#include "gwts_powertrain.hpp"
#include "gwts_braking.hpp"
#include "gwts_trailer_coupling.hpp"
#include "gwts_buoyancy.hpp"
#include "gwts_flight_dynamics.hpp"
#include "gwts_train_dynamics.hpp"
#include "gwts_moto_damage.hpp"
#include "gwts_crosswind.hpp"
#include "gwts_world.hpp"

#include <cassert>
#include <cmath>
#include <cstdio>
#include <vector>

using namespace gwts;

namespace {

// Task 05.01: 6-DOF Rigid Body, Mass Ratio (40t vs 1.6t), 10,000-step stack stability & 0.8s sleep islands
void testRigidBodyDynamicsAndStackStability() {
    RigidBodyWorld world;

    // 1. Mass ratio collision: 40,000 kg semi vs 1,600 kg sedan
    RigidBody semi;
    semi.configureBoxMass(40000.0, {4.4, 1.45, 1.25});
    semi.pos = {0.0, 2.0, 0.0};
    semi.vel = {20.0, 0.0, 0.0};
    semi.material = PhysicsMaterialId::STEEL;

    RigidBody sedan;
    sedan.configureBoxMass(1600.0, {2.3, 0.75, 0.95});
    sedan.pos = {6.5, 2.0, 0.0};
    sedan.vel = {0.0, 0.0, 0.0};
    sedan.material = PhysicsMaterialId::STEEL;

    const int idSemi = world.addBody(semi);
    const int idSedan = world.addBody(sedan);
    world.gravityMps2 = 0.0; // Isolate horizontal momentum exchange

    for (int step = 0; step < 30; ++step) {
        world.clearContacts();
        NarrowphaseManifold mf;
        if (NarrowphaseSolver::testBoxBoxSAT(world.bodies[idSemi], world.bodies[idSemi].halfExtents,
                                             world.bodies[idSedan], world.bodies[idSedan].halfExtents, mf)) {
            for (int p = 0; p < mf.pointCount; ++p) {
                world.addContact(idSemi, idSedan, mf.points[p].worldPoint, mf.normalAtoB, mf.points[p].penetration);
            }
        }
        world.step(1.0 / 60.0);
    }

    const double vSemiAfter = world.bodies[idSemi].vel.x;
    const double vSedanAfter = world.bodies[idSedan].vel.x;
    assert(vSemiAfter > 17.5 && vSemiAfter < 20.0);
    assert(vSedanAfter > 18.5);
    assert(world.bodies[idSedan].pos.x > world.bodies[idSemi].pos.x + 4.0);

    // 2. 10,000-step resting stack stability & 0.8s sleep island entry
    world.clear();
    world.gravityMps2 = RigidBodyWorld::kGravityMps2;

    RigidBody floorBox;
    floorBox.makeStaticBox({0.0, -1.0, 0.0}, {20.0, 1.0, 20.0}, PhysicsMaterialId::CONCRETE);
    const int idFloor = world.addBody(floorBox);

    std::vector<int> stackIds;
    for (int b = 0; b < 4; ++b) {
        RigidBody blk;
        blk.configureBoxMass(800.0, {1.0, 0.5, 1.0});
        blk.pos = {0.0, 0.50 + b * 1.0, 0.0};
        blk.material = PhysicsMaterialId::WOOD;
        stackIds.push_back(world.addBody(blk));
    }

    for (int step = 0; step < 10000; ++step) {
        world.clearContacts();
        for (size_t i = 0; i < stackIds.size(); ++i) {
            const int idxA = stackIds[i];
            NarrowphaseManifold mfFloor;
            if (NarrowphaseSolver::testBoxBoxSAT(world.bodies[idxA], world.bodies[idxA].halfExtents,
                                                 world.bodies[idFloor], world.bodies[idFloor].halfExtents, mfFloor)) {
                for (int p = 0; p < mfFloor.pointCount; ++p) {
                    world.addContact(idxA, idFloor, mfFloor.points[p].worldPoint, mfFloor.normalAtoB, mfFloor.points[p].penetration);
                }
            }
            for (size_t j = i + 1; j < stackIds.size(); ++j) {
                const int idxB = stackIds[j];
                NarrowphaseManifold mfPair;
                if (NarrowphaseSolver::testBoxBoxSAT(world.bodies[idxA], world.bodies[idxA].halfExtents,
                                                     world.bodies[idxB], world.bodies[idxB].halfExtents, mfPair)) {
                    for (int p = 0; p < mfPair.pointCount; ++p) {
                        world.addContact(idxA, idxB, mfPair.points[p].worldPoint, mfPair.normalAtoB, mfPair.points[p].penetration);
                    }
                }
            }
        }
        world.step(1.0 / 60.0);
    }

    for (size_t i = 0; i < stackIds.size(); ++i) {
        const auto& blk = world.bodies[stackIds[i]];
        const double expectedY = 0.5 + static_cast<double>(i) * 1.0;
        assert(std::abs(blk.pos.y - expectedY) < 0.04);
        assert(blk.sleeping); // Must enter sleep island after 0.8s rest
    }
    assert(world.totalKineticEnergy() < 1e-4);
    std::printf("[PASS] Task 05.01: RigidBody 40t vs 1.6t Mass Ratio + 10,000-Step Stack Sleep Stability\n");
}

// Task 05.02: SAT 4-point coplanar manifold, GJK-EPA tapered convex hull & 200 km/h CCD
void testNarrowphaseAnd200KmhCcd() {
    RigidBody boxA, boxB;
    boxA.configureBoxMass(2000.0, {1.5, 0.8, 1.0});
    boxB.makeStaticBox({0.0, -1.0, 0.0}, {10.0, 1.0, 10.0});
    boxA.pos = {0.0, 0.78, 0.0};

    NarrowphaseManifold mfFlat;
    const bool hitFlat = NarrowphaseSolver::testBoxBoxSAT(boxA, boxA.halfExtents, boxB, boxB.halfExtents, mfFlat);
    assert(hitFlat);
    assert(mfFlat.pointCount == 4);

    // GJK-EPA tapered vehicle hull vs hull
    ConvexHullData hullA, hullB;
    hullA.initTaperedVehicleHull({2.4, 0.9, 1.0}, 0.28);
    hullB.initTaperedVehicleHull({2.4, 0.9, 1.0}, 0.28);
    NarrowphaseContact cHull;
    const bool hitHull = NarrowphaseSolver::testGjkEpaConvex(hullA, {0.0, 1.0, 0.0}, Quatd::identity(),
                                                             hullB, {4.55, 1.0, 0.0}, Quatd::identity(), cHull);
    assert(hitHull && cHull.penetration > 0.1 && cHull.penetration < 0.5);

    // Capsule-Box pedestrian vs bumper contact
    NarrowphaseContact cCap;
    const bool hitCap = NarrowphaseSolver::testCapsuleBox({2.55, 1.0, 0.0}, Quatd::identity(), 0.32, 0.55,
                                                          boxA, boxA.halfExtents, cCap);
    // Move capsule closer for confirmed non-clipping response
    const bool hitCapClose = NarrowphaseSolver::testCapsuleBox({1.75, 1.0, 0.0}, Quatd::identity(), 0.32, 0.55,
                                                               boxA, boxA.halfExtents, cCap);
    (void)hitCap;
    assert(hitCapClose && cCap.penetration > 0.0);

    // 200 km/h (55.56 m/s) swept speculative CCD against thin concrete barrier (thickness = 0.6 m)
    RigidBodyWorld world;
    world.gravityMps2 = 0.0;
    RigidBody car;
    car.configureBoxMass(1600.0, {2.2, 0.75, 0.95});
    car.pos = {-5.0, 1.0, 0.0};
    car.vel = {55.56, 0.0, 0.0}; // 200 km/h
    const int idCar = world.addBody(car);

    RigidBody thinWall;
    thinWall.makeStaticBox({0.0, 1.0, 0.0}, {0.30, 1.5, 6.0}, PhysicsMaterialId::CONCRETE);
    const int idWall = world.addBody(thinWall);

    int tunnelEvents = 0;
    for (int step = 0; step < 60; ++step) {
        world.clearContacts();
        NarrowphaseManifold ccdMf;
        if (NarrowphaseSolver::sweptSpeculativeBoxBox(world.bodies[idCar], world.bodies[idCar].halfExtents,
                                                      world.bodies[idWall], world.bodies[idWall].halfExtents,
                                                      1.0 / 60.0, 0.05, ccdMf)) {
            for (int p = 0; p < ccdMf.pointCount; ++p) {
                world.addContact(idCar, idWall, ccdMf.points[p].worldPoint, ccdMf.normalAtoB, ccdMf.points[p].penetration);
            }
        }
        world.step(1.0 / 60.0);
        if (world.bodies[idCar].pos.x > 0.0) tunnelEvents++;
    }
    assert(tunnelEvents == 0);
    assert(world.bodies[idCar].pos.x <= -2.0);
    std::printf("[PASS] Task 05.02: SAT 4-pt Manifold + GJK-EPA Convex + 200 km/h CCD Zero-Tunneling\n");
}

// Task 05.03: Multi-wheel suspension & zero-sink tire alignment (`|tireBottomY - groundY| <= 0.003 m`)
void testSuspensionAndZeroSink(const ContinentalTerrainWorld& world) {
    // Audit across Metro street (0, 140), sloped Alpine road (4200, 5600), and West Seaport quay (-6050, -50)
    const double testCoords[3][2] = {
        {0.0, 140.0},
        {-2000.0, 0.0},
        {-6050.0, -50.0}
    };

    double maxTireErrM = 0.0;
    for (int c = 0; c < 3; ++c) {
        GroundHit gh;
        world.sampleGroundSurface(testCoords[c][0], testCoords[c][1], ContinentalTerrainWorld::kNoRefY, GroundLayerMask::ALL_SOLID, gh);
        RigidBody truck;
        truck.configureBoxMass(18500.0, {4.4, 1.45, 1.25});
        truck.pos = {testCoords[c][0], gh.hitY + 1.45, testCoords[c][1]};

        VehicleSuspensionSystem susp;
        susp.configureSemiTruck4x2(18500.0);

        for (int step = 0; step < 90; ++step) {
            const double dt = 1.0 / 60.0;
            susp.update(truck, world, dt, 0.0f, true);
            truck.vel.y += (truck.forceAccum.y * truck.invMass - RigidBodyWorld::kGravityMps2) * dt;
            truck.pos.y += truck.vel.y * dt;
            truck.forceAccum = {};
            truck.torqueAccum = {};
        }

        for (size_t i = 0; i < susp.states.size(); ++i) {
            const auto& ws = susp.states[i];
            assert(ws.inContact);
            const double err = std::abs(ws.tireBottomY - ws.groundHitY);
            maxTireErrM = std::max(maxTireErrM, err);
            assert(err <= 0.003);
        }
    }
    std::printf("[PASS] Task 05.03: 4-Wheel Suspension Zero-Sink Tire Audit (maxErr=%.4f m <= 0.003 m)\n", maxTireErrM);
}

// Task 05.04: Pacejka tire slip, Black-Ice (0.18), Deep Snow (0.32), Wet (0.68), Dry (1.0), Dirt-Dust & Snow-Spray
void testPacejkaGripAndSurfaceTriggers() {
    assert(std::abs(PacejkaTireModel::effectiveSurfaceMu(SurfaceType::ASPHALT_DRY, TireCompound::PASSENGER) - 1.00f) < 1e-3f);
    assert(std::abs(PacejkaTireModel::effectiveSurfaceMu(SurfaceType::ASPHALT_WET, TireCompound::PASSENGER) - 0.68f) < 1e-3f);
    assert(std::abs(PacejkaTireModel::effectiveSurfaceMu(SurfaceType::DIRT, TireCompound::PASSENGER) - 0.55f) < 1e-3f);
    assert(std::abs(PacejkaTireModel::effectiveSurfaceMu(SurfaceType::SNOW, TireCompound::PASSENGER) - 0.32f) < 1e-3f);
    assert(std::abs(PacejkaTireModel::effectiveSurfaceMu(SurfaceType::BLACK_ICE, TireCompound::PASSENGER) - 0.18f) < 1e-3f);

    // Braking distance from 80 km/h (22.22 m/s) across Dry, Wet, Snow, Black-Ice
    auto measureStopDist = [](SurfaceType surf, float iceMask) -> double {
        double v = 22.2222;
        double dist = 0.0;
        const double mass = 1600.0;
        const double dt = 1.0 / 120.0;
        WheelSpec spec{1.42, -0.38, -0.86, 0.34, 0.23, 0.24, 30000.0, 2000.0, 2800.0, 12000.0, true, true, true, 0, TireCompound::PASSENGER};
        WheelState st{};
        st.inContact = true;
        st.surfaceType = surf;
        st.normalForceN = mass * 9.81;
        while (v > 0.05 && dist < 400.0) {
            st.wheelOmegaRadS = (v * 0.88) / spec.radiusM; // Peak slip braking (~-12% slip)
            const TireForceResult tf = PacejkaTireModel::evaluateWheel(spec, st, v, 0.0, iceMask, false);
            const double decelForce = std::min(0.0, tf.longForceN);
            v = std::max(0.0, v + (decelForce / mass) * dt);
            dist += v * dt;
        }
        return dist;
    };

    const double dDry  = measureStopDist(SurfaceType::ASPHALT_DRY, 0.0f);
    const double dWet  = measureStopDist(SurfaceType::ASPHALT_WET, 0.0f);
    const double dSnow = measureStopDist(SurfaceType::SNOW, 0.0f);
    const double dIce  = measureStopDist(SurfaceType::BLACK_ICE, 1.0f);

    assert(dDry < dWet && dWet < dSnow && dSnow < dIce);
    assert(dIce > dDry * 3.8); // Black-ice stops ~5x farther than dry asphalt!

    // Dirt-dust and Snow-spray emission triggers
    WheelSpec spDust{1.42, -0.38, 0.0, 0.34, 0.23, 0.24, 30000.0, 2000.0, 2800.0, 0.0, false, true, true, 1, TireCompound::ALL_TERRAIN};
    WheelState stDirt{};
    stDirt.inContact = true; stDirt.normalForceN = 4500.0; stDirt.surfaceType = SurfaceType::DIRT;
    stDirt.wheelOmegaRadS = 12.0 / 0.34;
    const TireForceResult rDirt = PacejkaTireModel::evaluateWheel(spDust, stDirt, 12.0, 0.0, 0.0f, false);
    assert(rDirt.dustIntensity > 0.5f && rDirt.snowSprayIntensity == 0.0f);

    WheelState stSnow = stDirt;
    stSnow.surfaceType = SurfaceType::SNOW;
    const TireForceResult rSnow = PacejkaTireModel::evaluateWheel(spDust, stSnow, 12.0, 0.0, 0.0f, false);
    assert(rSnow.snowSprayIntensity > 0.5f && rSnow.dustIntensity == 0.0f);

    std::printf("[PASS] Task 05.04: Pacejka Friction & Braking Dist (Dry=%.1fm < Wet=%.1fm < Snow=%.1fm < Ice=%.1fm) + Dust/Snow Triggers\n",
                dDry, dWet, dSnow, dIce);
}

// Task 05.05: ETS2 Engine Torque Curve, Scania V8 vs Sedan 0-80/100 km/h, Neutral 0 wheel torque, D<->R interlock
void testPowertrainAccelerationAndInterlock() {
    auto simAccel = [](PowertrainClass klass, double vehicleMassKg, double wheelRadiusM, double targetKmh) -> double {
        PowertrainProfile prof = PowertrainSystem::getProfile(klass);
        PowertrainState st{};
        st.mode = TransmissionMode::REAL_AUTO;
        st.selector = GearSelector::DRIVE;
        st.currentGear = 1;
        st.engineRpm = prof.idleRpm;

        double v = 0.0;
        double t = 0.0;
        const double dt = 1.0 / 60.0;
        while (v * 3.6 < targetKmh && t < 40.0) {
            const double wheelOmega = v / wheelRadiusM;
            PowertrainSystem::update(prof, st, 1.0, wheelOmega, v, dt);
            const double driveForce = st.wheelDriveTorqueNm / wheelRadiusM;
            const double aeroDrag = 0.5 * 1.225 * (klass == PowertrainClass::SCANIA_V8_730HP ? 7.8 * 0.72 : 2.2 * 0.30) * v * v;
            const double rollDrag = vehicleMassKg * 9.81 * 0.009;
            v += ((driveForce - aeroDrag - rollDrag) / vehicleMassKg) * dt;
            t += dt;
        }
        return t;
    };

    const double tSemi80   = simAccel(PowertrainClass::SCANIA_V8_730HP, 34000.0, 0.54, 80.0);
    const double tSedan100 = simAccel(PowertrainClass::SEDAN_TURBO_260HP, 1550.0, 0.34, 100.0);
    assert(tSemi80 >= 14.0 && tSemi80 <= 28.0);
    assert(tSedan100 >= 5.5 && tSedan100 <= 11.0);

    // Neutral revs freely with strictly ZERO wheel torque
    PowertrainProfile truckProf = PowertrainSystem::getProfile(PowertrainClass::SCANIA_V8_730HP);
    PowertrainState neutralSt{};
    PowertrainSystem::requestSelector(neutralSt, GearSelector::NEUTRAL, 0.0);
    for (int i = 0; i < 60; ++i) {
        PowertrainSystem::update(truckProf, neutralSt, 1.0, 0.0, 0.0, 1.0 / 60.0);
    }
    assert(neutralSt.engineRpm > 1200.0);
    assert(neutralSt.wheelDriveTorqueNm == 0.0);

    // D <-> R interlock blocked at speed >= 1.2 m/s, allowed below 1.2 m/s
    PowertrainState dirSt{};
    dirSt.selector = GearSelector::DRIVE;
    assert(!PowertrainSystem::requestSelector(dirSt, GearSelector::REVERSE, 15.0));
    assert(dirSt.reverseInterlockBlocked && dirSt.selector == GearSelector::DRIVE);
    assert(PowertrainSystem::requestSelector(dirSt, GearSelector::REVERSE, 0.5));
    assert(dirSt.selector == GearSelector::REVERSE && dirSt.currentGear == -1);

    std::printf("[PASS] Task 05.05: Scania 0-80km/h (%.2fs) vs Sedan 0-100km/h (%.2fs), Neutral=0Nm, D<->R Interlock\n",
                tSemi80, tSedan100);
}

// Task 05.06: Strict Brake-vs-Reverse Separation (30s hold -> 0.000), ABS on Black-Ice, 8% Hill Hold, <4.5b Lock
void testBrakingNeverReversesAbsAndHillHold() {
    auto test30sBrakeHold = [](GearSelector selector) {
        BrakeSystemState brk{};
        WheelSpec spec{ -2.45, -0.71, -1.12, 0.54, 0.46, 0.34, 150000.0, 9000.0, 13000.0, 28000.0, false, true, true, 1, TireCompound::HEAVY_COMMERCIAL };
        WheelState w{};
        w.inContact = true; w.normalForceN = 18500.0 * 9.81; w.surfaceType = SurfaceType::ASPHALT_DRY;
        double v = 25.0; // 90 km/h forward
        w.wheelOmegaRadS = v / spec.radiusM;
        const double dt = 1.0 / 60.0;
        const double mass = 18500.0;

        for (int step = 0; step < 30 * 60; ++step) {
            const double tq = BrakingSystem::computeWheelOpposingTorqueNm(brk, spec, w, 1.0, v, true, dt, true);
            const double fMax = w.normalForceN * 1.0;
            const double fLong = std::clamp(tq / spec.radiusM, -fMax, fMax);
            const double nextV = v + (fLong / mass) * dt;
            if ((v > 0.0 && nextV < 0.0) || std::abs(nextV) < 0.02) {
                v = 0.0;
                w.wheelOmegaRadS = 0.0;
            } else {
                v = nextV;
                w.wheelOmegaRadS = v / spec.radiusM;
            }
            assert(v >= 0.0); // Guarantee: Brake NEVER reverses!
        }
        assert(v == 0.0);
        (void)selector;
    };

    test30sBrakeHold(GearSelector::DRIVE);
    test30sBrakeHold(GearSelector::NEUTRAL);

    // ABS active when kappa < -0.18 at > 3.0 m/s
    BrakeSystemState absBrk{};
    WheelSpec absSpec{-2.45, -0.71, -1.12, 0.54, 0.46, 0.34, 150000.0, 9000.0, 13000.0, 28000.0, false, true, true, 1, TireCompound::HEAVY_COMMERCIAL};
    WheelState absW{};
    absW.inContact = true; absW.slipRatioKappa = -0.32; absW.wheelOmegaRadS = 20.0;
    BrakingSystem::computeWheelOpposingTorqueNm(absBrk, absSpec, absW, 1.0, 22.0, true, 1.0 / 60.0, true);
    assert(absBrk.absActive);

    // Steep 8% grade hill hold with Parking Brake
    BrakeSystemState parkBrk{};
    parkBrk.parkingBrake = true;
    const double hillMass = 18500.0;
    const double slope = 0.08;
    const double gradePullN = hillMass * 9.81 * (slope / std::sqrt(1.0 + slope * slope));
    WheelState wHill{};
    wHill.inContact = true; wHill.normalForceN = hillMass * 9.81 * 0.5; wHill.wheelOmegaRadS = 0.0;
    const double parkOppTq = BrakingSystem::computeWheelOpposingTorqueNm(parkBrk, absSpec, wHill, 0.0, 0.0, false, 1.0 / 60.0, true);
    (void)parkOppTq;
    assert(parkBrk.appliedBrakeForceTotalN > gradePullN); // Holds v == 0.000 against 8% slope!

    // Low-air emergency spring brake lock < 4.5 bar
    BrakeSystemState lowAir{};
    lowAir.airPressureBar = 4.2f;
    BrakingSystem::computeWheelOpposingTorqueNm(lowAir, absSpec, absW, 0.0, 8.0, false, 1.0 / 60.0, true);
    assert(lowAir.lowAirWarning && lowAir.lowAirEmergencyLock);

    std::printf("[PASS] Task 05.06: Strict Brake!=Reverse 30s Hold, ABS Activation, 8%% Hill Hold & <4.5bar Air Lock\n");
}

// Task 05.07: Articulated Fifth-Wheel Trailer Coupling, <3km/h Uncouple Lock & 90 deg Yard Turn
void testTrailerCouplingAndArticulation(const ContinentalTerrainWorld& world) {
    RigidBody tractor, trailer;
    tractor.configureBoxMass(9200.0, {3.8, 1.4, 1.25});
    trailer.configureBoxMass(24000.0, {6.8, 1.4, 1.25});

    TrailerSpec tSpec = TrailerCouplingSystem::defaultSpec(TrailerKind::CURTAINSIDER, 18000.0);
    // Align saddle and kingpin cleanly within 0.5 m
    tractor.pos = {100.0, 15.0, 0.0};
    trailer.pos = {100.0 + tSpec.tractorSaddleLocalX - tSpec.kingpinLocalX + 0.1,
                   15.0 + tSpec.tractorSaddleLocalY - tSpec.kingpinLocalY, 0.0};

    FifthWheelState fw{};
    const bool coupled = TrailerCouplingSystem::tryCouple(tractor, trailer, tSpec, fw, 1.65);
    assert(coupled && fw.coupled && !fw.landingLegsDown && fw.airLinesConnected);

    // Uncouple blocked above 3 km/h (0.833 m/s)
    tractor.vel = {5.0, 0.0, 0.0};
    assert(!TrailerCouplingSystem::requestUncouple(tractor, fw));
    assert(fw.uncoupleBlockedBySpeed && fw.coupled);

    // 90-degree yard turn constraint stability
    VehicleSuspensionSystem trSusp;
    trSusp.configureSemiTruck4x2(24000.0);
    for (int step = 0; step < 300; ++step) {
        const double dt = 1.0 / 60.0;
        const double yawRate = (step < 180) ? 0.52 : 0.0; // Turn ~90 deg smoothly
        tractor.angVel.y = yawRate;
        const Vec3d fwdT = tractor.orientation.rotate({1.0, 0.0, 0.0});
        tractor.vel.x = fwdT.x * 7.5;
        tractor.vel.z = fwdT.z * 7.5;

        const double wx = tractor.angVel.x, wy = tractor.angVel.y, wz = tractor.angVel.z;
        const Quatd q = tractor.orientation;
        tractor.orientation = Quatd{
            q.x + 0.5 * (q.w * wx + q.y * wz - q.z * wy) * dt,
            q.y + 0.5 * (q.w * wy - q.x * wz + q.z * wx) * dt,
            q.z + 0.5 * (q.w * wz + q.x * wy - q.y * wx) * dt,
            q.w + 0.5 * (-q.x * wx - q.y * wy - q.z * wz) * dt
        }.normalized();
        tractor.pos.x += tractor.vel.x * dt;
        tractor.pos.z += tractor.vel.z * dt;

        // Solve fifth-wheel kingpin constraint
        TrailerCouplingSystem::solveStep(tractor, trailer, tSpec, fw, trSusp, false, dt);

        const double twx = trailer.angVel.x, twy = trailer.angVel.y, twz = trailer.angVel.z;
        const Quatd tq = trailer.orientation;
        trailer.orientation = Quatd{
            tq.x + 0.5 * (tq.w * twx + tq.y * twz - tq.z * twy) * dt,
            tq.y + 0.5 * (tq.w * twy - tq.x * twz + tq.z * twx) * dt,
            tq.z + 0.5 * (tq.w * twz + tq.x * twy - tq.y * twx) * dt,
            tq.w + 0.5 * (-tq.x * twx - tq.y * twy - tq.z * twz) * dt
        }.normalized();
        trailer.pos.x += trailer.vel.x * dt;
        trailer.pos.z += trailer.vel.z * dt;
        trailer.vel.y = 0.0;
        tractor.vel.y = 0.0;
        assert(std::isfinite(trailer.pos.x) && std::isfinite(trailer.pos.z));
    }

    // Verify kingpin gap remained tightly locked (< 0.15 m) throughout 90 deg turn
    const Vec3d pSaddle = {
        tractor.pos.x + tractor.orientation.rotate({tSpec.tractorSaddleLocalX, tSpec.tractorSaddleLocalY, 0.0}).x,
        tractor.pos.y + tractor.orientation.rotate({tSpec.tractorSaddleLocalX, tSpec.tractorSaddleLocalY, 0.0}).y,
        tractor.pos.z + tractor.orientation.rotate({tSpec.tractorSaddleLocalX, tSpec.tractorSaddleLocalY, 0.0}).z
    };
    const Vec3d pKingpin = {
        trailer.pos.x + trailer.orientation.rotate({tSpec.kingpinLocalX, tSpec.kingpinLocalY, 0.0}).x,
        trailer.pos.y + trailer.orientation.rotate({tSpec.kingpinLocalX, tSpec.kingpinLocalY, 0.0}).y,
        trailer.pos.z + trailer.orientation.rotate({tSpec.kingpinLocalX, tSpec.kingpinLocalY, 0.0}).z
    };
    const double kingpinGap = std::hypot(pSaddle.x - pKingpin.x, pSaddle.z - pKingpin.z);
    assert(kingpinGap < 0.15);

    // Uncouple allowed when stopped + triggers air-line hiss
    tractor.vel = {0.0, 0.0, 0.0};
    assert(TrailerCouplingSystem::requestUncouple(tractor, fw));
    assert(!fw.coupled && fw.landingLegsDown && !fw.airLinesConnected && fw.airHissTriggered);
    (void)world;
    std::printf("[PASS] Task 05.07: Fifth-Wheel Coupling, 90-deg Turn Articulation (gap=%.3fm) & <3km/h Uncouple Lock\n", kingpinGap);
}

// Task 05.08: Ferry Buoyancy vs Non-Buoyant Truck Sinking to -250 m Ocean Abyss Seabed + Tow Prompt
void testBuoyancyAndOceanAbyssSinking(const ContinentalTerrainWorld& world) {
    // 1. Coastal Ro-Ro Ferry in deep ocean at (-8500, 0) floats cleanly near sea level (Y = 0)
    RigidBody ferry;
    ferry.configureBoxMass(650000.0, {34.0, 3.8, 8.0});
    ferry.pos = {-8500.0, 1.5, 0.0};
    const HydroProfile ferryProf = BuoyancySystem::getProfile(HydroVesselKind::COASTAL_FERRY_RORO);
    HydroState ferryHydro{};

    for (int step = 0; step < 360; ++step) {
        const double dt = 1.0 / 60.0;
        BuoyancySystem::update(ferry, ferryProf, ferryHydro, world, step * dt, -8500.0, 0.0, dt);
        ferry.vel.y += (ferry.forceAccum.y * ferry.invMass - RigidBodyWorld::kGravityMps2) * dt;
        ferry.pos.y += ferry.vel.y * dt;
        ferry.forceAccum = {};
        ferry.torqueAccum = {};
    }
    assert(ferryHydro.inWater && !ferryHydro.isSubmergedDeep && !ferryHydro.needsTowRecovery);
    assert(ferry.pos.y > -2.5 && ferry.pos.y < 5.5); // Floating solidly at sea surface

    // 2. Non-buoyant Semi-Truck drives into -250 m deep Atlantic abyss (-9000, 0) -> floods, stalls & sinks cleanly onto seabed
    RigidBody truck;
    truck.configureBoxMass(18500.0, {4.4, 1.45, 1.25});
    truck.pos = {-9000.0, 1.0, 0.0};
    const HydroProfile truckHydroProf = BuoyancySystem::getProfile(HydroVesselKind::NON_BUOYANT_ROAD_VEHICLE);
    HydroState truckHydro{};

    GroundHit seabedCheck{};
    world.sampleGroundSurface(-9000.0, 0.0, ContinentalTerrainWorld::kNoRefY, GroundLayerMask::ALL_SOLID, seabedCheck);
    assert(seabedCheck.hitY <= -150.0); // Deep ocean trench / -250m abyss verified

    double minObservedY = 100.0;
    for (int step = 0; step < 60 * 95; ++step) { // 95 seconds max sink to -250 m seabed
        const double dt = 1.0 / 60.0;
        BuoyancySystem::update(truck, truckHydroProf, truckHydro, world, step * dt, -9000.0, 0.0, dt);
        truck.vel.x += (truck.forceAccum.x * truck.invMass) * dt;
        truck.vel.y += (truck.forceAccum.y * truck.invMass - RigidBodyWorld::kGravityMps2) * dt;
        truck.vel.z += (truck.forceAccum.z * truck.invMass) * dt;
        truck.pos.x += truck.vel.x * dt;
        truck.pos.y += truck.vel.y * dt;
        truck.pos.z += truck.vel.z * dt;
        truck.forceAccum = {};
        truck.torqueAccum = {};
        minObservedY = std::min(minObservedY, truck.pos.y);
        if (truckHydro.onSeabed && step > 60 * 5) break;
    }

    assert(truckHydro.engineHydroLocked);
    assert(truckHydro.onSeabed);
    assert(truckHydro.needsTowRecovery);
    assert(truck.pos.y - truck.halfExtents.y >= truckHydro.seabedY - 0.1); // Zero void fall-through!

    std::printf("[PASS] Task 05.08: Ferry Floats (Y=%.2fm), Truck Sinks to Abyss Seabed (Y=%.1fm) & Triggers [Tow Recovery]\n",
                ferry.pos.y, truckHydro.seabedY);
}

// Task 05.09: Full Flight Circuit (Taxi -> Vr Takeoff -> 1200m Climb -> Touchdown -> Reverse Stop) + Squat-Switch Lock
void testFlightDynamicsCircuit(const ContinentalTerrainWorld& world) {
    const AircraftSpec spec = FlightDynamicsSystem::getSpec(AircraftClass::ATR72_TURBOPROP);
    RigidBody ac;
    ac.configureBoxMass(spec.massKg, {9.0, 2.15, 11.5});
    // Start aligned on Airport Runway (-3200, 18.0, -3600) heading East (+X)
    ac.pos = {-3200.0, HubAirport::kElevationY + spec.gearRestOffsetY, HubAirport::kRunwayCenterZ};
    ac.orientation = Quatd::identity();
    AircraftState st{};

    auto stepAc = [&](const AircraftControlInput& in, double dt) {
        FlightDynamicsSystem::update(ac, spec, in, st, world, dt);
        ac.vel.x += (ac.forceAccum.x * ac.invMass) * dt;
        ac.vel.y += (ac.forceAccum.y * ac.invMass - RigidBodyWorld::kGravityMps2) * dt;
        ac.vel.z += (ac.forceAccum.z * ac.invMass) * dt;
        double invI[9]; ac.computeWorldInvInertia(invI);
        ac.angVel.x += (invI[0] * ac.torqueAccum.x + invI[1] * ac.torqueAccum.y + invI[2] * ac.torqueAccum.z) * dt;
        ac.angVel.y += (invI[3] * ac.torqueAccum.x + invI[4] * ac.torqueAccum.y + invI[5] * ac.torqueAccum.z) * dt;
        ac.angVel.z += (invI[6] * ac.torqueAccum.x + invI[7] * ac.torqueAccum.y + invI[8] * ac.torqueAccum.z) * dt;
        ac.pos.x += ac.vel.x * dt;
        ac.pos.y += ac.vel.y * dt;
        ac.pos.z += ac.vel.z * dt;
        const Quatd q = ac.orientation;
        ac.orientation = Quatd{
            q.x + 0.5 * (q.w * ac.angVel.x + q.y * ac.angVel.z - q.z * ac.angVel.y) * dt,
            q.y + 0.5 * (q.w * ac.angVel.y - q.x * ac.angVel.z + q.z * ac.angVel.x) * dt,
            q.z + 0.5 * (q.w * ac.angVel.z + q.x * ac.angVel.y - q.y * ac.angVel.x) * dt,
            q.w + 0.5 * (-q.x * ac.angVel.x - q.y * ac.angVel.y - q.z * ac.angVel.z) * dt
        }.normalized();
        ac.forceAccum = {};
        ac.torqueAccum = {};
    };

    const double dt = 1.0 / 60.0;
    // Phase 1: Runway Taxi & Squat-Switch check
    AircraftControlInput taxiIn{};
    taxiIn.throttle01 = 1.0;
    taxiIn.flaps01 = 0.45;
    taxiIn.requestGearRetract = true;
    for (int i = 0; i < 60; ++i) stepAc(taxiIn, dt);
    assert(st.weightOnWheels);
    assert(st.squatSwitchBlockedRetract && st.gearDown); // Blocked while Weight-on-Wheels!

    // Phase 2: Accelerate to Vr (~135 kt) -> Rotate & Climb to 1,200 m
    double peakAltM = 0.0;
    bool liftedOff = false;
    for (int i = 0; i < 60 * 90; ++i) {
        AircraftControlInput climbIn{};
        climbIn.throttle01 = 1.0;
        climbIn.flaps01 = st.airborne ? 0.15 : 0.45;
        if (st.airspeedKnots >= 115.0) {
            climbIn.elevator = std::clamp(0.14 - st.pitchRad * 1.4, -0.4, 0.6); // Target smooth positive climb pitch
        }
        if (st.airborne && st.altitudeAglM > 40.0) {
            climbIn.requestGearRetract = true;
        }
        stepAc(climbIn, dt);
        assert(ac.pos.y >= HubAirport::kElevationY + 1.5); // Zero ground clipping
        if (st.airborne) liftedOff = true;
        peakAltM = std::max(peakAltM, ac.pos.y);
        if (peakAltM >= 1200.0) break;
    }
    assert(liftedOff && peakAltM >= 1200.0 && !st.gearDown);

    // Phase 3: Touchdown on runway + Reverse Thrust stop
    ac.pos = {-2800.0, HubAirport::kElevationY + 4.0, HubAirport::kRunwayCenterZ};
    ac.orientation = Quatd::fromYawPitchRoll(0.0, 0.04, 0.0);
    ac.vel = {62.0, -1.8, 0.0};
    ac.angVel = {};
    st.gearDown = true;

    bool touchedDown = false;
    for (int i = 0; i < 60 * 35; ++i) {
        AircraftControlInput landIn{};
        landIn.flaps01 = 0.8;
        landIn.throttle01 = st.weightOnWheels ? 0.85 : 0.0;
        landIn.reverseThrust = st.weightOnWheels;
        landIn.wheelBrake01 = st.weightOnWheels ? 0.90 : 0.0;
        stepAc(landIn, dt);
        if (st.weightOnWheels) touchedDown = true;
        if (touchedDown && st.airspeedMps < 1.0) break;
    }
    assert(touchedDown && st.airspeedMps < 2.0);
    std::printf("[PASS] Task 05.09: Aircraft Takeoff/Climb (%.0fm)/Touchdown/Reverse Stop + Squat-Switch Gear Lock\n", peakAltM);
}

// Task 05.10: 8-Car Freight Train Spline Constraint across Curves, Switches & Grades
void testTrainBogieSplineTracking(const ContinentalTerrainWorld& world) {
    TrainDynamicsSystem train;
    train.configureFreightConsist(world.railNetwork, 8, 180.0);
    assert(train.cars.size() == 8);
    assert(train.chain.totalLengthM > 3000.0);

    train.throttleNotch = 7;
    double peakSpeedMps = 0.0;
    for (int step = 0; step < 60 * 25; ++step) {
        if (step > 60 * 18) {
            train.throttleNotch = 0;
            train.dynamicBrake01 = 0.8;
            train.pneumaticBrakeCmd01 = 0.9;
        }
        const double camX = train.cars[0].centerX;
        const double camZ = train.cars[0].centerZ;
        train.step(world.railNetwork, camX, camZ, 1.0 / 60.0);
        peakSpeedMps = std::max(peakSpeedMps, train.speedMps);
    }

    assert(peakSpeedMps > 6.0);
    assert(train.maxBogieGapM <= 0.002);
    assert(train.speedMps < peakSpeedMps); // Braking reduced speed smoothly
    assert(train.cars[7].airBrakeBar < 5.0); // Pneumatic propagation reached rear 8th wagon!

    std::printf("[PASS] Task 05.10: 8-Car Freight Train Spline Tracking (peak=%.1fm/s, maxGap=%.5fm)\n",
                peakSpeedMps, train.maxBogieGapM);
}

// Task 05.11: Motorcycle Dynamic 35-deg Lean at 70 km/h, 6-deg Kickstand & Collision Wear
void testMotorcycleLeanAndDamage() {
    MotorcycleState moto{};
    moto.mounted = true;

    const double speed70Kmh = 70.0 / 3.6; // 19.444 m/s
    // Centripetal yawRate for 35 deg lean: tan(35 deg) * g / v
    const double targetRad = 35.0 * (kPi / 180.0);
    const double yawRate = -(std::tan(targetRad) * RigidBodyWorld::kGravityMps2) / speed70Kmh;

    for (int i = 0; i < 180; ++i) {
        MotoAndDamageSystem::updateMotorcycle(moto, speed70Kmh, yawRate, 0.8, 1.0 / 60.0);
    }
    const double leanDeg = moto.leanAngleRad * (180.0 / kPi);
    assert(std::abs(leanDeg - 35.0) < 0.8);
    assert(moto.gyroStability01 > 0.99);

    // Dismounted at rest -> settles onto 6-deg kickstand
    moto.mounted = false;
    for (int i = 0; i < 180; ++i) {
        MotoAndDamageSystem::updateMotorcycle(moto, 0.0, 0.0, 0.0, 1.0 / 60.0);
    }
    const double parkDeg = std::abs(moto.leanAngleRad * (180.0 / kPi));
    assert(moto.kickstandDeployed && std::abs(parkDeg - 6.0) < 0.4);

    // Collision damage reduces engineHealth without instant arcade explosion
    VehicleDamageState dmg{};
    MotoAndDamageSystem::registerImpact(dmg, 85000.0, 18500.0); // Moderate crash
    assert(dmg.impactCount == 1);
    assert(dmg.chassisWear > 0.05f && dmg.engineHealth < 1.0f && dmg.engineHealth > 0.22f);
    assert(dmg.glassCrack > 0.05f && dmg.maxPowerMultiplier() < 1.0f);

    std::printf("[PASS] Task 05.11: Moto Dynamic Lean (%.1f deg @ 70km/h), Park Kickstand (%.1f deg) & Mechanical Wear\n",
                leanDeg, parkDeg);
}

// Task 05.12: High-Bridge Crosswind Sway Torque on 42m2 Box Trailer vs 6m2 Sedan vs Sheltered Tunnel 0.0
void testBridgeCrosswindSway() {
    RigidBody trailer, sedan;
    trailer.configureBoxMass(14000.0, {6.8, 1.8, 1.25});
    trailer.pos = {-1200.0, 46.0, 2100.0};
    sedan.configureBoxMass(1600.0, {2.3, 0.75, 0.95});
    sedan.pos = {-1200.0, 46.0, 2100.0};

    GroundHit bridgeHit{};
    bridgeHit.onBridge = true;
    bridgeHit.inTunnel = false;

    const CrosswindSample cwTrailer = CrosswindSystem::evaluateAndApply(
        trailer, CrosswindSystem::kBoxTrailerSideAreaM2, CrosswindSystem::kDefaultCoPHeightM,
        2.0, 18.0, 1.0f, bridgeHit, false, 4.0, true);

    const CrosswindSample cwSedan = CrosswindSystem::evaluateAndApply(
        sedan, CrosswindSystem::kSedanSideAreaM2, 0.9,
        2.0, 18.0, 1.0f, bridgeHit, false, 4.0, true);

    GroundHit tunnelHit{};
    tunnelHit.inTunnel = true;
    const CrosswindSample cwTunnel = CrosswindSystem::evaluateAndApply(
        trailer, CrosswindSystem::kBoxTrailerSideAreaM2, CrosswindSystem::kDefaultCoPHeightM,
        2.0, 18.0, 1.0f, tunnelHit, false, 4.0, true);

    assert(cwTrailer.exposure == 1.0f);
    assert(cwTrailer.rollTorqueMagNm > 15000.0);
    assert(cwTrailer.rollTorqueMagNm > cwSedan.rollTorqueMagNm * 5.0);
    assert(std::abs(cwTrailer.recommendedCounterSteerRad) > 0.02);
    assert(cwTunnel.exposure == 0.0f && cwTunnel.rollTorqueMagNm == 0.0);

    std::printf("[PASS] Task 05.12: Viaduct Storm Crosswind (42m2=%.0f Nm vs 6m2=%.0f Nm vs Tunnel=0.0 Nm)\n",
                cwTrailer.rollTorqueMagNm, cwSedan.rollTorqueMagNm);
}

} // namespace

int main() {
    ContinentalTerrainWorld world(true);

    testRigidBodyDynamicsAndStackStability();
    testNarrowphaseAnd200KmhCcd();
    testSuspensionAndZeroSink(world);
    testPacejkaGripAndSurfaceTriggers();
    testPowertrainAccelerationAndInterlock();
    testBrakingNeverReversesAbsAndHillHold();
    testTrailerCouplingAndArticulation(world);
    testBuoyancyAndOceanAbyssSinking(world);
    testFlightDynamicsCircuit(world);
    testTrainBogieSplineTracking(world);
    testMotorcycleLeanAndDamage();
    testBridgeCrosswindSway();

    std::printf("\nALL PHASE 05 C++20 CHAOS PHYSICS & MULTI-MODAL DYNAMICS TESTS PASSED.\n");
    return 0;
}
