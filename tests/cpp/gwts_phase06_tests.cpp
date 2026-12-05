#include "gwts_door_animator.hpp"
#include "gwts_entry_exit.hpp"
#include "gwts_input_context.hpp"
#include "gwts_slate_hud.hpp"
#include "gwts_career.hpp"
#include "gwts_class_truck.hpp"
#include "gwts_class_van.hpp"
#include "gwts_class_car.hpp"
#include "gwts_class_bus.hpp"
#include "gwts_class_moto.hpp"
#include "gwts_class_train.hpp"
#include "gwts_class_ship.hpp"
#include "gwts_class_plane.hpp"
#include "gwts_world.hpp"
#include "gwts_suspension.hpp"
#include "gwts_buoyancy.hpp"
#include "gwts_powertrain.hpp"
#include "gwts_wetness_fx.hpp"

#include <cassert>
#include <cmath>
#include <cstdio>
#include <vector>

using namespace gwts;

namespace {

constexpr FleetVehicleClass kAllFleetClasses[10] = {
    FleetVehicleClass::SEMI_TRUCK,
    FleetVehicleClass::BOX_TRAILER,
    FleetVehicleClass::DELIVERY_VAN,
    FleetVehicleClass::MINIVAN,
    FleetVehicleClass::EXECUTIVE_SEDAN,
    FleetVehicleClass::CITY_BUS,
    FleetVehicleClass::MOTORCYCLE,
    FleetVehicleClass::RAIL_TRAIN,
    FleetVehicleClass::FERRY_SHIP,
    FleetVehicleClass::AIRPLANE
};

constexpr FleetVehicleClass kDrivable9Classes[9] = {
    FleetVehicleClass::SEMI_TRUCK,
    FleetVehicleClass::DELIVERY_VAN,
    FleetVehicleClass::MINIVAN,
    FleetVehicleClass::EXECUTIVE_SEDAN,
    FleetVehicleClass::CITY_BUS,
    FleetVehicleClass::MOTORCYCLE,
    FleetVehicleClass::RAIL_TRAIN,
    FleetVehicleClass::FERRY_SHIP,
    FleetVehicleClass::AIRPLANE
};

// Task 06.01: Door, Ramp & Hatch Animation State Machine across all 10 fleet classes
void testDoorAnimatorAllClasses() {
    VehicleDoorAnimator anim;

    for (FleetVehicleClass cls : kAllFleetClasses) {
        anim.configureForClass(cls);
        assert(!anim.doors().empty());

        // Toggle every door open, advance 1.5s, verify local hinge matrix never detaches
        for (const auto& d : anim.doors()) {
            assert(anim.setDoorOpen(d.desc.id, true));
        }
        for (int s = 0; s < 180; ++s) {
            anim.update(0.0, 1.0 / 60.0, false);
        }
        for (const auto& d : anim.doors()) {
            assert(anim.isDoorOpen(d.desc.id, 0.90));
            float m[16]{};
            d.computeLocalMatrix(m);
            const double dx = m[12] - (d.desc.localHingePos.x + d.currentOffset.x);
            const double dy = m[13] - (d.desc.localHingePos.y + d.currentOffset.y);
            const double dz = m[14] - (d.desc.localHingePos.z + d.currentOffset.z);
            assert(std::abs(dx) < 1e-4 && std::abs(dy) < 1e-4 && std::abs(dz) < 1e-4);
        }

        // Toggle closed and verify return to 0
        anim.closeAllDoors();
        for (int s = 0; s < 180; ++s) {
            anim.update(0.0, 1.0 / 60.0, false);
        }
        for (const auto& d : anim.doors()) {
            assert(!anim.isDoorOpen(d.desc.id, 0.05));
            assert(std::abs(d.currentAngleDeg) < 0.05);
        }
    }

    // Cab door open at > 12 km/h triggers warning & auto-latches shut
    anim.configureForClass(FleetVehicleClass::SEMI_TRUCK);
    assert(anim.setDoorOpen("door_fl", true));
    for (int s = 0; s < 40; ++s) anim.update(0.0, 1.0 / 60.0, true);
    assert(anim.isAnyCabDoorOpen(0.5));

    anim.update(5.0, 1.0 / 60.0, true); // 18 km/h > 12 km/h
    assert(anim.openDoorSpeedWarning());
    for (int s = 0; s < 60; ++s) anim.update(5.0, 1.0 / 60.0, true);
    assert(!anim.isDoorOpen("door_fl", 0.05));

    // Sprinter van sliding door tracks outward (+Z) then backward (-X) along rail without clipping rear fender
    anim.configureForClass(FleetVehicleClass::DELIVERY_VAN);
    assert(anim.setDoorOpen("door_slide_r", true));
    for (int s = 0; s < 60; ++s) anim.update(0.0, 1.0 / 60.0, false);
    const DoorRuntimeState* slideDoor = anim.findDoor("door_slide_r");
    assert(slideDoor != nullptr);
    assert(slideDoor->currentOffset.z > 0.05);
    assert(slideDoor->currentOffset.x < -0.5);
}

// Task 06.02: 50-Cycle Climb-In / Step-Out Soak across all 9 drivable classes + obstacle fallback + zero vehicle spin
void testEntryExit50CycleSoak() {
    ContinentalTerrainWorld world;
    world.buildNetworks();

    VehicleDoorAnimator doors;
    VehicleEntryExitController ctrl;

    for (int cycle = 0; cycle < 50; ++cycle) {
        const FleetVehicleClass cls = kDrivable9Classes[cycle % 9];
        RigidBody veh;
        veh.configureBoxMass(4500.0, {3.0, 1.2, 1.1});
        veh.pos = {120.0 + (cycle % 5) * 18.0, 18.0, -40.0 + (cycle % 3) * 14.0};
        veh.orientation = Quatd::fromYawPitchRoll(0.35 * (cycle % 4), 0.0, 0.0);
        const Quatd origQ = veh.orientation;
        const Vec3d origPos = veh.pos;

        doors.configureForClass(cls);
        ctrl.resetSeated(cls, veh);
        assert(ctrl.isSeated());

        // Block left door on every 3rd cycle to verify automatic right-side fallback
        const bool blockLeft = (cycle % 3 == 1);
        ObstacleBlockedFn obsFn = [&](double wx, double /*wy*/, double wz, double /*rad*/) -> bool {
            if (!blockLeft) return false;
            const EntryAnchorSpec sp = VehicleEntryExitController::getAnchorSpec(cls);
            const Vec3d leftLocal{sp.leftGroundStand.x, 0.0, sp.leftGroundStand.z};
            const Vec3d wOff{wx - veh.pos.x, 0.0, wz - veh.pos.z};
            const Quatd invQ{-veh.orientation.x, -veh.orientation.y, -veh.orientation.z, veh.orientation.w};
            const Vec3d lPt = invQ.rotate(wOff);
            const double distLeft = std::hypot(lPt.x - leftLocal.x, lPt.z - leftLocal.z);
            return distLeft < 1.2;
        };

        assert(ctrl.beginDisembark(cls, veh, doors, world, obsFn));
        // Spamming disembark/climb-in while busy must debounce cleanly
        assert(!ctrl.beginDisembark(cls, veh, doors, world, obsFn));
        assert(!ctrl.beginClimbIn(cls, veh, doors, 0.0, 0.0, 0.0));

        for (int s = 0; s < 60; ++s) {
            ctrl.update(1.0 / 60.0, veh, doors);
            doors.update(0.0, 1.0 / 60.0, false);
        }
        assert(ctrl.isOnFoot());
        assert(ctrl.usedFallbackRightSide() == blockLeft);

        // Verify zero vehicle spin or teleport glitch during exit
        assert(std::abs(veh.orientation.x - origQ.x) < 1e-6);
        assert(std::abs(veh.orientation.y - origQ.y) < 1e-6);
        assert(std::abs(veh.orientation.z - origQ.z) < 1e-6);
        assert(std::abs(veh.orientation.w - origQ.w) < 1e-6);
        assert(std::abs(veh.pos.x - origPos.x) < 1e-6 && std::abs(veh.pos.z - origPos.z) < 1e-6);

        // Walk back / Climb in (3-stage ~1.4s sequence)
        const Vec3d footPos = ctrl.characterWorldPos();
        assert(ctrl.beginClimbIn(cls, veh, doors, footPos.x, footPos.y, footPos.z));
        assert(ctrl.isBusy());
        for (int s = 0; s < 100; ++s) {
            ctrl.update(1.0 / 60.0, veh, doors);
            doors.update(0.0, 1.0 / 60.0, false);
        }
        assert(ctrl.isSeated());
        assert(std::abs(veh.orientation.w - origQ.w) < 1e-6);
    }
}

// Task 06.03: Scania S730 Truck cold crank (0.9s), air pressure, cruise disengage on brake/retarder & 900-deg wheel
void testScaniaTruckCockpitSystems() {
    ScaniaTruckController truck;
    PowertrainState pt;
    BrakeSystemState brk;
    FifthWheelState fw;
    fw.coupled = true;

    truck.setColdStart();
    assert(truck.ignitionStage == TruckIgnitionStage::OFF);
    double thr = truck.stepSystems(1.0, 0.0, 0.0, 0.0, pt, brk, fw, 1.0 / 60.0);
    assert(thr == 0.0); // Engine off blocks throttle

    truck.toggleIgnitionKey();
    assert(truck.ignitionStage == TruckIgnitionStage::ACCESSORY_ON);
    truck.setStarterCrankHeld(true);
    for (int i = 0; i < 65; ++i) {
        truck.stepSystems(0.0, 0.0, 0.0, 0.0, pt, brk, fw, 1.0 / 60.0);
    }
    assert(truck.ignitionStage == TruckIgnitionStage::RUNNING);

    // Low air pressure (< 4.5 bar) enforces spring parking-brake emergency lock until charged
    brk.airPressureBar = 2.0f;
    brk.parkingBrake = false;
    thr = truck.stepSystems(1.0, 0.0, 0.0, 0.0, pt, brk, fw, 1.0 / 60.0);
    assert(brk.lowAirWarning && brk.lowAirEmergencyLock && brk.parkingBrake);

    brk.airPressureBar = 8.5f;
    brk.parkingBrake = false;
    brk.lowAirEmergencyLock = false;
    pt.engineRpm = 1450.0;
    pt.turboBoostBar = 1.8;
    thr = truck.stepSystems(0.8, 0.0, 1.0, 22.22, pt, brk, fw, 1.0 / 60.0); // 80 km/h, full right steer
    assert(thr > 0.7);
    assert(std::abs(truck.needles.steeringWheelDeg - 450.0f) < 1.0f); // 900 deg lock-to-lock (+/-450)

    // Cruise control engages at >= 30 km/h and disengages on brake OR retarder
    truck.pressCruiseSetOrPlus(80.0);
    assert(truck.cruiseActive);
    double ccThr = truck.stepSystems(0.0, 0.0, 0.0, 20.0, pt, brk, fw, 1.0 / 60.0);
    assert(ccThr > 0.0);

    truck.stepSystems(0.0, 0.35, 0.0, 20.0, pt, brk, fw, 1.0 / 60.0); // Brake tap
    assert(!truck.cruiseActive);

    truck.pressCruiseResume(78.0);
    assert(truck.cruiseActive);
    brk.retarderStage = 1;
    truck.stepSystems(0.0, 0.0, 0.0, 20.0, pt, brk, fw, 1.0 / 60.0); // Retarder disengages CC
    assert(!truck.cruiseActive);
}

// Task 06.04: Delivery Van & Minivan walk-in floor + rear-open cargo spill vs rear-closed security
void testVanCargoAndWalkableBay() {
    DeliveryVanController van;
    VehicleDoorAnimator doors;
    doors.configureForClass(FleetVehicleClass::DELIVERY_VAN);
    van.initParcels(4, false);

    // Closed doors -> bay not walkable & cargo culls cleanly
    assert(!van.isPointOnWalkableCargoFloor({-1.0, 0.65, 0.0}, doors));
    assert(van.shouldCullInteriorCargo(doors));

    // Hard acceleration with rear doors closed keeps all 4 parcels secured inside
    for (int i = 0; i < 120; ++i) {
        van.stepCargoPhysics(doors, 5.5, 1.0 / 60.0);
    }
    assert(van.spilledCount == 0);

    // Open rear doors & walk inside cargo bay
    van.toggleRearDoors(doors);
    for (int i = 0; i < 60; ++i) doors.update(0.0, 1.0 / 60.0, false);
    assert(van.isPointOnWalkableCargoFloor({-1.0, 0.65, 0.0}, doors));
    assert(!van.shouldCullInteriorCargo(doors));

    // Hard acceleration with rear doors open causes loose parcels to slide out & spill
    for (int i = 0; i < 180; ++i) {
        van.stepCargoPhysics(doors, 6.0, 1.0 / 60.0);
    }
    assert(van.spilledCount > 0);
}

// Task 06.05: Executive Sedan Eco/Normal/Sport, speed-sensitive steering & ESC yaw damping
void testExecutiveSedanDrivingAssist() {
    ExecutiveCarController car;
    VehicleDoorAnimator doors;
    doors.configureForClass(FleetVehicleClass::EXECUTIVE_SEDAN);
    PowertrainProfile prof = PowertrainSystem::getProfile(PowertrainClass::SEDAN_TURBO_260HP);

    car.setDriveMode(CarDriveMode::ECO);
    double outThrEco = 0.0, outSteerHigh = 0.0, escNm = 0.0;
    car.evaluateDrivingAssist(0.8, 1.0, 35.0, 0.0, 0.0, doors, prof, outThrEco, outSteerHigh, escNm);

    car.setDriveMode(CarDriveMode::SPORT);
    double outThrSport = 0.0, outSteerLow = 0.0;
    car.evaluateDrivingAssist(0.8, 1.0, 5.0, 0.0, 0.0, doors, prof, outThrSport, outSteerLow, escNm);

    assert(outThrSport > outThrEco);
    assert(outSteerHigh < outSteerLow); // Speed-sensitive steering reduces gain at highway speed

    // Excessive yaw/slip activates ESC counter-damping
    car.evaluateDrivingAssist(0.4, 0.2, 25.0, 0.95, 2.5, doors, prof, outThrSport, outSteerLow, escNm);
    assert(car.escIntervening);
    assert(escNm < 0.0); // Opposes positive yaw rate
}

// Task 06.06: City Bus 85mm suspension kneel, Stop-Brake door interlock & passenger boarding
void testCityBusKneelInterlockAndBoarding() {
    CityBusController bus;
    VehicleDoorAnimator doors;
    doors.configureForClass(FleetVehicleClass::CITY_BUS);
    VehicleSuspensionSystem susp;
    susp.configureSemiTruck4x2(15800.0);

    bus.waitingAtStopCount = 4;
    const int initialSeated = bus.seatedPassengerCount;
    const double initialRightRest = susp.specs[1].restLengthM;

    // Engage kneel at rest -> lowers right-side springs by 85 mm
    bus.toggleKneel(0.0);
    assert(bus.kneelEngaged);

    // Open passenger front door -> Stop Brake interlock locks throttle to 0 and boards waiting passengers
    bus.toggleFrontDoor(doors);
    for (int i = 0; i < 160; ++i) {
        doors.update(0.0, 1.0 / 60.0, false);
        double allowedThr = 1.0;
        bus.stepBusSystems(0.85, 0.0, true, doors, susp, allowedThr, 1.0 / 60.0);
        if (doors.isAnyCabDoorOpen(0.05) || doors.isDoorOpen("door_pass_front", 0.05)) {
            assert(allowedThr == 0.0);
        }
    }
    assert(bus.stopBrakeEngaged);
    assert(bus.doorInterlockBuzzer);
    assert(bus.seatedPassengerCount > initialSeated);
    assert(std::abs((initialRightRest - susp.specs[1].restLengthM) - CityBusController::kKneelDropM) < 0.01);

    // Close door -> interlock clears and allows Drive throttle
    bus.toggleFrontDoor(doors);
    for (int i = 0; i < 60; ++i) doors.update(0.0, 1.0 / 60.0, false);
    double allowedAfterClose = 0.0;
    bus.stepBusSystems(0.85, 0.0, false, doors, susp, allowedAfterClose, 1.0 / 60.0);
    assert(!bus.stopBrakeEngaged);
    assert(allowedAfterClose > 0.8);
}

// Task 06.07: Motorcycle -7 deg kickstand, lean & rain visor wipe
void testMotorcycleLeanKickstandAndVisor() {
    TourerMotoController moto;
    moto.setMounted(false);
    assert(moto.motoState.kickstandDeployed);
    for (int i = 0; i < 30; ++i) {
        moto.stepMoto(0.0, 0.0, 0.0, 0.0, 0.0, 0.0f, false, 1.0 / 60.0);
    }
    assert(moto.motoState.leanAngleRad < -0.10); // ~ -7 deg stand lean

    // Mount & accelerate -> kickstand auto-retracts and banks smoothly into turn
    moto.setMounted(true);
    for (int i = 0; i < 90; ++i) {
        moto.stepMoto(0.8, 0.0, 0.6, 18.0, 0.35, 0.8f, false, 1.0 / 60.0);
    }
    assert(!moto.motoState.kickstandDeployed);
    assert(std::abs(moto.motoState.leanAngleRad) > 0.15);
    assert(moto.visorDroplets01 > 0.1f);

    moto.triggerVisorWipe();
    assert(moto.visorDroplets01 < 0.01f);
}

// Task 06.08: Freight Train N0-N8, Reverser & Red Signal ETCS Emergency Penalty
void testFreightTrainAndEtcsPenalty() {
    ContinentalTerrainWorld world;
    world.buildNetworks();
    FreightTrainController train;
    train.configureOnWorld(world.railNetwork, 6, 180.0);
    assert(!train.consist.cars.empty());

    train.setReverser(TrainReverser::FORWARD);
    train.notchUp(); train.notchUp(); train.notchUp(); // N3 -> accel 1.0 raises to N8
    for (int i = 0; i < 600; ++i) {
        train.stepTrain(world.railNetwork, 1.0, 0.0, 0.0, 0.0, 1.0 / 60.0);
    }
    assert(train.consist.speedMps > 2.0);

    // Passing Red Signal ahead triggers ETCS emergency penalty
    const double curArc = train.consist.headArcSM;
    train.setRedSignalAhead(true, curArc - 1.0);
    train.stepTrain(world.railNetwork, 0.5, 0.0, 0.0, 0.0, 1.0 / 60.0);
    assert(train.etcsPenaltyActive);
    assert(train.autoAirBrake == TrainAirBrakeNotch::EMERGENCY);
}

// Task 06.09: Ro-Ro Ferry Ship — Deep-Water Ramp Guard + Scania Truck Chocked Across 2 km Sea Crossing
void testFerryShipScania2KmSeaCrossing() {
    ContinentalTerrainWorld world;
    world.buildNetworks();

    VehicleDoorAnimator shipDoors;
    shipDoors.configureForClass(FleetVehicleClass::FERRY_SHIP);
    FerryShipController ferry;

    // 1. Ramp blocked in deep open ocean (> 8 m depth)
    assert(!ferry.requestSternRampLower(true, 45.0, shipDoors));
    assert(ferry.rampBlockedAtSea);
    assert(!ferry.rampLowered);

    // Ramp lowers cleanly at shallow quay berth (<= 8 m depth)
    assert(ferry.requestSternRampLower(true, 5.5, shipDoors));
    assert(!ferry.rampBlockedAtSea);
    assert(ferry.rampLowered);
    assert(ferry.requestSternRampLower(false, 5.5, shipDoors)); // Raise ramp before sailing

    // 2. Place Ferry at Calais outer channel (-6400 m) heading West (-X) into deep open North Sea & park Scania truck on car deck
    RigidBody shipBody;
    shipBody.configureBoxMass(1200000.0, {38.0, 4.5, 8.5});
    shipBody.pos = {-6400.0, 1.2, 200.0}; // Open North Sea water
    shipBody.orientation = Quatd::fromYawPitchRoll(kPi, 0.0, 0.0);
    const HydroProfile hydroProf = BuoyancySystem::getProfile(HydroVesselKind::COASTAL_FERRY_RORO);
    HydroState hydro;

    RigidBody truckBody;
    truckBody.configureBoxMass(18500.0, {4.4, 1.45, 1.25});
    truckBody.pos = {-6405.0, 2.8, 200.5};
    truckBody.orientation = Quatd::fromYawPitchRoll(kPi, 0.0, 0.0);

    assert(ferry.isVehicleInsideCarDeck(shipBody, truckBody));
    ferry.lockVehicleChocks(shipBody, truckBody);
    assert(ferry.vehicleChockedOnDeck);

    const Quatd invInitQ{-shipBody.orientation.x, -shipBody.orientation.y, -shipBody.orientation.z, shipBody.orientation.w};
    const Vec3d initLocal = invInitQ.rotate({
        truckBody.pos.x - shipBody.pos.x,
        truckBody.pos.y - shipBody.pos.y,
        truckBody.pos.z - shipBody.pos.z
    });

    // Sail >= 2,000 m into open sea at FULL_AHEAD with gentle rudder steering
    double simT = 0.0;
    const Vec3d startShipPos = shipBody.pos;
    for (int step = 0; step < 15000; ++step) { // up to 250s @ 60Hz
        simT += 1.0 / 60.0;
        const double distSailed = std::hypot(shipBody.pos.x - startShipPos.x, shipBody.pos.z - startShipPos.z);
        if (distSailed >= 2050.0) break;
        ferry.stepShip(shipBody, hydroProf, hydro, world, simT,
                       1.0, 0.0, (step < 180 ? 0.08 : 0.0),
                       shipBody.pos.x, shipBody.pos.z, 1.0 / 60.0, &truckBody);
    }

    const double totalSailedM = std::hypot(shipBody.pos.x - startShipPos.x, shipBody.pos.z - startShipPos.z);
    assert(totalSailedM >= 2000.0);

    // Verify truck stayed locked on the ferry car deck with ZERO sliding (< 1 cm drift)
    const Quatd invFinalQ{-shipBody.orientation.x, -shipBody.orientation.y, -shipBody.orientation.z, shipBody.orientation.w};
    const Vec3d finalLocal = invFinalQ.rotate({
        truckBody.pos.x - shipBody.pos.x,
        truckBody.pos.y - shipBody.pos.y,
        truckBody.pos.z - shipBody.pos.z
    });
    assert(std::abs(finalLocal.x - initLocal.x) < 0.01);
    assert(std::abs(finalLocal.y - initLocal.y) < 0.01);
    assert(std::abs(finalLocal.z - initLocal.z) < 0.01);
    assert(!std::isnan(shipBody.pos.y) && shipBody.pos.y > -3.0);
}

// Task 06.10: Regional Turboprop Airplane takeoff -> climb -> stall recovery below 85 kt -> PFD telemetry
void testRegionalPlaneFlightAndStallRecovery() {
    ContinentalTerrainWorld world;
    world.buildNetworks();
    RegionalPlaneController plane;

    RigidBody acBody;
    acBody.configureBoxMass(19500.0, {11.2, 2.2, 1.5});
    acBody.pos = {HubAirport::kRunwayMinX + 80.0, HubAirport::kElevationY + 2.15, HubAirport::kRunwayCenterZ};
    acBody.orientation = Quatd::identity();
    plane.flightState.weightOnWheels = true;
    plane.flightState.gearDown = true;

    // Accelerate along 2.2km airport runway to Vr (~115-135 kt) and climb
    for (int i = 0; i < 1500; ++i) {
        const double pitch = (plane.pfd.airspeedKnots > 110.0) ? 0.45 : 0.0;
        plane.stepAirplane(acBody, world, 1.0, 0.0, 0.0, pitch, 1.0 / 60.0);
    }
    assert(plane.pfd.airspeedKnots > 90.0);
    assert(plane.flightState.airborne);
    assert(acBody.pos.y > HubAirport::kElevationY + 5.0);

    // Force slow airborne condition (< 85 kt) -> verify stall warning & automatic nose-down elevator recovery
    acBody.vel = {30.0, 0.0, 0.0}; // ~58 kt
    plane.stepAirplane(acBody, world, 0.0, 0.0, 0.0, 0.85, 1.0 / 60.0);
    plane.stepAirplane(acBody, world, 0.0, 0.0, 0.0, 0.85, 1.0 / 60.0);
    assert(plane.pfd.stallWarningActive);
    assert(plane.controlInput.elevator <= -0.45);
}

// Task 06.11 & SlateHudLayout: Input curves, strict pedal isolation, TILT/BTN/JOY switch, swap & zero HUD overlap
void testInputMapperAndSlateHudLayout() {
    // 1. Curve math: deadzone + sign(x) * |u|^nonLin * sensitivity
    ControlSettings s;
    s.deadzone = 0.10;
    s.steeringNonLinearity = 2.0;
    s.steeringSensitivity = 1.5;
    s.clamp();
    assert(InputMapper::evaluateSteeringCurve(0.05, s) == 0.0);
    assert(InputMapper::evaluateSteeringCurve(-0.09, s) == 0.0);
    const double posCurve = InputMapper::evaluateSteeringCurve(0.55, s); // u = (0.55 - 0.10)/0.90 = 0.5 -> 0.25 * 1.5 = 0.375
    assert(std::abs(posCurve - 0.375) < 1e-6);
    const double negCurve = InputMapper::evaluateSteeringCurve(-0.55, s);
    assert(std::abs(negCurve + 0.375) < 1e-6);

    // 2. Mode switching + Strict Brake-never-reverses/accelerates isolation + Auto-center
    InputMapper mapper;
    mapper.settingsMutable().steeringNonLinearity = 1.0;
    mapper.settingsMutable().steeringSensitivity = 1.0;
    mapper.settingsMutable().deadzone = 0.05;
    mapper.settingsMutable().autoCenterSpeed = 2.5;

    // Mode 1: JOYSTICK
    mapper.setSteeringMode(SteeringInputMode::JOYSTICK);
    RawInputFrame raw{};
    raw.joystickX = 0.8;
    raw.brakePedalHeld = true;
    raw.accelPedalHeld = false;
    MappedControlOutput out{};
    for (int i = 0; i < 30; ++i) out = mapper.update(raw, 1.0 / 60.0);
    assert(out.activeSteerMode == SteeringInputMode::JOYSTICK);
    assert(out.steerNormalized > 0.5);
    assert(out.brake01 > 0.8);
    assert(out.throttle01 == 0.0); // Strict isolation: brake never produces throttle

    // Release joystick -> auto-centers toward 0
    raw.joystickX = 0.0;
    raw.brakePedalHeld = false;
    raw.accelPedalHeld = true;
    for (int i = 0; i < 90; ++i) out = mapper.update(raw, 1.0 / 60.0);
    assert(std::abs(out.steerNormalized) < 0.05);
    assert(out.throttle01 > 0.8);
    assert(out.brake01 == 0.0);

    // Mode 2: BUTTONS
    mapper.setSteeringMode(SteeringInputMode::BUTTONS);
    raw = {};
    raw.leftSteerBtnHeld = true;
    for (int i = 0; i < 40; ++i) out = mapper.update(raw, 1.0 / 60.0);
    assert(out.activeSteerMode == SteeringInputMode::BUTTONS);
    assert(out.steerNormalized < -0.4);

    // Mode 3: TILT + Zero Calibration
    mapper.setSteeringMode(SteeringInputMode::TILT);
    mapper.calibrateTiltZero(0.12);
    raw = {};
    raw.tiltRollRad = 0.12; // calibrated rest angle -> zero steer!
    for (int i = 0; i < 30; ++i) out = mapper.update(raw, 1.0 / 60.0);
    assert(std::abs(out.steerNormalized) < 0.02);

    raw.tiltRollRad = 0.12 + 0.30; // +0.30 rad tilt right
    for (int i = 0; i < 30; ++i) out = mapper.update(raw, 1.0 / 60.0);
    assert(out.steerNormalized > 0.4);

    // 3. SlateHudLayout minimum sizing + zero overlapping rects on 2400x1080, 1280x720 & portrait 1080x2400 across modes & swap
    struct ResolutionSpec { float w, h, density; };
    const ResolutionSpec resolutions[3] = {
        {2400.0f, 1080.0f, 2.75f},
        {1280.0f,  720.0f, 2.00f},
        {1080.0f, 2400.0f, 2.75f}
    };
    const SteeringInputMode steerModes[3] = {
        SteeringInputMode::TILT,
        SteeringInputMode::BUTTONS,
        SteeringInputMode::JOYSTICK
    };

    for (const auto& res : resolutions) {
        for (SteeringInputMode sm : steerModes) {
            for (int swapInt = 0; swapInt < 2; ++swapInt) {
                const bool swap = (swapInt == 1);
                const SlateHudLayout l = SlateHudLayout::compute(res.w, res.h, res.density, 40.0f, 16.0f, 20.0f, 16.0f, sm, swap);
                const CareerHudRects cr = GwtsCareerSystem::computeLayout(l);

                const float min56 = 56.0f * l.scale;
                assert(l.accelPedalBtn.w >= min56 && l.accelPedalBtn.h >= min56);
                assert(l.brakePedalBtn.w >= min56 && l.brakePedalBtn.h >= min56);
                assert(l.settingsBtn.h >= 48.0f * l.scale - 0.1f);
                assert(l.fleetSwitchBtn.h >= 48.0f * l.scale - 0.1f);
                assert(l.enterExitBtn.h >= 48.0f * l.scale - 0.1f);
                assert(l.doorToggleBtn.h >= 48.0f * l.scale - 0.1f);
                assert(l.gaugeClusterRect.w >= 140.0f * l.scale && l.gaugeClusterRect.h >= 60.0f * l.scale);
                assert(l.gpsMiniMapRect.w >= 100.0f * l.scale && l.gpsMiniMapRect.h >= 48.0f * l.scale);
                assert(l.transModeBtn.w >= 48.0f * l.scale && l.gearDownBtn.w >= 40.0f * l.scale && l.gearUpBtn.w >= 40.0f * l.scale);
                assert(cr.engineStartBtn.w >= 20.0f * l.scale && cr.wiperQuickBtn.w >= 20.0f * l.scale);

                // Swap checks: by default accel/brake are on right half; swapped moves them to left half
                if (!swap) {
                    assert(l.accelPedalBtn.cx() > res.w * 0.5f);
                    assert(l.brakePedalBtn.cx() > res.w * 0.5f);
                } else {
                    assert(l.accelPedalBtn.cx() < res.w * 0.5f);
                    assert(l.brakePedalBtn.cx() < res.w * 0.5f);
                }

                // Collect all visible non-modal gameplay HUD buttons/widgets and verify zero pairwise overlaps
                std::vector<HudRect> activeRects = {
                    l.topLeftBadge, l.compassTape,
                    l.pauseBtn, l.fpsBtn, l.camBtn, l.settingsBtn, l.envBtn, l.statsBtn, l.mapBtn,
                    l.fleetSwitchBtn, l.enterExitBtn, l.doorToggleBtn, cr.showroomQuickBtn,
                    l.gpsMiniMapRect,
                    l.transModeBtn, l.gearDownBtn, l.gearUpBtn, l.gaugeClusterRect,
                    cr.blinkerLeftBtn, cr.hazardBtn, cr.blinkerRightBtn,
                    cr.engineStartBtn, cr.wiperQuickBtn, cr.lightsQuickBtn, cr.hornBtn,
                    l.accelPedalBtn, l.brakePedalBtn, l.gearBtn,
                    l.parkingBrakeBtn, l.retarderBtn, l.auxContextBtn1, l.zoomBtn
                };
                if (sm == SteeringInputMode::BUTTONS) {
                    activeRects.push_back(l.steerLeftBtn);
                    activeRects.push_back(l.steerRightBtn);
                } else if (sm == SteeringInputMode::TILT) {
                    activeRects.push_back(l.tiltCalibBtn);
                } else {
                    const HudRect stickBox{
                        l.stickRestX - l.stickOuterRadius,
                        l.stickRestY - l.stickOuterRadius,
                        l.stickOuterRadius * 2.0f,
                        l.stickOuterRadius * 2.0f
                    };
                    activeRects.push_back(stickBox);
                }

                for (size_t i = 0; i < activeRects.size(); ++i) {
                    for (size_t j = i + 1; j < activeRects.size(); ++j) {
                        assert(!activeRects[i].overlaps(activeRects[j], 1.0f));
                    }
                }

                // Settings panel internal pill non-overlap check
                std::vector<HudRect> modalRects = {
                    l.settingsSteerTiltBtn, l.settingsSteerBtnsBtn, l.settingsSteerJoyBtn,
                    l.settingsPedalSwapBtn, l.settingsInvertYBtn
                };
                for (int t = 0; t < 4; ++t) {
                    modalRects.push_back(l.settingsTabBtn[t]);
                }
                for (int r = 0; r < 4; ++r) {
                    modalRects.push_back(l.settingsMinusBtn[r]);
                    modalRects.push_back(l.settingsPlusBtn[r]);
                }
                for (size_t i = 0; i < modalRects.size(); ++i) {
                    assert(l.settingsPanel.contains(modalRects[i].x + 1.0f, modalRects[i].y + 1.0f));
                    assert(l.settingsPanel.contains(modalRects[i].x + modalRects[i].w - 1.0f, modalRects[i].y + modalRects[i].h - 1.0f));
                    for (size_t j = i + 1; j < modalRects.size(); ++j) {
                        assert(!modalRects[i].overlaps(modalRects[j], 0.5f));
                    }
                }

                // Cloud tab action buttons strictly contained inside settingsPanel and non-overlapping with tabs or each other
                std::vector<HudRect> cloudRects = {
                    l.settingsCloseBtn,
                    l.settingsTabBtn[0], l.settingsTabBtn[1], l.settingsTabBtn[2], l.settingsTabBtn[3],
                    l.settingsCloudSignInBtn, l.settingsCloudSyncBtn, l.settingsResetBtn
                };
                for (size_t i = 0; i < cloudRects.size(); ++i) {
                    assert(l.settingsPanel.contains(cloudRects[i].x + 1.0f, cloudRects[i].y + 1.0f));
                    assert(l.settingsPanel.contains(cloudRects[i].x + cloudRects[i].w - 1.0f, cloudRects[i].y + cloudRects[i].h - 1.0f));
                    for (size_t j = i + 1; j < cloudRects.size(); ++j) {
                        assert(!cloudRects[i].overlaps(cloudRects[j], 0.5f));
                    }
                }

                // Career HUD Home Hub, 29-key QWERTY, showroomQuickBtn non-overlap & Europe Map rects
                assert(cr.homeHubGoogleBtn.w > 40.0f && cr.homeHubGoogleBtn.h >= 24.0f);
                assert(cr.homeHubDriveBtn.w > 40.0f && cr.homeHubDriveBtn.h >= 30.0f);
                assert(!cr.homeHubGoogleBtn.overlaps(cr.homeHubDriveBtn, 1.0f));
                assert(!cr.showroomQuickBtn.overlaps(l.fleetSwitchBtn, 1.0f));
                for (int k = 0; k < 29; ++k) {
                    assert(cr.companyPanel.contains(cr.companyKeyBtn[k].x + 0.5f, cr.companyKeyBtn[k].y + 0.5f));
                    assert(cr.companyPanel.contains(cr.companyKeyBtn[k].x + cr.companyKeyBtn[k].w - 0.5f,
                                                    cr.companyKeyBtn[k].y + cr.companyKeyBtn[k].h - 0.5f));
                    assert(!cr.companyKeyBtn[k].overlaps(cr.setupBackBtn, 0.5f));
                    assert(!cr.companyKeyBtn[k].overlaps(cr.setupNextBtn, 0.5f));
                }
                for (int c = 0; c < GwtsCareerSystem::kEuropeCityCount; ++c) {
                    assert(cr.europeMapCityBtn[c].w >= 40.0f && cr.europeMapCityBtn[c].h >= 40.0f);
                }
            }
        }
    }
}

// Task 06.12: Career Ground-Only Showroom Filtering, Cloud Save JSON Round-Trip & Reset
void testCareerShowroomCloudSaveAndTabbedSettings() {
    GwtsCareerSystem career;
    assert(career.screenMode == CareerScreenMode::SPLASH_HOME);
    assert(GwtsCareerSystem::europeCities().size() == 11);

    // 1. Ground-only ALL_ROAD tab excludes FERRY_SHIP & AIRPLANE; AIR_SEA contains only those 2
    career.setShowroomFilter(ShowroomFilterTab::ALL_ROAD);
    const auto roadIdx = career.filteredShowroomIndices();
    assert(roadIdx.size() == 6);
    for (int32_t idx : roadIdx) {
        const FleetVehicleClass cls = career.catalog()[idx].vehicleClass;
        assert(cls != FleetVehicleClass::FERRY_SHIP && cls != FleetVehicleClass::AIRPLANE);
    }

    const int32_t startShowroom = career.showroomIndex;
    for (size_t k = 0; k < roadIdx.size(); ++k) {
        career.cycleShowroom(1);
        const FleetVehicleClass cls = career.catalog()[career.showroomIndex].vehicleClass;
        assert(cls != FleetVehicleClass::FERRY_SHIP && cls != FleetVehicleClass::AIRPLANE);
    }
    assert(career.showroomIndex == startShowroom);

    career.setShowroomFilter(ShowroomFilterTab::AIR_SEA);
    const auto airSeaIdx = career.filteredShowroomIndices();
    assert(airSeaIdx.size() == 2);
    for (int32_t idx : airSeaIdx) {
        const FleetVehicleClass cls = career.catalog()[idx].vehicleClass;
        assert(cls == FleetVehicleClass::FERRY_SHIP || cls == FleetVehicleClass::AIRPLANE);
    }

    // 2. Cloud save JSON round-trip
    career.companyFounded = true;
    career.driverName = "MARCUS VANE";
    career.driverAge = 34;
    career.driverCountry = "POLAND";
    career.hiringCompany = "VISTULA HAULAGE";
    career.companyName = "NORDIC EXPRESS";
    career.startingCityIndex = 9; // WARSAW EAST
    career.selectedEmblemId = 7;
    career.balanceEur = 245600;
    career.xp = 1380;
    career.level = 3;
    career.jobsCompleted = 4;
    career.markVehicleOwned(FleetVehicleClass::SEMI_TRUCK);
    career.markVehicleOwned(FleetVehicleClass::DELIVERY_VAN);

    const std::string savedJson = career.toSaveJson(
        5600.25, 42.50, -1800.75, 135.5,
        static_cast<int32_t>(FleetVehicleClass::SEMI_TRUCK),
        static_cast<int32_t>(SteeringInputMode::TILT),
        true, true, 1.35, 2, 1, 3,
        static_cast<int32_t>(TransmissionMode::MANUAL_12_SPLITTER)
    );

    GwtsCareerSystem restored;
    double wx = 0.0, wy = 0.0, wz = 0.0, yawDeg = 0.0, steerSens = 1.0;
    int32_t activeCls = -1, steerMode = 0, fpsMode = 0, camPass = 0, weatherPreset = 0, transModeOut = 0;
    bool pedalSwap = false, invertY = false;
    assert(restored.applySaveJson(savedJson, wx, wy, wz, yawDeg,
                                  activeCls, steerMode, pedalSwap, invertY, steerSens,
                                  fpsMode, camPass, weatherPreset, &transModeOut));

    assert(restored.companyFounded);
    assert(restored.driverName == "MARCUS VANE");
    assert(restored.driverAge == 34);
    assert(restored.driverCountry == "POLAND");
    assert(restored.companyName == "NORDIC EXPRESS");
    assert(restored.startingCityIndex == 9);
    assert(restored.selectedEmblemId == 7);
    assert(restored.balanceEur == 245600);
    assert(restored.xp == 1380);
    assert(restored.level == 3);
    assert(restored.jobsCompleted == 4);
    assert(restored.isVehicleOwned(FleetVehicleClass::SEMI_TRUCK));
    assert(restored.isVehicleOwned(FleetVehicleClass::DELIVERY_VAN));
    assert(!restored.isVehicleOwned(FleetVehicleClass::AIRPLANE));
    assert(std::abs(wx - 5600.25) < 0.01 && std::abs(wy - 42.50) < 0.01 && std::abs(wz - (-1800.75)) < 0.01);
    assert(std::abs(yawDeg - 135.5) < 0.1);
    assert(activeCls == static_cast<int32_t>(FleetVehicleClass::SEMI_TRUCK));
    assert(steerMode == static_cast<int32_t>(SteeringInputMode::TILT));
    assert(pedalSwap && invertY);
    assert(std::abs(steerSens - 1.35) < 0.01);
    assert(fpsMode == 2 && camPass == 1 && weatherPreset == 3);
    assert(transModeOut == static_cast<int32_t>(TransmissionMode::MANUAL_12_SPLITTER));

    // 3. Facility-tagged job offers generate dynamically for current starting city
    restored.startingCityIndex = 2; // LONDON DOCKS
    restored.generateOffers();
    assert(restored.jobOffers().size() == 5);
    for (const auto& job : restored.jobOffers()) {
        assert(std::string(job.originName) == "LONDON DOCKS");
        assert(std::string(job.destinationName) != "LONDON DOCKS");
        assert(job.facilityKind != nullptr && job.facilityKind[0] != '\0');
        assert(job.distanceKm >= 1.8f && job.payoutEur > 7500);
    }

    // 4. Reset Progress wipes founded company & owned vehicles cleanly
    restored.resetProgress();
    assert(!restored.companyFounded);
    assert(restored.balanceEur == 180000);
    assert(restored.ownedMask == 0);
    assert(restored.startingCityIndex == GwtsCareerSystem::kDefaultCityIndex);
    assert(restored.screenMode == CareerScreenMode::SPLASH_HOME);
}

// Tasks 06.06 & 06.07: All 11 Pan-European City Hubs dry/paved + Zero-Float/Zero-Sink Slope Wheel Grounding
void testEuropeanHubSpawnsAndSlopeGrounding() {
    ContinentalTerrainWorld world;
    world.buildNetworks();

    // Verify all 11 Pan-European hubs spawn on dry paved road corridors above water
    const auto& cities = GwtsCareerSystem::europeCities();
    for (int i = 0; i < GwtsCareerSystem::kEuropeCityCount; ++i) {
        const auto& c = cities[i];
        GroundHit gh{};
        world.sampleGroundSurface(c.worldX, c.worldZ, 1200.0, GroundLayerMask::ALL_SOLID, gh);
        assert(gh.hit);
        assert(gh.waterDepthM <= 0.01f);
        assert(gh.surfaceType == SurfaceType::ASPHALT_DRY || gh.surfaceType == SurfaceType::CONCRETE || gh.surfaceType == SurfaceType::COBBLESTONE);
        assert(gh.hitY > 2.0);
    }

    // Verify tireBottomY kisses sloped asphalt road surface without floating or sinking on an inclined bridge ramp
    // Metro West Viaduct approach ramp climbs smoothly along +X around (-1450, 200)
    GroundHit rampGh{};
    world.sampleGroundSurface(-1450.0, 200.0, 250.0, GroundLayerMask::ALL_SOLID, rampGh);
    assert(rampGh.hit);

    RigidBody truckBody;
    truckBody.configureBoxMass(18500.0, {4.4, 1.45, 1.25});
    truckBody.pos = {-1450.0, rampGh.hitY + 1.45, 200.0};
    truckBody.orientation = Quatd::identity();

    VehicleSuspensionSystem susp;
    susp.configureSemiTruck4x2(18500.0);
    for (int step = 0; step < 240; ++step) {
        truckBody.forceAccum = {};
        truckBody.torqueAccum = {};
        susp.update(truckBody, world, 1.0 / 60.0, 0.0f, true);
        truckBody.vel.y += (truckBody.forceAccum.y * truckBody.invMass - RigidBodyWorld::kGravityMps2) * (1.0 / 60.0);
        truckBody.vel.y *= 0.92;
        truckBody.pos.y += truckBody.vel.y * (1.0 / 60.0);

        double invI[9];
        truckBody.computeWorldInvInertia(invI);
        truckBody.angVel.z += (invI[6] * truckBody.torqueAccum.x + invI[7] * truckBody.torqueAccum.y + invI[8] * truckBody.torqueAccum.z) * (1.0 / 60.0);
        truckBody.angVel.z *= 0.90;
        const Quatd dq = Quatd::fromYawPitchRoll(0.0, 0.0, truckBody.angVel.z * (1.0 / 60.0));
        truckBody.orientation = (truckBody.orientation * dq).normalized();
    }

    int groundedCount = 0;
    for (const auto& ws : susp.states) {
        if (ws.inContact) {
            groundedCount++;
            assert(std::abs(ws.tireBottomY - ws.groundHitY) <= 0.003);
        }
    }
    assert(groundedCount >= 4);
}

// Phase 07/HUD+Controls: Class-gated Transmissions, Dry/Wet Wiper Sweep, and GPS Road Spatial Query
void testTransmissionsWipersAndGpsQuery() {
    // 1. Truck & Bus exclude SIMPLE_AUTO; Car, Van & Moto allow all 4 modes
    assert(!PowertrainSystem::isTransmissionAllowed(PowertrainClass::SCANIA_V8_730HP, TransmissionMode::SIMPLE_AUTO));
    assert(!PowertrainSystem::isTransmissionAllowed(PowertrainClass::BUS_360HP, TransmissionMode::SIMPLE_AUTO));
    assert(PowertrainSystem::sanitizeModeForClass(PowertrainClass::SCANIA_V8_730HP, TransmissionMode::SIMPLE_AUTO) == TransmissionMode::REAL_AUTO);
    assert(PowertrainSystem::sanitizeModeForClass(PowertrainClass::BUS_360HP, TransmissionMode::SIMPLE_AUTO) == TransmissionMode::REAL_AUTO);

    TransmissionMode m = TransmissionMode::REAL_AUTO;
    m = PowertrainSystem::cycleModeForClass(PowertrainClass::SCANIA_V8_730HP, m);
    assert(m == TransmissionMode::SEQUENTIAL);
    m = PowertrainSystem::cycleModeForClass(PowertrainClass::SCANIA_V8_730HP, m);
    assert(m == TransmissionMode::MANUAL_12_SPLITTER);
    m = PowertrainSystem::cycleModeForClass(PowertrainClass::SCANIA_V8_730HP, m);
    assert(m == TransmissionMode::REAL_AUTO);

    for (PowertrainClass pc : {PowertrainClass::SEDAN_TURBO_260HP, PowertrainClass::VAN_DIESEL_150HP, PowertrainClass::MOTO_140HP}) {
        assert(PowertrainSystem::isTransmissionAllowed(pc, TransmissionMode::SIMPLE_AUTO));
        assert(PowertrainSystem::cycleModeForClass(pc, TransmissionMode::REAL_AUTO) == TransmissionMode::SIMPLE_AUTO);
        assert(PowertrainSystem::cycleModeForClass(pc, TransmissionMode::SIMPLE_AUTO) == TransmissionMode::SEQUENTIAL);
    }

    // 2. MANUAL_12_SPLITTER holds gear under throttle/high RPM without auto-upshift; REAL_AUTO upshifts
    const PowertrainProfile truckProf = PowertrainSystem::getProfile(PowertrainClass::SCANIA_V8_730HP);
    PowertrainState manualSt{};
    manualSt.mode = TransmissionMode::MANUAL_12_SPLITTER;
    manualSt.selector = GearSelector::DRIVE;
    manualSt.currentGear = 2;
    manualSt.engineRpm = 2050.0;
    for (int i = 0; i < 60; ++i) {
        PowertrainSystem::update(truckProf, manualSt, 1.0, 26.0, 14.0, 1.0 / 60.0);
    }
    assert(manualSt.currentGear == 2);
    PowertrainSystem::shiftUp(manualSt, truckProf);
    assert(manualSt.currentGear == 3);
    PowertrainSystem::shiftDown(manualSt, truckProf);
    assert(manualSt.currentGear == 2);

    PowertrainState autoSt{};
    autoSt.mode = TransmissionMode::REAL_AUTO;
    autoSt.selector = GearSelector::DRIVE;
    autoSt.currentGear = 2;
    autoSt.engineRpm = 2050.0;
    for (int i = 0; i < 60; ++i) {
        PowertrainSystem::update(truckProf, autoSt, 0.9, 26.0, 14.0, 1.0 / 60.0);
    }
    assert(autoSt.currentGear > 2);

    // 3. Dry & wet wiper sweep across OFF -> INTERMITTENT -> SLOW -> FAST
    WetnessAndWiperSystem wipers;
    wipers.setWiperMode(WiperMode::SLOW);
    float minAng = 10.0f, maxAng = -10.0f;
    for (int i = 0; i < 120; ++i) {
        wipers.update(1.0 / 60.0, 0.0f, 0.0f); // dry windshield
        minAng = std::min(minAng, wipers.wiperAngleRad());
        maxAng = std::max(maxAng, wipers.wiperAngleRad());
    }
    assert(minAng < 0.20f && maxAng > 1.45f);

    wipers.setWiperMode(WiperMode::FAST);
    for (int i = 0; i < 45; ++i) wipers.update(1.0 / 60.0, 0.8f, 0.9f);
    assert(wipers.wiperAngleRad() >= 0.08f && wipers.wiperAngleRad() <= 1.64f);

    wipers.setWiperMode(WiperMode::OFF);
    for (int i = 0; i < 120; ++i) wipers.update(1.0 / 60.0, 0.0f, 0.0f);
    assert(std::abs(wipers.wiperAngleRad() - 0.08f) < 0.02f);

    // 4. Road & Rail network spatial query around Metro HQ
    ContinentalTerrainWorld world;
    world.buildNetworks();
    std::vector<int32_t> nearby;
    world.roadNetwork.querySegmentsInRadius(GwtsCareerSystem::kHqSpawnX, GwtsCareerSystem::kHqSpawnZ, 480.0, nearby);
    assert(!nearby.empty());
    assert(!world.railNetwork.segments.empty());
}

} // namespace

int main() {
    testDoorAnimatorAllClasses();
    std::printf("[PASS] Task 06.01: VehicleDoorAnimator 10 classes + >12km/h latch + Van sliding clearance\n");

    testEntryExit50CycleSoak();
    std::printf("[PASS] Task 06.02: EntryExit 50-cycle soak across 9 classes (0 stuck, 0 spin, wall fallback)\n");

    testScaniaTruckCockpitSystems();
    std::printf("[PASS] Task 06.03: Scania S730 Truck 0.9s crank, air guard, CC brake/retarder & 900-deg wheel\n");

    testVanCargoAndWalkableBay();
    std::printf("[PASS] Task 06.04: Van/Minivan walkable bay + rear-door parcel security vs open-door spill\n");

    testExecutiveSedanDrivingAssist();
    std::printf("[PASS] Task 06.05: Executive Sedan Eco/Normal/Sport, speed steer & ESC yaw damping\n");

    testCityBusKneelInterlockAndBoarding();
    std::printf("[PASS] Task 06.06: City Bus 85mm kneel, Stop-Brake door interlock & passenger boarding\n");

    testMotorcycleLeanKickstandAndVisor();
    std::printf("[PASS] Task 06.07: Tourer Motorcycle -7 deg kickstand, lean & rain visor wipe\n");

    testFreightTrainAndEtcsPenalty();
    std::printf("[PASS] Task 06.08: Freight Train N0-N8, reverser & ETCS Red Signal emergency penalty\n");

    testFerryShipScania2KmSeaCrossing();
    std::printf("[PASS] Task 06.09: Ro-Ro Ferry 8m ramp guard + Scania truck 2km sea crossing (0 slide)\n");

    testRegionalPlaneFlightAndStallRecovery();
    std::printf("[PASS] Task 06.10: Regional Turboprop takeoff, climb & <85kt stall nose-drop recovery\n");

    testInputMapperAndSlateHudLayout();
    std::printf("[PASS] Task 06.11: InputMapper TILT/BTN/JOY, strict pedal isolation, swap & 0 HUD overlaps\n");

    testCareerShowroomCloudSaveAndTabbedSettings();
    std::printf("[PASS] Task 06.12: Ground-only showroom filter, Cloud JSON round-trip, tabbed Settings & Home Hub rects\n");

    testEuropeanHubSpawnsAndSlopeGrounding();
    std::printf("[PASS] Task 06.06/06.07: 11 dry/paved European city hubs & exact sloped-ramp wheel grounding\n");

    testTransmissionsWipersAndGpsQuery();
    std::printf("[PASS] Transmissions by vehicle class, dry/wet wipers & GPS road spatial query\n");

    std::printf("ALL PHASE 06 MULTI-MODAL FLEET & INPUT TESTS PASSED!\n");
    return 0;
}
