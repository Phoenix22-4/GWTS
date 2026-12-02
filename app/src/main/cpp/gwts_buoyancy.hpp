#pragma once

#include "gwts_physics_rb.hpp"
#include "gwts_world.hpp"
#include <array>
#include <cstdint>

namespace gwts {

enum class HydroVesselKind : int32_t {
    NON_BUOYANT_ROAD_VEHICLE = 0,
    COASTAL_FERRY_RORO = 1,
    RIVER_BARGE = 2,
    OCEAN_CONTAINER_SHIP = 3
};

struct HydroProfile {
    HydroVesselKind kind = HydroVesselKind::NON_BUOYANT_ROAD_VEHICLE;
    double buoyancyFactor = 0.14; // < 0.25 sinks when deeply flooded; >= 1.0 floats with Archimedes
    double hullLengthM = 8.8;
    double hullWidthM = 2.5;
    double hullHeightM = 3.2;
    double draftM = 0.9;
    double displaceVolumeM3 = 18.0;
    bool awakeWithin600m = true;
};

struct HydroState {
    bool inWater = false;
    bool isSubmergedDeep = false;
    bool engineHydroLocked = false;
    bool onSeabed = false;
    bool needsTowRecovery = false;
    bool sleepingSplineOnly = false;
    double waterSurfaceY = 0.0;
    double seabedY = 0.0;
    double waterDepthM = 0.0;
    double submersionRatio = 0.0; // 0..1 of hull height
    double cabinAirFill01 = 1.0;  // 1.0 = full air, decays over 3.5s -> 0.0 -> sink
    double floodTimerSec = 0.0;
    float bubbleSprayIntensity = 0.0f;
    Vec3d currentVelMps{};
};

class BuoyancySystem {
public:
    static constexpr double kWaterDensityKgM3 = 1025.0;
    static constexpr double kFloodRampSec = 3.5;
    static constexpr double kPassableFordDepthM = 0.85;
    static constexpr double kDistantSleepRadiusM = 600.0;

    static HydroProfile getProfile(HydroVesselKind kind);

    // Evaluates water surface, river downstream current, waterfall plunge-pool turbulence near (4100,4100),
    // 8-pontoon hull buoyancy for ships/ferries, and 3.5s cabin flood -> hydro-lock -> -250m seabed sinking
    // with [Call Tow Recovery] trigger for non-buoyant road vehicles.
    static void update(RigidBody& body,
                       const HydroProfile& prof,
                       HydroState& state,
                       const ContinentalTerrainWorld& world,
                       double simTimeSec,
                       double playerCamX,
                       double playerCamZ,
                       double dtSec);
};

} // namespace gwts
