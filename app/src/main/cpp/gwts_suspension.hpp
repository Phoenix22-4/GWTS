#pragma once

#include "gwts_physics_rb.hpp"
#include "gwts_world.hpp"
#include <cstdint>
#include <vector>

namespace gwts {

enum class TireCompound : int32_t {
    PASSENGER = 0,
    HEAVY_COMMERCIAL = 1,
    WINTER_CHAIN = 2,
    ALL_TERRAIN = 3,
    MOTORCYCLE = 4,
    AERO_GEAR = 5
};

struct WheelSpec {
    double localX = 0.0;
    double localY = 0.0;
    double localZ = 0.0;
    double radiusM = 0.52;
    double widthM = 0.31;
    double restLengthM = 0.32;
    double springK = 140000.0;
    double damperBump = 9500.0;
    double damperRebound = 14500.0;
    double antiRollStiffness = 18000.0;
    bool isSteerable = false;
    bool isDriven = false;
    bool hasHandbrake = false;
    int32_t axlePairIdx = 0;
    TireCompound compound = TireCompound::HEAVY_COMMERCIAL;
};

struct WheelState {
    bool inContact = false;
    double worldHubX = 0.0;
    double worldHubY = 0.0;
    double worldHubZ = 0.0;
    double groundHitY = 0.0;
    double tireBottomY = 0.0;
    double groundNormal[3]{0.0f, 1.0f, 0.0f};
    double compressionM = 0.0;
    double prevCompressionM = 0.0;
    double normalForceN = 0.0;
    double wheelOmegaRadS = 0.0;
    double steerAngleRad = 0.0;
    double spinAngleRad = 0.0;
    double slipRatioKappa = 0.0;
    double slipAngleAlpha = 0.0;
    double dustIntensity = 0.0;
    double snowSprayIntensity = 0.0;
    SurfaceType surfaceType = SurfaceType::ASPHALT_DRY;
    float frictionMu = 1.0f;
    bool onBridge = false;
    bool inTunnel = false;
};

class VehicleSuspensionSystem {
public:
    std::vector<WheelSpec> specs;
    std::vector<WheelState> states;

    void configureSemiTruck4x2(double massKg);
    void configureDeliveryVan(double massKg);
    void configureMinivan(double massKg);
    void configureSedan4x4(double massKg);
    void configureCityBus(double massKg);
    void configureMotorcycle(double massKg);
    void configureAirplane(double massKg);
    void configureCustomWheels(const std::vector<WheelSpec>& customSpecs);

    // Sphere-casts each wheel onto solid ground surfaces (seabed/bridge/tunnel/road/terrain),
    // applies Hooke spring + asymmetric bump/rebound damping + anti-roll bar to RigidBody,
    // and clamps zero-sink hub height (`|tireBottomY - groundY| <= 0.003 m` when grounded).
    void update(RigidBody& chassis,
                const ContinentalTerrainWorld& world,
                double dtSec,
                float blackIceMask = 0.0f,
                bool allowSubmergedSeabed = true);
};

} // namespace gwts
