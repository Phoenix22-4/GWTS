#include "gwts_suspension.hpp"
#include <algorithm>
#include <cmath>

namespace gwts {

void VehicleSuspensionSystem::configureSemiTruck4x2(double massKg) {
    specs.clear();
    const double loadPerWheel = (massKg * 9.81) / 4.0;
    const double kSpring = (loadPerWheel / 0.14);
    const double dBump = 2.0 * std::sqrt(kSpring * (massKg * 0.25)) * 0.42;
    const double dReb = dBump * 1.45;
    // Unified +X forward, +Y up, +Z right (matches playerRigMesh_, RigidBody, Powertrain, Aerodynamics)
    specs.push_back({ 2.85, -0.71, -1.12, 0.54, 0.32, 0.34, kSpring, dBump, dReb, 24000.0, true,  false, false, 0, TireCompound::HEAVY_COMMERCIAL});
    specs.push_back({ 2.85, -0.71,  1.12, 0.54, 0.32, 0.34, kSpring, dBump, dReb, 24000.0, true,  false, false, 0, TireCompound::HEAVY_COMMERCIAL});
    // Rear driven & handbrake axle
    specs.push_back({-2.45, -0.71, -1.12, 0.54, 0.46, 0.34, kSpring * 1.15, dBump, dReb, 28000.0, false, true,  true,  1, TireCompound::HEAVY_COMMERCIAL});
    specs.push_back({-2.45, -0.71,  1.12, 0.54, 0.46, 0.34, kSpring * 1.15, dBump, dReb, 28000.0, false, true,  true,  1, TireCompound::HEAVY_COMMERCIAL});
    states.assign(specs.size(), WheelState{});
}

void VehicleSuspensionSystem::configureSedan4x4(double massKg) {
    specs.clear();
    const double loadPerWheel = (massKg * 9.81) / 4.0;
    const double kSpring = (loadPerWheel / 0.11);
    const double dBump = 2.0 * std::sqrt(kSpring * (massKg * 0.25)) * 0.45;
    const double dReb = dBump * 1.35;
    specs.push_back({ 1.42, -0.38, -0.86, 0.34, 0.23, 0.24, kSpring, dBump, dReb, 12000.0, true,  true, false, 0, TireCompound::PASSENGER});
    specs.push_back({ 1.42, -0.38,  0.86, 0.34, 0.23, 0.24, kSpring, dBump, dReb, 12000.0, true,  true, false, 0, TireCompound::PASSENGER});
    specs.push_back({-1.38, -0.38, -0.86, 0.34, 0.23, 0.24, kSpring, dBump, dReb, 12000.0, false, true, true,  1, TireCompound::PASSENGER});
    specs.push_back({-1.38, -0.38,  0.86, 0.34, 0.23, 0.24, kSpring, dBump, dReb, 12000.0, false, true, true,  1, TireCompound::PASSENGER});
    states.assign(specs.size(), WheelState{});
}

void VehicleSuspensionSystem::configureMotorcycle(double massKg) {
    specs.clear();
    const double loadPerWheel = (massKg * 9.81) / 2.0;
    const double kSpring = (loadPerWheel / 0.09);
    const double dBump = 2.0 * std::sqrt(kSpring * (massKg * 0.5)) * 0.50;
    specs.push_back({ 0.78, -0.25, 0.0, 0.31, 0.13, 0.18, kSpring, dBump, dBump * 1.4, 0.0, true,  false, false, 0, TireCompound::MOTORCYCLE});
    specs.push_back({-0.74, -0.25, 0.0, 0.31, 0.18, 0.18, kSpring, dBump, dBump * 1.4, 0.0, false, true,  true,  1, TireCompound::MOTORCYCLE});
    states.assign(specs.size(), WheelState{});
}

void VehicleSuspensionSystem::configureCustomWheels(const std::vector<WheelSpec>& customSpecs) {
    specs = customSpecs;
    states.assign(specs.size(), WheelState{});
}

void VehicleSuspensionSystem::update(RigidBody& chassis,
                                     const ContinentalTerrainWorld& world,
                                     double dtSec,
                                     float blackIceMask,
                                     bool allowSubmergedSeabed) {
    const int32_t mask = allowSubmergedSeabed ? GroundLayerMask::ALL_SOLID : GroundLayerMask::ALL_WITH_WATER;
    GroundHit hit;

    const double invDt = (dtSec > 1e-5) ? (1.0 / dtSec) : 0.0;
    const size_t n = specs.size();

    for (size_t i = 0; i < n; ++i) {
        const auto& sp = specs[i];
        auto& st = states[i];
        st.prevCompressionM = st.compressionM;

        const Vec3d hpWorldOffset = chassis.orientation.rotate({sp.localX, sp.localY, sp.localZ});
        const Vec3d hpWorld{chassis.pos.x + hpWorldOffset.x,
                            chassis.pos.y + hpWorldOffset.y,
                            chassis.pos.z + hpWorldOffset.z};
        const Vec3d downDir = chassis.orientation.rotate({0.0, -1.0, 0.0});

        const double refY = hpWorld.y + 1.8;
        if (!world.sampleGroundSurface(hpWorld.x, hpWorld.z, refY, mask, hit) || !hit.hit) {
            st.inContact = false;
            st.compressionM = 0.0;
            st.normalForceN = 0.0;
            st.worldHubX = hpWorld.x + downDir.x * sp.restLengthM;
            st.worldHubY = hpWorld.y + downDir.y * sp.restLengthM;
            st.worldHubZ = hpWorld.z + downDir.z * sp.restLengthM;
            st.tireBottomY = st.worldHubY - sp.radiusM;
            continue;
        }

        const double maxExtensionY = hpWorld.y + downDir.y * sp.restLengthM - sp.radiusM;
        const double penetrationPastExtended = hit.hitY - maxExtensionY;
        if (penetrationPastExtended >= -0.002) {
            st.inContact = true;
            st.groundHitY = hit.hitY;
            st.surfaceType = (blackIceMask > 0.55f &&
                              (hit.surfaceType == SurfaceType::ASPHALT_DRY ||
                               hit.surfaceType == SurfaceType::ASPHALT_WET))
                                 ? SurfaceType::BLACK_ICE
                                 : hit.surfaceType;
            st.frictionMu = surfaceTypeFriction(st.surfaceType);
            st.onBridge = hit.onBridge;
            st.inTunnel = hit.inTunnel;
            st.groundNormal[0] = hit.normalX;
            st.groundNormal[1] = hit.normalY;
            st.groundNormal[2] = hit.normalZ;

            st.compressionM = std::clamp(penetrationPastExtended, 0.0, sp.restLengthM);
            const double compVel = (st.compressionM - st.prevCompressionM) * invDt;
            const double damper = (compVel >= 0.0) ? sp.damperBump : sp.damperRebound;
            const double springForce = sp.springK * st.compressionM + damper * compVel;
            st.normalForceN = std::max(0.0, springForce);

            // Clamp exact zero-sink tire hub Y flush onto ground (`|tireBottomY - hitY| <= 0.002 m`)
            const double suspHubY = hpWorld.y + downDir.y * (sp.restLengthM - st.compressionM);
            st.worldHubX = hpWorld.x + downDir.x * (sp.restLengthM - st.compressionM);
            st.worldHubY = std::max(suspHubY, hit.hitY + sp.radiusM);
            st.worldHubZ = hpWorld.z + downDir.z * (sp.restLengthM - st.compressionM);
            // Snap hub so bottom matches groundY cleanly when compressed within travel
            if (std::abs(st.worldHubY - (hit.hitY + sp.radiusM)) < 0.04) {
                st.worldHubY = hit.hitY + sp.radiusM;
            }
            st.tireBottomY = st.worldHubY - sp.radiusM;

            if (!chassis.isStatic && !chassis.sleeping) {
                const Vec3d contactForce{
                    static_cast<double>(hit.normalX) * st.normalForceN,
                    static_cast<double>(hit.normalY) * st.normalForceN,
                    static_cast<double>(hit.normalZ) * st.normalForceN
                };
                chassis.applyForceAtWorldPoint(contactForce, {hpWorld.x, hit.hitY, hpWorld.z});
            }
        } else {
            st.inContact = false;
            st.compressionM = 0.0;
            st.normalForceN = 0.0;
            st.groundHitY = hit.hitY;
            st.worldHubX = hpWorld.x + downDir.x * sp.restLengthM;
            st.worldHubY = hpWorld.y + downDir.y * sp.restLengthM;
            st.worldHubZ = hpWorld.z + downDir.z * sp.restLengthM;
            st.tireBottomY = st.worldHubY - sp.radiusM;
        }
        st.spinAngleRad += st.wheelOmegaRadS * dtSec;
    }

    // Anti-roll bar coupling per axle pair (left localZ < 0 paired with right localZ > 0)
    for (size_t i = 0; i < n; ++i) {
        if (specs[i].localZ >= 0.0 || specs[i].antiRollStiffness <= 0.0) continue;
        for (size_t j = 0; j < n; ++j) {
            if (j != i && specs[j].axlePairIdx == specs[i].axlePairIdx && specs[j].localZ > 0.0) {
                if (states[i].inContact && states[j].inContact) {
                    const double diff = states[i].compressionM - states[j].compressionM;
                    const double rollForce = diff * specs[i].antiRollStiffness;
                    if (!chassis.isStatic && !chassis.sleeping) {
                        const Vec3d leftOff = chassis.orientation.rotate({specs[i].localX, specs[i].localY, specs[i].localZ});
                        const Vec3d rightOff = chassis.orientation.rotate({specs[j].localX, specs[j].localY, specs[j].localZ});
                        chassis.applyForceAtWorldPoint({0.0, -rollForce, 0.0}, {chassis.pos.x + leftOff.x, chassis.pos.y + leftOff.y, chassis.pos.z + leftOff.z});
                        chassis.applyForceAtWorldPoint({0.0,  rollForce, 0.0}, {chassis.pos.x + rightOff.x, chassis.pos.y + rightOff.y, chassis.pos.z + rightOff.z});
                    }
                }
                break;
            }
        }
    }
}

} // namespace gwts
