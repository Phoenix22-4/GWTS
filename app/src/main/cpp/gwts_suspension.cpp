#include "gwts_suspension.hpp"
#include <algorithm>
#include <cmath>

namespace gwts {

void VehicleSuspensionSystem::configureSemiTruck4x2(double massKg) {
    specs.clear();
    // 6-wheel tandem European tractor (halfY = 1.45, r = 0.54, rest = 0.30, eqComp = 0.14 => localY = -0.75)
    const double loadPerWheel = (massKg * 9.81) / 6.0;
    const double kSpring = loadPerWheel / 0.14;
    const double dBump = 2.0 * std::sqrt(kSpring * (massKg / 6.0)) * 0.45;
    const double dReb = dBump * 1.45;
    specs.push_back({ 3.15, -0.75, -1.18, 0.54, 0.34, 0.30, kSpring, dBump, dReb, 26000.0, true,  false, false, 0, TireCompound::HEAVY_COMMERCIAL});
    specs.push_back({ 3.15, -0.75,  1.18, 0.54, 0.34, 0.30, kSpring, dBump, dReb, 26000.0, true,  false, false, 0, TireCompound::HEAVY_COMMERCIAL});
    specs.push_back({-1.75, -0.75, -1.18, 0.54, 0.42, 0.30, kSpring, dBump, dReb, 28000.0, false, true,  true,  1, TireCompound::HEAVY_COMMERCIAL});
    specs.push_back({-1.75, -0.75,  1.18, 0.54, 0.42, 0.30, kSpring, dBump, dReb, 28000.0, false, true,  true,  1, TireCompound::HEAVY_COMMERCIAL});
    specs.push_back({-3.35, -0.75, -1.18, 0.54, 0.42, 0.30, kSpring, dBump, dReb, 28000.0, false, true,  true,  2, TireCompound::HEAVY_COMMERCIAL});
    specs.push_back({-3.35, -0.75,  1.18, 0.54, 0.42, 0.30, kSpring, dBump, dReb, 28000.0, false, true,  true,  2, TireCompound::HEAVY_COMMERCIAL});
    states.assign(specs.size(), WheelState{});
}

void VehicleSuspensionSystem::configureDeliveryVan(double massKg) {
    specs.clear();
    // halfY = 1.05, r = 0.38, rest = 0.24, eqComp = 0.11 => localY = -0.54
    const double loadPerWheel = (massKg * 9.81) / 4.0;
    const double kSpring = loadPerWheel / 0.11;
    const double dBump = 2.0 * std::sqrt(kSpring * (massKg * 0.25)) * 0.46;
    const double dReb = dBump * 1.38;
    specs.push_back({ 1.82, -0.54, -0.90, 0.38, 0.25, 0.24, kSpring, dBump, dReb, 15000.0, true,  false, false, 0, TireCompound::ALL_TERRAIN});
    specs.push_back({ 1.82, -0.54,  0.90, 0.38, 0.25, 0.24, kSpring, dBump, dReb, 15000.0, true,  false, false, 0, TireCompound::ALL_TERRAIN});
    specs.push_back({-1.82, -0.54, -0.90, 0.38, 0.26, 0.24, kSpring, dBump, dReb, 16000.0, false, true,  true,  1, TireCompound::ALL_TERRAIN});
    specs.push_back({-1.82, -0.54,  0.90, 0.38, 0.26, 0.24, kSpring, dBump, dReb, 16000.0, false, true,  true,  1, TireCompound::ALL_TERRAIN});
    states.assign(specs.size(), WheelState{});
}

void VehicleSuspensionSystem::configureMinivan(double massKg) {
    specs.clear();
    // halfY = 0.92, r = 0.34, rest = 0.22, eqComp = 0.10 => localY = -0.46
    const double loadPerWheel = (massKg * 9.81) / 4.0;
    const double kSpring = loadPerWheel / 0.10;
    const double dBump = 2.0 * std::sqrt(kSpring * (massKg * 0.25)) * 0.46;
    const double dReb = dBump * 1.35;
    specs.push_back({ 1.50, -0.46, -0.84, 0.34, 0.23, 0.22, kSpring, dBump, dReb, 13000.0, true,  true, false, 0, TireCompound::PASSENGER});
    specs.push_back({ 1.50, -0.46,  0.84, 0.34, 0.23, 0.22, kSpring, dBump, dReb, 13000.0, true,  true, false, 0, TireCompound::PASSENGER});
    specs.push_back({-1.50, -0.46, -0.84, 0.34, 0.23, 0.22, kSpring, dBump, dReb, 13000.0, false, true, true,  1, TireCompound::PASSENGER});
    specs.push_back({-1.50, -0.46,  0.84, 0.34, 0.23, 0.22, kSpring, dBump, dReb, 13000.0, false, true, true,  1, TireCompound::PASSENGER});
    states.assign(specs.size(), WheelState{});
}

void VehicleSuspensionSystem::configureSedan4x4(double massKg) {
    specs.clear();
    // halfY = 0.72, r = 0.33, rest = 0.22, eqComp = 0.10 => localY = -0.27
    const double loadPerWheel = (massKg * 9.81) / 4.0;
    const double kSpring = loadPerWheel / 0.10;
    const double dBump = 2.0 * std::sqrt(kSpring * (massKg * 0.25)) * 0.48;
    const double dReb = dBump * 1.35;
    specs.push_back({ 1.48, -0.27, -0.82, 0.33, 0.23, 0.22, kSpring, dBump, dReb, 12000.0, true,  true, false, 0, TireCompound::PASSENGER});
    specs.push_back({ 1.48, -0.27,  0.82, 0.33, 0.23, 0.22, kSpring, dBump, dReb, 12000.0, true,  true, false, 0, TireCompound::PASSENGER});
    specs.push_back({-1.48, -0.27, -0.82, 0.33, 0.23, 0.22, kSpring, dBump, dReb, 12000.0, false, true, true,  1, TireCompound::PASSENGER});
    specs.push_back({-1.48, -0.27,  0.82, 0.33, 0.23, 0.22, kSpring, dBump, dReb, 12000.0, false, true, true,  1, TireCompound::PASSENGER});
    states.assign(specs.size(), WheelState{});
}

void VehicleSuspensionSystem::configureCityBus(double massKg) {
    specs.clear();
    // halfY = 1.55, r = 0.48, rest = 0.26, eqComp = 0.12 => localY = -0.93
    const double loadPerWheel = (massKg * 9.81) / 6.0;
    const double kSpring = loadPerWheel / 0.12;
    const double dBump = 2.0 * std::sqrt(kSpring * (massKg / 6.0)) * 0.46;
    const double dReb = dBump * 1.42;
    specs.push_back({ 3.95, -0.93, -1.08, 0.48, 0.32, 0.26, kSpring, dBump, dReb, 24000.0, true,  false, false, 0, TireCompound::HEAVY_COMMERCIAL});
    specs.push_back({ 3.95, -0.93,  1.08, 0.48, 0.32, 0.26, kSpring, dBump, dReb, 24000.0, true,  false, false, 0, TireCompound::HEAVY_COMMERCIAL});
    specs.push_back({-2.10, -0.93, -1.08, 0.48, 0.34, 0.26, kSpring, dBump, dReb, 26000.0, false, true,  true,  1, TireCompound::HEAVY_COMMERCIAL});
    specs.push_back({-2.10, -0.93,  1.08, 0.48, 0.34, 0.26, kSpring, dBump, dReb, 26000.0, false, true,  true,  1, TireCompound::HEAVY_COMMERCIAL});
    specs.push_back({-3.55, -0.93, -1.08, 0.48, 0.34, 0.26, kSpring, dBump, dReb, 26000.0, false, true,  true,  2, TireCompound::HEAVY_COMMERCIAL});
    specs.push_back({-3.55, -0.93,  1.08, 0.48, 0.34, 0.26, kSpring, dBump, dReb, 26000.0, false, true,  true,  2, TireCompound::HEAVY_COMMERCIAL});
    states.assign(specs.size(), WheelState{});
}

void VehicleSuspensionSystem::configureMotorcycle(double massKg) {
    specs.clear();
    // halfY = 0.65, r = 0.31, rest = 0.18, eqComp = 0.08 => localY = -0.24
    const double loadPerWheel = (massKg * 9.81) / 2.0;
    const double kSpring = loadPerWheel / 0.08;
    const double dBump = 2.0 * std::sqrt(kSpring * (massKg * 0.5)) * 0.50;
    specs.push_back({ 0.78, -0.24, 0.0, 0.31, 0.15, 0.18, kSpring, dBump, dBump * 1.4, 0.0, true,  false, false, 0, TireCompound::MOTORCYCLE});
    specs.push_back({-0.76, -0.24, 0.0, 0.31, 0.18, 0.18, kSpring, dBump, dBump * 1.4, 0.0, false, true,  true,  1, TireCompound::MOTORCYCLE});
    states.assign(specs.size(), WheelState{});
}

void VehicleSuspensionSystem::configureAirplane(double massKg) {
    specs.clear();
    // halfY = 1.35, r = 0.34, rest = 0.24, eqComp = 0.10 => localY = -0.87
    const double loadPerWheel = (massKg * 9.81) / 3.0;
    const double kSpring = loadPerWheel / 0.10;
    const double dBump = 2.0 * std::sqrt(kSpring * (massKg / 3.0)) * 0.52;
    const double dReb = dBump * 1.4;
    specs.push_back({ 8.45, -0.87,  0.00, 0.34, 0.26, 0.24, kSpring, dBump, dReb, 0.0,     true,  false, false, 0, TireCompound::AERO_GEAR});
    specs.push_back({-0.55, -0.87, -1.90, 0.34, 0.30, 0.24, kSpring, dBump, dReb, 20000.0, false, false, true,  1, TireCompound::AERO_GEAR});
    specs.push_back({-0.55, -0.87,  1.90, 0.34, 0.30, 0.24, kSpring, dBump, dReb, 20000.0, false, false, true,  1, TireCompound::AERO_GEAR});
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

        const double nY = std::clamp(static_cast<double>(hit.normalY), 0.45, 1.0);
        const double targetHubY = hit.hitY + sp.radiusM / nY;
        const double extHubY = hpWorld.y + downDir.y * sp.restLengthM;
        const double penetrationPastExtended = targetHubY - extHubY;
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

            const double denom = std::max(0.35, -downDir.y);
            const double reqTravel = std::clamp((hpWorld.y - targetHubY) / denom, 0.0, sp.restLengthM);
            st.compressionM = std::clamp(sp.restLengthM - reqTravel, 0.0, sp.restLengthM);
            const double compVel = (st.compressionM - st.prevCompressionM) * invDt;
            const double damper = (compVel >= 0.0) ? sp.damperBump : sp.damperRebound;
            const double springForce = sp.springK * st.compressionM + damper * compVel;
            st.normalForceN = std::max(0.0, springForce);

            // Clamp exact zero-sink, zero-float tire hub Y flush onto sloped/banked surface
            st.worldHubX = hpWorld.x + downDir.x * reqTravel;
            st.worldHubY = hpWorld.y + downDir.y * reqTravel;
            st.worldHubZ = hpWorld.z + downDir.z * reqTravel;
            if (st.worldHubY < targetHubY || std::abs(st.worldHubY - targetHubY) < 0.04) {
                st.worldHubY = targetHubY;
            }
            st.tireBottomY = st.worldHubY - sp.radiusM / nY;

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
            st.groundNormal[0] = hit.normalX;
            st.groundNormal[1] = hit.normalY;
            st.groundNormal[2] = hit.normalZ;
            st.worldHubX = hpWorld.x + downDir.x * sp.restLengthM;
            st.worldHubY = hpWorld.y + downDir.y * sp.restLengthM;
            st.worldHubZ = hpWorld.z + downDir.z * sp.restLengthM;
            st.tireBottomY = st.worldHubY - sp.radiusM / nY;
        }
        st.spinAngleRad += st.wheelOmegaRadS * dtSec;
    }

    // Anti-roll bar coupling per axle pair (left localZ < 0 paired with right localZ > 0) along chassis up axis
    const Vec3d upBody = chassis.orientation.rotate({0.0, 1.0, 0.0});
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
                        const Vec3d fLeft{-upBody.x * rollForce, -upBody.y * rollForce, -upBody.z * rollForce};
                        const Vec3d fRight{upBody.x * rollForce, upBody.y * rollForce, upBody.z * rollForce};
                        chassis.applyForceAtWorldPoint(fLeft,  {chassis.pos.x + leftOff.x,  chassis.pos.y + leftOff.y,  chassis.pos.z + leftOff.z});
                        chassis.applyForceAtWorldPoint(fRight, {chassis.pos.x + rightOff.x, chassis.pos.y + rightOff.y, chassis.pos.z + rightOff.z});
                    }
                }
                break;
            }
        }
    }
}

} // namespace gwts
