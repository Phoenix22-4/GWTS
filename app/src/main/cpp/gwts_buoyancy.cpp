#include "gwts_buoyancy.hpp"
#include <algorithm>
#include <cmath>

namespace gwts {

namespace {
void sampleWaterSurfaceAndFlow(double x, double z, double simTimeSec,
                               const ContinentalTerrainWorld& world,
                               bool& outHasWater, double& outWaterY, double& outSolidGroundY,
                               Vec3d& outFlowVel, double& outTurbulence) {
    outHasWater = false;
    outWaterY = HydrologySystem::kSeaLevelY;
    outSolidGroundY = world.sampleTerrainHeight(x, z);
    outFlowVel = {0.0, 0.0, 0.0};
    outTurbulence = 0.0;

    // Ground surface height on solid layers (terrain / bridge / road / seabed)
    GroundHit solidHit;
    if (world.sampleGroundSurface(x, z, ContinentalTerrainWorld::kNoRefY, GroundLayerMask::ALL_SOLID, solidHit)) {
        outSolidGroundY = solidHit.hitY;
    }

    // Ocean basin west of coastline
    const double coastX = world.hydrology.coastlineXAtZ(z);
    if (x < coastX) {
        const double swell = 0.24 * std::sin(x * 0.035 + simTimeSec * 1.45) +
                             0.14 * std::cos(z * 0.042 - simTimeSec * 1.10);
        outWaterY = HydrologySystem::kSeaLevelY + swell;
        if (outWaterY > outSolidGroundY + 0.05) {
            outHasWater = true;
            outFlowVel = {-0.55, 0.0, 0.35};
        }
    }

    // Inland river / waterfall / estuary hydrology
    HydroSample hs;
    if (world.hydrology.sampleInlandHydrology(x, z, hs) && hs.hasInlandWater) {
        const double wave = 0.08 * std::sin(x * 0.08 + simTimeSec * 2.4);
        const double riverY = hs.waterY + wave;
        if (!outHasWater || riverY > outWaterY) {
            outWaterY = riverY;
        }
        if (outWaterY > outSolidGroundY + 0.05) {
            outHasWater = true;
            // River flows downstream toward estuary (-X, -Z direction)
            outFlowVel = {-3.2, 0.0, -1.6};
        }
        // Waterfall plunge-pool turbulence near Alpine gorge (4100, 4100)
        const double dxW = x - 4100.0;
        const double dzW = z - 4100.0;
        const double distW = std::sqrt(dxW * dxW + dzW * dzW);
        if (hs.kind == HydroSegmentKind::WATERFALL_CHUTE || hs.kind == HydroSegmentKind::PLUNGE_POOL || distW < 140.0) {
            outTurbulence = 1.0 - std::clamp(distW / 140.0, 0.0, 1.0);
            outFlowVel.x -= 4.5 * (0.4 + outTurbulence);
            outFlowVel.z -= 4.5 * (0.4 + outTurbulence);
        }
    }
}
} // namespace

HydroProfile BuoyancySystem::getProfile(HydroVesselKind kind) {
    HydroProfile p;
    p.kind = kind;
    switch (kind) {
        case HydroVesselKind::NON_BUOYANT_ROAD_VEHICLE:
            p.buoyancyFactor = 0.14;
            p.hullLengthM = 8.8; p.hullWidthM = 2.5; p.hullHeightM = 3.2;
            p.draftM = 0.8; p.displaceVolumeM3 = 18.0;
            break;
        case HydroVesselKind::COASTAL_FERRY_RORO:
            p.buoyancyFactor = 1.55;
            p.hullLengthM = 68.0; p.hullWidthM = 16.0; p.hullHeightM = 7.5;
            p.draftM = 3.6; p.displaceVolumeM3 = 1900.0;
            break;
        case HydroVesselKind::RIVER_BARGE:
            p.buoyancyFactor = 1.48;
            p.hullLengthM = 46.0; p.hullWidthM = 9.5; p.hullHeightM = 4.2;
            p.draftM = 2.2; p.displaceVolumeM3 = 680.0;
            break;
        case HydroVesselKind::OCEAN_CONTAINER_SHIP:
            p.buoyancyFactor = 1.60;
            p.hullLengthM = 115.0; p.hullWidthM = 22.0; p.hullHeightM = 11.0;
            p.draftM = 6.2; p.displaceVolumeM3 = 9800.0;
            break;
    }
    return p;
}

void BuoyancySystem::update(RigidBody& body,
                            const HydroProfile& prof,
                            HydroState& state,
                            const ContinentalTerrainWorld& world,
                            double simTimeSec,
                            double playerCamX,
                            double playerCamZ,
                            double dtSec) {
    if (dtSec <= 1e-6) return;

    // Distant vessel LOD sleep onto kinematic spline outside 600 m
    if (prof.kind != HydroVesselKind::NON_BUOYANT_ROAD_VEHICLE && prof.awakeWithin600m) {
        const double dCam = std::hypot(body.pos.x - playerCamX, body.pos.z - playerCamZ);
        state.sleepingSplineOnly = (dCam > kDistantSleepRadiusM);
        if (state.sleepingSplineOnly) return;
    } else {
        state.sleepingSplineOnly = false;
    }

    bool hasWater = false;
    double waterY = 0.0;
    double solidGroundY = 0.0;
    Vec3d flowVel{};
    double turb = 0.0;
    sampleWaterSurfaceAndFlow(body.pos.x, body.pos.z, simTimeSec, world,
                              hasWater, waterY, solidGroundY, flowVel, turb);

    // Check bridge / quay solid deck above water so bridges never count as submerged water
    const double bodyBottomY = body.pos.y - body.halfExtents.y;
    const double depthM = hasWater ? std::max(0.0, waterY - solidGroundY) : 0.0;
    const bool aboveBridgeDeck = (solidGroundY > waterY - 0.15) && (bodyBottomY >= solidGroundY - 0.5);

    state.waterSurfaceY = waterY;
    state.seabedY = solidGroundY;
    state.waterDepthM = depthM;
    state.currentVelMps = flowVel;
    state.inWater = hasWater && !aboveBridgeDeck && (bodyBottomY < waterY - 0.05);

    if (!state.inWater) {
        state.isSubmergedDeep = false;
        state.onSeabed = false;
        state.submersionRatio = 0.0;
        state.bubbleSprayIntensity = 0.0f;
        if (!state.engineHydroLocked) {
            state.cabinAirFill01 = std::min(1.0, state.cabinAirFill01 + dtSec * 0.5);
            state.floodTimerSec = std::max(0.0, state.floodTimerSec - dtSec * 0.5);
        }
        return;
    }

    body.wake();
    const double vehicleSubmergedDepth = std::max(0.0, waterY - bodyBottomY);
    state.submersionRatio = std::clamp(vehicleSubmergedDepth / std::max(0.5, prof.hullHeightM), 0.0, 1.0);

    // 8-pontoon hull volume sampling across X/Z corners & midpoints
    static constexpr double kPx[8] = {-0.40, -0.40, -0.14, -0.14,  0.14,  0.14,  0.40,  0.40};
    static constexpr double kPz[8] = {-0.40,  0.40, -0.42,  0.42, -0.42,  0.42, -0.40,  0.40};

    if (prof.buoyancyFactor >= 0.65) {
        // Floating vessel: Archimedes buoyancy across 8 hull pontoons
        const double maxPontoonForceN = (body.mass * RigidBodyWorld::kGravityMps2 * prof.buoyancyFactor) / 8.0;
        for (int i = 0; i < 8; ++i) {
            const Vec3d rel = body.orientation.rotate({
                kPx[i] * prof.hullLengthM, -body.halfExtents.y + prof.draftM * 0.5, kPz[i] * prof.hullWidthM
            });
            const double wx = body.pos.x + rel.x;
            const double wy = body.pos.y + rel.y;
            const double wz = body.pos.z + rel.z;

            bool pWater = false;
            double pWaterY = waterY;
            double pGroundY = solidGroundY;
            Vec3d pFlow{};
            double pTurb = 0.0;
            sampleWaterSurfaceAndFlow(wx, wz, simTimeSec, world, pWater, pWaterY, pGroundY, pFlow, pTurb);

            const double sub = std::clamp((pWaterY - (wy - prof.draftM * 0.5)) / std::max(0.5, prof.draftM), 0.0, 1.0);
            if (sub > 0.0) {
                const double turbWave = (pTurb > 0.01) ? (std::sin(simTimeSec * 6.5 + i * 1.9) * pTurb * 0.35 * maxPontoonForceN) : 0.0;
                const double upF = sub * maxPontoonForceN + turbWave;
                const Vec3d relVel{
                    body.vel.x - pFlow.x,
                    body.vel.y,
                    body.vel.z - pFlow.z
                };
                const Vec3d hydroDrag{
                    -relVel.x * body.mass * 0.22 * sub / 8.0,
                    -relVel.y * body.mass * 2.40 * sub / 8.0,
                    -relVel.z * body.mass * 0.22 * sub / 8.0
                };
                body.applyForceAtWorldPoint({hydroDrag.x, upF + hydroDrag.y, hydroDrag.z}, {wx, wy, wz});
            }
        }
        // River current push + angular water damping
        body.applyForce({
            (flowVel.x - body.vel.x) * body.mass * 0.45 * state.submersionRatio,
            0.0,
            (flowVel.z - body.vel.z) * body.mass * 0.45 * state.submersionRatio
        });
        body.applyTorque({
            -body.angVel.x * body.mass * 3.8,
            -body.angVel.y * body.mass * 1.4,
            -body.angVel.z * body.mass * 3.8
        });
        state.isSubmergedDeep = false;
        state.needsTowRecovery = false;
        state.bubbleSprayIntensity = static_cast<float>(std::clamp(state.submersionRatio * 0.65, 0.0, 1.0));
        return;
    }

    // Non-buoyant road vehicle physics:
    // Shallow river fords (< 0.85 m) allow lifted semi-trucks to splash through with hydro-drag without sinking!
    const bool isPassableFord = (vehicleSubmergedDepth < kPassableFordDepthM && depthM < 1.25);
    if (isPassableFord) {
        state.isSubmergedDeep = false;
        state.bubbleSprayIntensity = static_cast<float>(std::clamp(std::hypot(body.vel.x, body.vel.z) * 0.06, 0.1, 0.8));
        // Gentle splash resistance only
        body.applyForce({
            (flowVel.x * 0.35 - body.vel.x) * body.mass * 0.38,
            0.0,
            (flowVel.z * 0.35 - body.vel.z) * body.mass * 0.38
        });
        return;
    }

    // Deep water: 3.5 s cabin air displacement ramp -> engine hydro-lock -> ~3.2 m/s sink to -250 m seabed!
    state.isSubmergedDeep = true;
    state.floodTimerSec += dtSec;
    state.cabinAirFill01 = std::max(0.0, 1.0 - (state.floodTimerSec / kFloodRampSec));
    if (state.floodTimerSec >= 1.2 || vehicleSubmergedDepth > 1.35) {
        state.engineHydroLocked = true;
    }

    const double airBuoyancy = prof.buoyancyFactor * state.cabinAirFill01 * body.mass * RigidBodyWorld::kGravityMps2;
    // Target terminal sink speed ~3.2 m/s under quadratic vertical water drag
    const double dragK = (body.mass * RigidBodyWorld::kGravityMps2 * 0.86) / (3.2 * 3.2);
    const double speedSqY = body.vel.y * std::abs(body.vel.y);
    const double dragY = -dragK * speedSqY;
    const double dragX = -(body.vel.x - flowVel.x * 0.4) * body.mass * 1.15;
    const double dragZ = -(body.vel.z - flowVel.z * 0.4) * body.mass * 1.15;

    body.applyForce({dragX, airBuoyancy + dragY, dragZ});
    body.applyTorque({
        -body.angVel.x * body.mass * 2.5,
        -body.angVel.y * body.mass * 1.8,
        -body.angVel.z * body.mass * 2.5
    });

    state.bubbleSprayIntensity = static_cast<float>(std::clamp(0.45 + state.cabinAirFill01 * 0.55, 0.0, 1.0));

    // Seabed floor solid collision clamp (-250m abyss floor or deep riverbed)
    if (bodyBottomY <= solidGroundY + 0.02) {
        const double pen = solidGroundY - bodyBottomY;
        body.pos.y += pen;
        if (body.vel.y < 0.0) body.vel.y = 0.0;
        body.vel.x *= std::max(0.0, 1.0 - dtSec * 4.5);
        body.vel.z *= std::max(0.0, 1.0 - dtSec * 4.5);
        state.onSeabed = true;
        state.needsTowRecovery = true;
    } else {
        state.onSeabed = false;
        if (state.engineHydroLocked && state.cabinAirFill01 <= 0.15) {
            state.needsTowRecovery = true;
        }
    }
}

} // namespace gwts
