#include "gwts_foliage.hpp"
#include <algorithm>
#include <cmath>

namespace gwts {

void FoliageSystem::populateWorldFoliage(const ContinentalTerrainWorld& world) {
    instances.clear();
    instances.reserve(16384);

    auto sampleRegion = [&](double minX, double maxX, double minZ, double maxZ, double stepM, bool outerRingOnly) {
        const double jitterAmp = stepM * 0.36;
        for (double z = minZ; z <= maxZ; z += stepM) {
            for (double x = minX; x <= maxX; x += stepM) {
                if (outerRingOnly && x >= -5800.0 && x <= 8200.0 && z >= -8000.0 && z <= 8000.0) continue;

                // Deterministic golden-ratio-style spatial jitter
                const double jx = x + std::sin(x * 0.031 + z * 0.017) * jitterAmp;
                const double jz = z + std::cos(z * 0.029 - x * 0.019) * jitterAmp;

                // Keep Metro Central road grid clear; allow courtyard pocket parks inside block centers ([+-24m])
                if (std::abs(jx) < 1200.0 && std::abs(jz) < 1200.0) {
                    const int bx = static_cast<int>(std::floor(jx / 210.0));
                    const int bz = static_cast<int>(std::floor(jz / 210.0));
                    if ((bx == -1 || bx == 0) && (bz == -1 || bz == 0)) continue;
                    const double localCx = jx - (bx * 210.0 + 105.0);
                    const double localCz = jz - (bz * 210.0 + 105.0);
                    if (std::abs(localCx) > 22.0 || std::abs(localCz) > 22.0) continue;
                }

                // Fast rejections BEFORE expensive terrain fractal evaluations:
                if (HubAirport::isInsideRunwayPad(jx, jz) || HubAirport::isInsideApronOrTaxiway(jx, jz)) continue;
                if (HubSeaport::isInsideQuay(jx, jz)) continue;

                RoadSample rs;
                if (world.roadNetwork.sampleRoadAt(jx, jz, rs)) {
                    if (rs.onRoadSurface || rs.inCarveZone || rs.distanceM < 26.5) continue;
                }

                RailSample rails;
                if (world.railNetwork.sampleRailAt(jx, jz, rails)) {
                    if (rails.onRailCorridor || rails.distanceM < 16.5) continue;
                }

                // Must sit on solid dry land with healthy slope
                GroundHit gh;
                if (!world.sampleGroundSurface(jx, jz, ContinentalTerrainWorld::kNoRefY, GroundLayerMask::ALL_WITH_WATER, gh)) {
                    continue;
                }
                if (gh.waterDepthM > 0.01f || gh.onBridge || gh.inTunnel || gh.onRunwayOrQuay) continue;
                if (gh.hitY < 2.5 || gh.hitY > 2150.0) continue;

                // Skip bare cliff faces for full-sized trees
                if (gh.normalY < 0.62f) continue;

                const double elev = gh.hitY;
                FoliageInstance inst{};
                inst.posX = static_cast<float>(jx);
                inst.posY = static_cast<float>(elev - 0.12); // Slight root embed on slopes
                inst.posZ = static_cast<float>(jz);

                const float seed = std::abs(std::sin(static_cast<float>(jx * 0.013f + jz * 0.027f)));
                const float seed2 = std::abs(std::cos(static_cast<float>(jx * 0.021f - jz * 0.011f)));
                inst.rotationRad = seed * 6.283185f;

                if (elev > 1350.0) {
                    // High Alpine Peaks -> Snow-dusted Conifers & Highland Scrub
                    if (seed > 0.32f) {
                        inst.species = FoliageSpecies::SNOW_PINE;
                        inst.scale = 0.85f + seed * 0.50f;
                        inst.trunkRadius = 0.42f * inst.scale;
                        inst.trunkHeight = 4.0f * inst.scale;
                        inst.crownRadius = 3.2f * inst.scale;
                        inst.crownHeight = 14.0f * inst.scale;
                        inst.foliageColor[0] = 0.16f; inst.foliageColor[1] = 0.28f; inst.foliageColor[2] = 0.18f;
                        inst.snowDustAmount = std::clamp(static_cast<float>((elev - 1350.0) / 450.0), 0.25f, 1.0f);
                        inst.windFlexibility = 0.68f;
                    } else {
                        inst.species = FoliageSpecies::HIGHLAND_SCRUB;
                        inst.scale = 0.70f + seed2 * 0.50f;
                        inst.trunkRadius = 0.12f * inst.scale;
                        inst.trunkHeight = 0.35f * inst.scale;
                        inst.crownRadius = 1.6f * inst.scale;
                        inst.crownHeight = 1.3f * inst.scale;
                        inst.foliageColor[0] = 0.36f; inst.foliageColor[1] = 0.33f; inst.foliageColor[2] = 0.24f;
                        inst.snowDustAmount = 0.35f;
                        inst.windFlexibility = 0.90f;
                    }
                } else if (elev > 900.0) {
                    // Mid-Alpine Slopes -> Alpine Pine (Norway Spruce / Scots Pine)
                    inst.species = FoliageSpecies::ALPINE_PINE;
                    inst.scale = 0.90f + seed * 0.45f;
                    inst.trunkRadius = 0.48f * inst.scale;
                    inst.trunkHeight = 4.5f * inst.scale;
                    inst.crownRadius = 3.6f * inst.scale;
                    inst.crownHeight = 16.5f * inst.scale;
                    inst.foliageColor[0] = 0.14f; inst.foliageColor[1] = 0.32f; inst.foliageColor[2] = 0.16f;
                    inst.snowDustAmount = 0.0f;
                    inst.windFlexibility = 0.78f;
                } else {
                    // European Lowlands & River Valleys -> Oak, Birch, Beech, Conifers & Meadow Grass
                    const float specChoice = seed * 4.2f;
                    if (specChoice < 1.1f) {
                        inst.species = FoliageSpecies::EUROPEAN_OAK;
                        inst.scale = 0.95f + seed2 * 0.35f;
                        inst.trunkRadius = 0.62f * inst.scale;
                        inst.trunkHeight = 5.0f * inst.scale;
                        inst.crownRadius = 6.2f * inst.scale;
                        inst.crownHeight = 12.0f * inst.scale;
                        inst.foliageColor[0] = 0.21f; inst.foliageColor[1] = 0.41f; inst.foliageColor[2] = 0.14f;
                        inst.snowDustAmount = 0.0f;
                        inst.windFlexibility = 0.85f;
                    } else if (specChoice < 2.1f) {
                        inst.species = FoliageSpecies::SILVER_BIRCH;
                        inst.scale = 1.0f + seed2 * 0.32f;
                        inst.trunkRadius = 0.36f * inst.scale;
                        inst.trunkHeight = 6.5f * inst.scale;
                        inst.crownRadius = 4.2f * inst.scale;
                        inst.crownHeight = 14.0f * inst.scale;
                        inst.foliageColor[0] = 0.34f; inst.foliageColor[1] = 0.54f; inst.foliageColor[2] = 0.20f;
                        inst.snowDustAmount = 0.0f;
                        inst.windFlexibility = 1.20f;
                    } else if (specChoice < 3.0f) {
                        inst.species = FoliageSpecies::EUROPEAN_BEECH;
                        inst.scale = 0.92f + seed2 * 0.38f;
                        inst.trunkRadius = 0.55f * inst.scale;
                        inst.trunkHeight = 5.5f * inst.scale;
                        inst.crownRadius = 5.5f * inst.scale;
                        inst.crownHeight = 13.5f * inst.scale;
                        inst.foliageColor[0] = 0.26f; inst.foliageColor[1] = 0.45f; inst.foliageColor[2] = 0.17f;
                        inst.snowDustAmount = 0.0f;
                        inst.windFlexibility = 0.82f;
                    } else {
                        inst.species = FoliageSpecies::MEADOW_GRASS;
                        inst.scale = 0.9f + seed2 * 0.6f;
                        inst.trunkRadius = 0.06f;
                        inst.trunkHeight = 0.0f;
                        inst.crownRadius = 1.4f * inst.scale;
                        inst.crownHeight = 1.05f * inst.scale;
                        inst.foliageColor[0] = 0.28f; inst.foliageColor[1] = 0.56f; inst.foliageColor[2] = 0.20f;
                        inst.snowDustAmount = 0.0f;
                        inst.windFlexibility = 1.55f;
                    }
                }

                instances.push_back(inst);

                // Add surrounding understory meadow grass tufts around lowland trees in fine zones
                if (!outerRingOnly && elev < 1100.0 && inst.species != FoliageSpecies::MEADOW_GRASS) {
                    for (int g = 0; g < 2; ++g) {
                        const double ga = inst.rotationRad + g * 2.4;
                        const double gx = jx + std::cos(ga) * 5.2;
                        const double gz = jz + std::sin(ga) * 5.2;
                        RoadSample grassRs;
                        if (world.roadNetwork.sampleRoadAt(gx, gz, grassRs)) {
                            if (grassRs.onRoadSurface || grassRs.distanceM < 12.0) continue;
                        }
                        FoliageInstance grass{};
                        grass.species = FoliageSpecies::MEADOW_GRASS;
                        grass.posX = static_cast<float>(gx);
                        grass.posY = static_cast<float>(elev - 0.05);
                        grass.posZ = static_cast<float>(gz);
                        grass.scale = 0.85f + seed2 * 0.45f;
                        grass.rotationRad = static_cast<float>(ga);
                        grass.trunkRadius = 0.05f;
                        grass.trunkHeight = 0.0f;
                        grass.crownRadius = 1.3f * grass.scale;
                        grass.crownHeight = 0.95f * grass.scale;
                        grass.foliageColor[0] = 0.30f; grass.foliageColor[1] = 0.54f; grass.foliageColor[2] = 0.21f;
                        grass.snowDustAmount = 0.0f;
                        grass.windFlexibility = 1.60f;
                        instances.push_back(grass);
                    }
                }
            }
        }
    };

    // Core Metro / Alpine / Seaport detailed woodlands
    sampleRegion(-5600.0, 7800.0, -7800.0, 7800.0, 105.0, false);
    // Regional European hub pockets (Zurich, Lille/London, Brussels/Ruhr, Milan, Madrid, Lisbon, Warsaw, Istanbul)
    sampleRegion( 12600.0, 15800.0,  11200.0, 14400.0, 145.0, true);
    sampleRegion( -5900.0, -3400.0, -15800.0,-12600.0, 145.0, true);
    sampleRegion( -5850.0, -3600.0, -21000.0,-18000.0, 155.0, true);
    sampleRegion(  9900.0, 13100.0, -14100.0,-10900.0, 145.0, true);
    sampleRegion( 15900.0, 19100.0,  20900.0, 24100.0, 145.0, true);
    sampleRegion( -4100.0, -1100.0,  14300.0, 17300.0, 155.0, true);
    sampleRegion( -5900.0, -4200.0,  15000.0, 18000.0, 155.0, true);
    sampleRegion( 18000.0, 21000.0,  -8300.0, -5300.0, 155.0, true);
    sampleRegion( 22000.0, 25000.0,  13000.0, 16000.0, 155.0, true);
    // Continental outer forest belt across 64x64 km Europe
    sampleRegion(-5900.0, 26000.0, -26000.0, 26000.0, 440.0, true);

    // 2. Metro Central courtyard & pocket park deciduous greenery inside city blocks
    for (int bz = -4; bz <= 3; ++bz) {
        for (int bx = -4; bx <= 3; ++bx) {
            if ((bx == -1 || bx == 0) && (bz == -1 || bz == 0)) continue;
            const double cx = bx * 210.0 + 105.0;
            const double cz = bz * 210.0 + 105.0;
            if (cx * cx + cz * cz > 1060.0 * 1060.0) continue;

            const double courtyardPts[2][2] = {{cx - 12.0, cz - 10.0}, {cx + 12.0, cz + 10.0}};
            for (int k = 0; k < 2; ++k) {
                const double tx = courtyardPts[k][0], tz = courtyardPts[k][1];
                if (!world.isClearForPropPlacement(tx, tz, 3.0, 3.0)) continue;
                GroundHit gh;
                if (!world.sampleGroundSurface(tx, tz, ContinentalTerrainWorld::kNoRefY, GroundLayerMask::ALL_WITH_WATER, gh)) continue;
                if (gh.waterDepthM > 0.01f || gh.onBridge || gh.inTunnel || gh.hitY < 2.5) continue;

                FoliageInstance parkTree{};
                parkTree.species = ((bx + bz + k) % 2 == 0) ? FoliageSpecies::EUROPEAN_OAK : FoliageSpecies::SILVER_BIRCH;
                parkTree.posX = static_cast<float>(tx);
                parkTree.posY = static_cast<float>(gh.hitY - 0.10);
                parkTree.posZ = static_cast<float>(tz);
                parkTree.scale = 0.85f;
                parkTree.rotationRad = static_cast<float>((bx * 1.1 + bz * 0.7 + k) * 0.9);
                parkTree.trunkRadius = 0.36f;
                parkTree.trunkHeight = 4.2f;
                parkTree.crownRadius = 4.4f;
                parkTree.crownHeight = 9.5f;
                parkTree.foliageColor[0] = (parkTree.species == FoliageSpecies::SILVER_BIRCH) ? 0.32f : 0.22f;
                parkTree.foliageColor[1] = (parkTree.species == FoliageSpecies::SILVER_BIRCH) ? 0.52f : 0.42f;
                parkTree.foliageColor[2] = 0.16f;
                parkTree.snowDustAmount = 0.0f;
                parkTree.windFlexibility = 0.90f;
                instances.push_back(parkTree);
            }
        }
    }

    // 3. Outer Pan-European Forests, Boreal Taiga, British Woodlands, Mediterranean Olive/Oak & Anatolian Hills
    for (double z = -19000.0; z <= 19000.0; z += 420.0) {
        for (double x = -19000.0; x <= 19000.0; x += 420.0) {
            if (x >= -5650.0 && x <= 7850.0 && z >= -7850.0 && z <= 7850.0) continue;

            const double jx = x + std::sin(x * 0.019 + z * 0.023) * 140.0;
            const double jz = z + std::cos(z * 0.017 - x * 0.029) * 140.0;
            if (!world.isClearForPropPlacement(jx, jz, 3.5, 3.5)) continue;

            GroundHit gh;
            if (!world.sampleGroundSurface(jx, jz, ContinentalTerrainWorld::kNoRefY, GroundLayerMask::ALL_WITH_WATER, gh)) {
                continue;
            }
            if (gh.waterDepthM > 0.01f || gh.onBridge || gh.inTunnel || gh.onRunwayOrQuay) continue;
            if (gh.hitY < 2.8 || gh.hitY > 2150.0 || gh.normalY < 0.62f) continue;

            const double elev = gh.hitY;
            const float seed = std::abs(std::sin(static_cast<float>(jx * 0.013f + jz * 0.027f)));
            const float seed2 = std::abs(std::cos(static_cast<float>(jx * 0.021f - jz * 0.011f)));

            FoliageInstance inst{};
            inst.posX = static_cast<float>(jx);
            inst.posY = static_cast<float>(elev - 0.12);
            inst.posZ = static_cast<float>(jz);
            inst.rotationRad = seed * 6.283185f;

            if (elev > 1300.0 || jz < -12500.0) {
                inst.species = (elev > 1300.0) ? FoliageSpecies::SNOW_PINE : FoliageSpecies::ALPINE_PINE;
                inst.scale = 0.90f + seed * 0.45f;
                inst.trunkRadius = 0.45f * inst.scale;
                inst.trunkHeight = 4.4f * inst.scale;
                inst.crownRadius = 3.5f * inst.scale;
                inst.crownHeight = 15.5f * inst.scale;
                inst.foliageColor[0] = 0.15f; inst.foliageColor[1] = 0.30f; inst.foliageColor[2] = 0.17f;
                inst.snowDustAmount = (elev > 1300.0) ? 0.55f : 0.12f;
                inst.windFlexibility = 0.75f;
            } else if (seed2 > 0.50f) {
                inst.species = FoliageSpecies::EUROPEAN_OAK;
                inst.scale = 0.95f + seed * 0.35f;
                inst.trunkRadius = 0.58f * inst.scale;
                inst.trunkHeight = 5.0f * inst.scale;
                inst.crownRadius = 6.0f * inst.scale;
                inst.crownHeight = 12.0f * inst.scale;
                inst.foliageColor[0] = 0.22f; inst.foliageColor[1] = 0.41f; inst.foliageColor[2] = 0.15f;
                inst.windFlexibility = 0.85f;
            } else {
                inst.species = FoliageSpecies::SILVER_BIRCH;
                inst.scale = 1.0f + seed * 0.30f;
                inst.trunkRadius = 0.36f * inst.scale;
                inst.trunkHeight = 6.2f * inst.scale;
                inst.crownRadius = 4.2f * inst.scale;
                inst.crownHeight = 13.5f * inst.scale;
                inst.foliageColor[0] = 0.33f; inst.foliageColor[1] = 0.52f; inst.foliageColor[2] = 0.20f;
                inst.windFlexibility = 1.15f;
            }
            instances.push_back(inst);
        }
    }
}

void FoliageSystem::evaluateWindDisplacement(float worldX, float worldY, float worldZ, float baseY,
                                            float windDirX, float windDirZ, float windSpeed, float timeSec,
                                            float flexFactor, float outDisplacement[3]) const {
    const float heightAboveGround = std::max(0.0f, worldY - baseY);

    // Quadratic trunk bend (rigid base, high sway at top)
    const float bendStrength = heightAboveGround * heightAboveGround * 0.0022f * flexFactor;

    // Harmonic gusts and swaying waves
    const float gust = std::sin(worldX * 0.025f + worldZ * 0.018f + timeSec * 1.8f) * 0.35f +
                       std::sin(worldX * 0.075f - worldZ * 0.065f + timeSec * 3.4f) * 0.15f;
    const float effectiveWind = (windSpeed + gust * windSpeed);

    // Primary trunk sway along wind vector
    outDisplacement[0] = windDirX * bendStrength * effectiveWind;
    outDisplacement[2] = windDirZ * bendStrength * effectiveWind;

    // Secondary perpendicular branch/foliage flutter (anchored at base height = 0)
    const float heightWeight = std::min(1.0f, heightAboveGround * 0.45f);
    const float flutter = std::sin(heightAboveGround * 2.5f + timeSec * 5.0f) * 0.06f * flexFactor * windSpeed * heightWeight;
    outDisplacement[0] += -windDirZ * flutter;
    outDisplacement[2] +=  windDirX * flutter;

    // Vertical compression from bending: tree dips slightly when bending
    const float horizDispSq = outDisplacement[0] * outDisplacement[0] + outDisplacement[2] * outDisplacement[2];
    outDisplacement[1] = -std::min(heightAboveGround * 0.25f, horizDispSq * 0.02f);
}

bool FoliageSystem::checkTrunkCollision(double x, double y, double z, double radiusM, double& pushX, double& pushZ) const {
    pushX = 0.0; pushZ = 0.0;
    for (const auto& inst : instances) {
        if (inst.species == FoliageSpecies::MEADOW_GRASS || inst.species == FoliageSpecies::HIGHLAND_SCRUB) continue;
        if (y < inst.posY - 1.0f || y > inst.posY + inst.trunkHeight + 1.0f) continue;

        const double dx = x - inst.posX;
        const double dz = z - inst.posZ;
        const double d2 = dx * dx + dz * dz;
        const double totalR = inst.trunkRadius + radiusM;
        if (d2 < totalR * totalR && d2 > 1e-6) {
            const double dist = std::sqrt(d2);
            const double overlap = totalR - dist;
            pushX = (dx / dist) * overlap;
            pushZ = (dz / dist) * overlap;
            return true;
        }
    }
    return false;
}

bool FoliageSystem::buildCellFoliageMesh(double cellOriginX, double cellOriginZ, double cellSizeM,
                                        float windTimeSec, float windSpeed, float windDirX, float windDirZ,
                                        RichMeshData& outMesh) const {
    std::vector<float> verts;
    std::vector<int32_t> inds;
    verts.reserve(16384);
    inds.reserve(16384);

    // Encode GPU wind sway flexibility weight in vertex attribute 2's W channel (.w)
    auto windParam = [](float hAboveBase, float flex) -> float {
        const float h = std::max(0.0f, hAboveBase);
        return h * h * 0.0022f * flex + std::min(1.0f, h * 0.15f) * 0.04f * flex;
    };

    auto appendTri = [&](float x0, float y0, float z0, float w0,
                         float x1, float y1, float z1, float w1,
                         float x2, float y2, float z2, float w2,
                         float nx, float ny, float nz, float r, float g, float b) {
        const int32_t base = static_cast<int32_t>(verts.size() / 10);
        const float tv[3][10] = {
            {x0, y0, z0, nx, ny, nz, r, g, b, w0},
            {x1, y1, z1, nx, ny, nz, r, g, b, w1},
            {x2, y2, z2, nx, ny, nz, r, g, b, w2}
        };
        for (int i = 0; i < 3; ++i) verts.insert(verts.end(), tv[i], tv[i] + 10);
        inds.push_back(base + 0); inds.push_back(base + 1); inds.push_back(base + 2);
    };

    auto appendQuad = [&](float x0, float y0, float z0, float w0,
                          float x1, float y1, float z1, float w1,
                          float x2, float y2, float z2, float w2,
                          float x3, float y3, float z3, float w3,
                          float nx, float ny, float nz, float r, float g, float b) {
        const int32_t base = static_cast<int32_t>(verts.size() / 10);
        const float qv[4][10] = {
            {x0, y0, z0, nx, ny, nz, r, g, b, w0},
            {x1, y1, z1, nx, ny, nz, r, g, b, w1},
            {x2, y2, z2, nx, ny, nz, r, g, b, w2},
            {x3, y3, z3, nx, ny, nz, r, g, b, w3}
        };
        for (int i = 0; i < 4; ++i) verts.insert(verts.end(), qv[i], qv[i] + 10);
        inds.push_back(base + 0); inds.push_back(base + 1); inds.push_back(base + 2);
        inds.push_back(base + 0); inds.push_back(base + 2); inds.push_back(base + 3);
    };

    const bool applyCpuWind = (windTimeSec > 1e-4f && windSpeed > 1e-4f);

    for (const auto& inst : instances) {
        if (inst.posX < cellOriginX || inst.posX > cellOriginX + cellSizeM) continue;
        if (inst.posZ < cellOriginZ || inst.posZ > cellOriginZ + cellSizeM) continue;

        const float lx = static_cast<float>(inst.posX - cellOriginX);
        const float lz = static_cast<float>(inst.posZ - cellOriginZ);
        const float by = inst.posY;

        if (inst.species == FoliageSpecies::MEADOW_GRASS) {
            float dispTop[3] = {0.0f, 0.0f, 0.0f};
            if (applyCpuWind) {
                evaluateWindDisplacement(inst.posX, by + inst.crownHeight, inst.posZ, by,
                                         windDirX, windDirZ, windSpeed, windTimeSec, inst.windFlexibility, dispTop);
            }
            const float r = inst.crownRadius * 0.5f;
            const float h = inst.crownHeight;
            const float gr = inst.foliageColor[0], gg = inst.foliageColor[1], gb = inst.foliageColor[2];
            const float wTip = std::max(0.08f, windParam(h * 3.0f, inst.windFlexibility));

            // Double-sided crossed grass blades
            appendQuad(lx - r, by, lz, 0.0f, lx + r, by, lz, 0.0f,
                       lx + r + dispTop[0], by + h + dispTop[1], lz + dispTop[2], wTip,
                       lx - r + dispTop[0], by + h + dispTop[1], lz + dispTop[2], wTip,
                       0.0f, 0.85f, 0.52f, gr, gg, gb);
            appendQuad(lx + r, by, lz, 0.0f, lx - r, by, lz, 0.0f,
                       lx - r + dispTop[0], by + h + dispTop[1], lz + dispTop[2], wTip,
                       lx + r + dispTop[0], by + h + dispTop[1], lz + dispTop[2], wTip,
                       0.0f, 0.85f, -0.52f, gr, gg, gb);

            appendQuad(lx, by, lz - r, 0.0f, lx, by, lz + r, 0.0f,
                       lx + dispTop[0], by + h + dispTop[1], lz + r + dispTop[2], wTip,
                       lx + dispTop[0], by + h + dispTop[1], lz - r + dispTop[2], wTip,
                       0.52f, 0.85f, 0.0f, gr * 0.92f, gg * 0.94f, gb * 0.92f);
            appendQuad(lx, by, lz + r, 0.0f, lx, by, lz - r, 0.0f,
                       lx + dispTop[0], by + h + dispTop[1], lz - r + dispTop[2], wTip,
                       lx + dispTop[0], by + h + dispTop[1], lz + r + dispTop[2], wTip,
                       -0.52f, 0.85f, 0.0f, gr * 0.92f, gg * 0.94f, gb * 0.92f);
            continue;
        }

        // Tree trunk (6-sided tapered cylinder)
        const float tr = inst.trunkRadius;
        const float th = inst.trunkHeight;
        const float barkR = (inst.species == FoliageSpecies::SILVER_BIRCH) ? 0.78f : 0.28f;
        const float barkG = (inst.species == FoliageSpecies::SILVER_BIRCH) ? 0.78f : 0.22f;
        const float barkB = (inst.species == FoliageSpecies::SILVER_BIRCH) ? 0.76f : 0.18f;

        float dispTrunkTop[3] = {0.0f, 0.0f, 0.0f};
        if (applyCpuWind) {
            evaluateWindDisplacement(inst.posX, by + th, inst.posZ, by,
                                     windDirX, windDirZ, windSpeed, windTimeSec, inst.windFlexibility * 0.45f, dispTrunkTop);
        }
        const float wTrunkTop = windParam(th, inst.windFlexibility * 0.45f);

        constexpr int kSides = 6;
        for (int i = 0; i < kSides; ++i) {
            const float a0 = (i / static_cast<float>(kSides)) * 6.283185f;
            const float a1 = ((i + 1) / static_cast<float>(kSides)) * 6.283185f;
            const float x0 = std::cos(a0) * tr, z0 = std::sin(a0) * tr;
            const float x1 = std::cos(a1) * tr, z1 = std::sin(a1) * tr;
            const float nx = std::cos((a0 + a1) * 0.5f), nz = std::sin((a0 + a1) * 0.5f);

            appendQuad(lx + x0, by, lz + z0, 0.0f,
                       lx + x1, by, lz + z1, 0.0f,
                       lx + x1 * 0.75f + dispTrunkTop[0], by + th + dispTrunkTop[1], lz + z1 * 0.75f + dispTrunkTop[2], wTrunkTop,
                       lx + x0 * 0.75f + dispTrunkTop[0], by + th + dispTrunkTop[1], lz + z0 * 0.75f + dispTrunkTop[2], wTrunkTop,
                       nx, 0.0f, nz, barkR, barkG, barkB);
        }

        // Tree Crown (Tiered conical foliage for pines, multi-layer broadleaf / scrub)
        float dispCrownTop[3] = {0.0f, 0.0f, 0.0f};
        if (applyCpuWind) {
            evaluateWindDisplacement(inst.posX, by + th + inst.crownHeight, inst.posZ, by,
                                     windDirX, windDirZ, windSpeed, windTimeSec, inst.windFlexibility, dispCrownTop);
        }
        const float wCrownTop = windParam(th + inst.crownHeight, inst.windFlexibility);

        const float cr = inst.crownRadius;
        const float ch = inst.crownHeight;
        float fr = inst.foliageColor[0], fg = inst.foliageColor[1], fb = inst.foliageColor[2];
        if (inst.snowDustAmount > 0.05f) {
            fr = fr * (1.0f - inst.snowDustAmount) + 0.92f * inst.snowDustAmount;
            fg = fg * (1.0f - inst.snowDustAmount) + 0.95f * inst.snowDustAmount;
            fb = fb * (1.0f - inst.snowDustAmount) + 0.98f * inst.snowDustAmount;
        }

        if (inst.species == FoliageSpecies::ALPINE_PINE || inst.species == FoliageSpecies::SNOW_PINE) {
            constexpr int kTiers = 3;
            for (int t = 0; t < kTiers; ++t) {
                const float tFrac = t / static_cast<float>(kTiers);
                const float tBaseY = by + th + tFrac * (ch * 0.75f);
                const float tTopY = tBaseY + (ch / kTiers) * 1.35f;
                const float tierR = cr * (1.0f - tFrac * 0.35f);
                const float tierFlex = inst.windFlexibility * (0.5f + 0.5f * tFrac);

                float dispMid[3] = {0.0f, 0.0f, 0.0f};
                if (applyCpuWind) {
                    evaluateWindDisplacement(inst.posX, tBaseY, inst.posZ, by,
                                             windDirX, windDirZ, windSpeed, windTimeSec, tierFlex, dispMid);
                }
                const float wMid = windParam(tBaseY - by, tierFlex);

                for (int s = 0; s < 6; ++s) {
                    const float a0 = (s / 6.0f) * 6.283185f;
                    const float a1 = ((s + 1) / 6.0f) * 6.283185f;
                    const float midA = (a0 + a1) * 0.5f;
                    const float x0 = std::cos(a0) * tierR, z0 = std::sin(a0) * tierR;
                    const float x1 = std::cos(a1) * tierR, z1 = std::sin(a1) * tierR;

                    appendTri(lx + x1 + dispMid[0], tBaseY + dispMid[1], lz + z1 + dispMid[2], wMid,
                              lx + x0 + dispMid[0], tBaseY + dispMid[1], lz + z0 + dispMid[2], wMid,
                              lx + dispCrownTop[0], tTopY + dispCrownTop[1], lz + dispCrownTop[2], wCrownTop,
                              std::cos(midA) * 0.707f, 0.707f, std::sin(midA) * 0.707f, fr, fg, fb);
                }
            }
        } else {
            // Broadleaf Crown (Oak / Birch / Beech) & Highland Scrub
            constexpr int kCrownLayers = 3;
            const float cyCenter = by + th + ch * 0.5f;
            for (int l = 0; l < kCrownLayers; ++l) {
                const float y0 = cyCenter - ch * 0.45f + l * (ch * 0.30f);
                const float y1 = y0 + ch * 0.35f;
                const float r0 = cr * std::sin((l + 0.5f) / kCrownLayers * 3.14159f);
                const float r1 = std::max(0.25f, cr * std::sin((l + 1.25f) / kCrownLayers * 3.14159f));

                float disp0[3] = {0.0f, 0.0f, 0.0f}, disp1[3] = {0.0f, 0.0f, 0.0f};
                if (applyCpuWind) {
                    evaluateWindDisplacement(inst.posX, y0, inst.posZ, by, windDirX, windDirZ, windSpeed, windTimeSec, inst.windFlexibility, disp0);
                    evaluateWindDisplacement(inst.posX, y1, inst.posZ, by, windDirX, windDirZ, windSpeed, windTimeSec, inst.windFlexibility, disp1);
                }
                const float w0 = windParam(y0 - by, inst.windFlexibility);
                const float w1 = windParam(y1 - by, inst.windFlexibility);

                for (int s = 0; s < 8; ++s) {
                    const float a0 = (s / 8.0f) * 6.283185f;
                    const float a1 = ((s + 1) / 8.0f) * 6.283185f;
                    const float midA = (a0 + a1) * 0.5f;
                    appendQuad(lx + std::cos(a0) * r0 + disp0[0], y0 + disp0[1], lz + std::sin(a0) * r0 + disp0[2], w0,
                               lx + std::cos(a1) * r0 + disp0[0], y0 + disp0[1], lz + std::sin(a1) * r0 + disp0[2], w0,
                               lx + std::cos(a1) * r1 + disp1[0], y1 + disp1[1], lz + std::sin(a1) * r1 + disp1[2], w1,
                               lx + std::cos(a0) * r1 + disp1[0], y1 + disp1[1], lz + std::sin(a0) * r1 + disp1[2], w1,
                               std::cos(midA) * 0.85f, 0.52f, std::sin(midA) * 0.85f, fr, fg, fb);
                }
            }
        }
    }

    if (inds.empty()) return false;
    outMesh.vertexCount = static_cast<int32_t>(verts.size() / 10);
    outMesh.indexCount = static_cast<int32_t>(inds.size());
    outMesh.vertices10 = std::move(verts);
    outMesh.indices = std::move(inds);
    return true;
}

} // namespace gwts
