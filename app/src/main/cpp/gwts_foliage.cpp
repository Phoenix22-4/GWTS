#include "gwts_foliage.hpp"
#include <algorithm>
#include <cmath>

namespace gwts {

void FoliageSystem::populateWorldFoliage(const ContinentalTerrainWorld& world) {
    instances.clear();
    instances.reserve(4096);

    // Grid sampling across rural and mountain sectors
    // We skip ocean (X < -5800), metro center (abs(X) < 900 && abs(Z) < 900), and water bodies
    for (double z = -8000.0; z <= 8000.0; z += 120.0) {
        for (double x = -5500.0; x <= 8000.0; x += 120.0) {
            // Jitter position deterministically
            const double jx = x + std::sin(x * 0.031 + z * 0.017) * 45.0;
            const double jz = z + std::cos(z * 0.029 - x * 0.019) * 45.0;

            // Skip urban core
            if (std::abs(jx) < 950.0 && std::abs(jz) < 950.0) continue;

            // Sample ground
            const double elev = world.sampleTerrainHeight(jx, jz);
            if (elev < 1.5) continue; // In ocean or shoreline water

            // Check if road is here
            RoadSample rs;
            if (world.roadNetwork.sampleRoadAt(jx, jz, rs) && rs.onRoadSurface) continue;

            FoliageInstance inst{};
            inst.posX = static_cast<float>(jx);
            inst.posY = static_cast<float>(elev);
            inst.posZ = static_cast<float>(jz);

            const float seed = std::abs(std::sin(static_cast<float>(jx * 0.013f + jz * 0.027f)));
            inst.rotationRad = seed * 6.283185f;

            if (elev > 1350.0) {
                // High Alpine Peaks -> Snow-dusted Conifers & Highland Scrub
                if (seed > 0.35f) {
                    inst.species = FoliageSpecies::SNOW_PINE;
                    inst.scale = 0.85f + seed * 0.45f;
                    inst.trunkRadius = 0.42f * inst.scale;
                    inst.trunkHeight = 4.0f * inst.scale;
                    inst.crownRadius = 3.2f * inst.scale;
                    inst.crownHeight = 14.0f * inst.scale;
                    inst.foliageColor[0] = 0.16f; inst.foliageColor[1] = 0.28f; inst.foliageColor[2] = 0.18f;
                    inst.snowDustAmount = std::clamp(static_cast<float>((elev - 1350.0) / 450.0), 0.25f, 1.0f);
                    inst.windFlexibility = 0.65f;
                } else {
                    inst.species = FoliageSpecies::HIGHLAND_SCRUB;
                    inst.scale = 0.6f + seed * 0.5f;
                    inst.trunkRadius = 0.15f * inst.scale;
                    inst.trunkHeight = 0.4f * inst.scale;
                    inst.crownRadius = 1.4f * inst.scale;
                    inst.crownHeight = 1.2f * inst.scale;
                    inst.foliageColor[0] = 0.38f; inst.foliageColor[1] = 0.32f; inst.foliageColor[2] = 0.26f; // Alpine heather
                    inst.snowDustAmount = 0.4f;
                    inst.windFlexibility = 0.35f;
                }
            } else if (elev > 950.0) {
                // Mid-Alpine Slopes -> Alpine Pine (Norway Spruce / Scots Pine)
                inst.species = FoliageSpecies::ALPINE_PINE;
                inst.scale = 0.90f + seed * 0.40f;
                inst.trunkRadius = 0.48f * inst.scale;
                inst.trunkHeight = 4.5f * inst.scale;
                inst.crownRadius = 3.6f * inst.scale;
                inst.crownHeight = 16.5f * inst.scale;
                inst.foliageColor[0] = 0.14f; inst.foliageColor[1] = 0.32f; inst.foliageColor[2] = 0.16f;
                inst.snowDustAmount = 0.0f;
                inst.windFlexibility = 0.75f;
            } else {
                // European Lowlands & River Valleys -> Oak, Birch, Beech & Meadow Grass
                const float specChoice = seed * 4.0f;
                if (specChoice < 1.2f) {
                    inst.species = FoliageSpecies::EUROPEAN_OAK;
                    inst.scale = 0.95f + seed * 0.35f;
                    inst.trunkRadius = 0.62f * inst.scale;
                    inst.trunkHeight = 5.0f * inst.scale;
                    inst.crownRadius = 6.2f * inst.scale;
                    inst.crownHeight = 12.0f * inst.scale;
                    inst.foliageColor[0] = 0.22f; inst.foliageColor[1] = 0.42f; inst.foliageColor[2] = 0.15f;
                    inst.snowDustAmount = 0.0f;
                    inst.windFlexibility = 0.85f;
                } else if (specChoice < 2.3f) {
                    inst.species = FoliageSpecies::SILVER_BIRCH;
                    inst.scale = 1.0f + seed * 0.30f;
                    inst.trunkRadius = 0.36f * inst.scale;
                    inst.trunkHeight = 6.5f * inst.scale;
                    inst.crownRadius = 4.2f * inst.scale;
                    inst.crownHeight = 14.0f * inst.scale;
                    inst.foliageColor[0] = 0.32f; inst.foliageColor[1] = 0.52f; inst.foliageColor[2] = 0.20f; // Bright spring green
                    inst.snowDustAmount = 0.0f;
                    inst.windFlexibility = 1.15f; // Birches are very flexible in wind!
                } else if (specChoice < 3.2f) {
                    inst.species = FoliageSpecies::EUROPEAN_BEECH;
                    inst.scale = 0.90f + seed * 0.40f;
                    inst.trunkRadius = 0.55f * inst.scale;
                    inst.trunkHeight = 5.5f * inst.scale;
                    inst.crownRadius = 5.5f * inst.scale;
                    inst.crownHeight = 13.5f * inst.scale;
                    inst.foliageColor[0] = 0.26f; inst.foliageColor[1] = 0.46f; inst.foliageColor[2] = 0.18f;
                    inst.snowDustAmount = 0.0f;
                    inst.windFlexibility = 0.80f;
                } else {
                    inst.species = FoliageSpecies::MEADOW_GRASS;
                    inst.scale = 0.8f + seed * 0.6f;
                    inst.trunkRadius = 0.08f;
                    inst.trunkHeight = 0.0f;
                    inst.crownRadius = 1.2f * inst.scale;
                    inst.crownHeight = 0.8f * inst.scale;
                    inst.foliageColor[0] = 0.30f; inst.foliageColor[1] = 0.55f; inst.foliageColor[2] = 0.22f;
                    inst.snowDustAmount = 0.0f;
                    inst.windFlexibility = 1.45f; // Grass ripples heavily with wind!
                }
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

    // Secondary perpendicular branch/foliage flutter
    const float flutter = std::sin(heightAboveGround * 2.5f + timeSec * 5.0f) * 0.06f * flexFactor * windSpeed;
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

    auto appendTri = [&](float x0, float y0, float z0, float x1, float y1, float z1, float x2, float y2, float z2,
                         float nx, float ny, float nz, float r, float g, float b, float u, float v) {
        const int32_t base = static_cast<int32_t>(verts.size() / 10);
        const float tv[3][10] = {
            {x0, y0, z0, nx, ny, nz, r, g, b, u},
            {x1, y1, z1, nx, ny, nz, r, g, b, u + v},
            {x2, y2, z2, nx, ny, nz, r, g, b, v}
        };
        for (int i = 0; i < 3; ++i) verts.insert(verts.end(), tv[i], tv[i] + 10);
        inds.push_back(base + 0); inds.push_back(base + 1); inds.push_back(base + 2);
    };

    auto appendQuad = [&](float x0, float y0, float z0, float x1, float y1, float z1,
                          float x2, float y2, float z2, float x3, float y3, float z3,
                          float nx, float ny, float nz, float r, float g, float b) {
        const int32_t base = static_cast<int32_t>(verts.size() / 10);
        const float qv[4][10] = {
            {x0, y0, z0, nx, ny, nz, r, g, b, 0.0f},
            {x1, y1, z1, nx, ny, nz, r, g, b, 1.0f},
            {x2, y2, z2, nx, ny, nz, r, g, b, 2.0f},
            {x3, y3, z3, nx, ny, nz, r, g, b, 1.0f}
        };
        for (int i = 0; i < 4; ++i) verts.insert(verts.end(), qv[i], qv[i] + 10);
        inds.push_back(base + 0); inds.push_back(base + 1); inds.push_back(base + 2);
        inds.push_back(base + 0); inds.push_back(base + 2); inds.push_back(base + 3);
    };

    for (const auto& inst : instances) {
        if (inst.posX < cellOriginX || inst.posX > cellOriginX + cellSizeM) continue;
        if (inst.posZ < cellOriginZ || inst.posZ > cellOriginZ + cellSizeM) continue;

        const float lx = static_cast<float>(inst.posX - cellOriginX);
        const float lz = static_cast<float>(inst.posZ - cellOriginZ);
        const float by = inst.posY;

        if (inst.species == FoliageSpecies::MEADOW_GRASS) {
            // Crossed grass blades with wind flutter
            float dispTop[3];
            evaluateWindDisplacement(inst.posX, by + inst.crownHeight, inst.posZ, by,
                                     windDirX, windDirZ, windSpeed, windTimeSec, inst.windFlexibility, dispTop);
            const float r = inst.crownRadius * 0.5f;
            const float h = inst.crownHeight;
            const float gr = inst.foliageColor[0], gg = inst.foliageColor[1], gb = inst.foliageColor[2];

            // Blade 1
            appendQuad(lx - r, by, lz, lx + r, by, lz,
                       lx + r + dispTop[0], by + h + dispTop[1], lz + dispTop[2],
                       lx - r + dispTop[0], by + h + dispTop[1], lz + dispTop[2],
                       0.0f, 1.0f, 0.0f, gr, gg, gb);
            // Blade 2 (perpendicular cross)
            appendQuad(lx, by, lz - r, lx, by, lz + r,
                       lx + dispTop[0], by + h + dispTop[1], lz + r + dispTop[2],
                       lx + dispTop[0], by + h + dispTop[1], lz - r + dispTop[2],
                       0.0f, 1.0f, 0.0f, gr * 0.9f, gg * 0.9f, gb * 0.9f);
            continue;
        }

        // Tree trunk (6-sided cylinder)
        const float tr = inst.trunkRadius;
        const float th = inst.trunkHeight;
        const float barkR = (inst.species == FoliageSpecies::SILVER_BIRCH) ? 0.78f : 0.28f;
        const float barkG = (inst.species == FoliageSpecies::SILVER_BIRCH) ? 0.78f : 0.22f;
        const float barkB = (inst.species == FoliageSpecies::SILVER_BIRCH) ? 0.76f : 0.18f;

        float dispTrunkTop[3];
        evaluateWindDisplacement(inst.posX, by + th, inst.posZ, by,
                                 windDirX, windDirZ, windSpeed, windTimeSec, inst.windFlexibility * 0.45f, dispTrunkTop);

        constexpr int kSides = 6;
        for (int i = 0; i < kSides; ++i) {
            const float a0 = (i / static_cast<float>(kSides)) * 6.283185f;
            const float a1 = ((i + 1) / static_cast<float>(kSides)) * 6.283185f;
            const float x0 = std::cos(a0) * tr, z0 = std::sin(a0) * tr;
            const float x1 = std::cos(a1) * tr, z1 = std::sin(a1) * tr;

            appendQuad(lx + x0, by, lz + z0,
                       lx + x1, by, lz + z1,
                       lx + x1 + dispTrunkTop[0], by + th + dispTrunkTop[1], lz + z1 + dispTrunkTop[2],
                       lx + x0 + dispTrunkTop[0], by + th + dispTrunkTop[1], lz + z0 + dispTrunkTop[2],
                       (x0 + x1) * 0.5f, 0.0f, (z0 + z1) * 0.5f, barkR, barkG, barkB);
        }

        // Tree Crown (Tiered conical foliage for pines, spherical cluster for broadleaf)
        float dispCrownTop[3];
        evaluateWindDisplacement(inst.posX, by + th + inst.crownHeight, inst.posZ, by,
                                 windDirX, windDirZ, windSpeed, windTimeSec, inst.windFlexibility, dispCrownTop);

        const float cr = inst.crownRadius;
        const float ch = inst.crownHeight;
        float fr = inst.foliageColor[0], fg = inst.foliageColor[1], fb = inst.foliageColor[2];
        if (inst.snowDustAmount > 0.05f) {
            // Blend top snow dusting
            fr = fr * (1.0f - inst.snowDustAmount) + 0.92f * inst.snowDustAmount;
            fg = fg * (1.0f - inst.snowDustAmount) + 0.95f * inst.snowDustAmount;
            fb = fb * (1.0f - inst.snowDustAmount) + 0.98f * inst.snowDustAmount;
        }

        if (inst.species == FoliageSpecies::ALPINE_PINE || inst.species == FoliageSpecies::SNOW_PINE) {
            // Tiered conical conifer tiers (3 stacked cones)
            constexpr int kTiers = 3;
            for (int t = 0; t < kTiers; ++t) {
                const float tFrac = t / static_cast<float>(kTiers);
                const float tBaseY = by + th + tFrac * (ch * 0.75f);
                const float tTopY = tBaseY + (ch / kTiers) * 1.35f;
                const float tierR = cr * (1.0f - tFrac * 0.35f);

                float dispMid[3];
                evaluateWindDisplacement(inst.posX, tBaseY, inst.posZ, by,
                                         windDirX, windDirZ, windSpeed, windTimeSec, inst.windFlexibility * (0.5f + 0.5f * tFrac), dispMid);

                for (int s = 0; s < 6; ++s) {
                    const float a0 = (s / 6.0f) * 6.283185f;
                    const float a1 = ((s + 1) / 6.0f) * 6.283185f;
                    const float x0 = std::cos(a0) * tierR, z0 = std::sin(a0) * tierR;
                    const float x1 = std::cos(a1) * tierR, z1 = std::sin(a1) * tierR;

                    appendTri(lx + x0 + dispMid[0], tBaseY + dispMid[1], lz + z0 + dispMid[2],
                              lx + x1 + dispMid[0], tBaseY + dispMid[1], lz + z1 + dispMid[2],
                              lx + dispCrownTop[0], tTopY + dispCrownTop[1], lz + dispCrownTop[2],
                              0.0f, 0.707f, 0.707f, fr, fg, fb, 0.5f, 0.5f);
                }
            }
        } else {
            // Broadleaf Crown (Oak / Birch / Beech): 8-faceted rounded crown
            constexpr int kCrownLayers = 3;
            const float cyCenter = by + th + ch * 0.5f;
            for (int l = 0; l < kCrownLayers; ++l) {
                const float y0 = cyCenter - ch * 0.45f + l * (ch * 0.45f);
                const float y1 = y0 + ch * 0.45f;
                const float r0 = cr * std::sin((l + 0.5f) / kCrownLayers * 3.14159f);
                const float r1 = cr * std::sin((l + 1.5f) / kCrownLayers * 3.14159f);

                float disp0[3], disp1[3];
                evaluateWindDisplacement(inst.posX, y0, inst.posZ, by, windDirX, windDirZ, windSpeed, windTimeSec, inst.windFlexibility, disp0);
                evaluateWindDisplacement(inst.posX, y1, inst.posZ, by, windDirX, windDirZ, windSpeed, windTimeSec, inst.windFlexibility, disp1);

                for (int s = 0; s < 8; ++s) {
                    const float a0 = (s / 8.0f) * 6.283185f;
                    const float a1 = ((s + 1) / 8.0f) * 6.283185f;
                    appendQuad(lx + std::cos(a0) * r0 + disp0[0], y0 + disp0[1], lz + std::sin(a0) * r0 + disp0[2],
                               lx + std::cos(a1) * r0 + disp0[0], y0 + disp0[1], lz + std::sin(a1) * r0 + disp0[2],
                               lx + std::cos(a1) * r1 + disp1[0], y1 + disp1[1], lz + std::sin(a1) * r1 + disp1[2],
                               lx + std::cos(a0) * r1 + disp0[0], y1 + disp1[1], lz + std::sin(a0) * r1 + disp0[2],
                               std::cos(a0), 0.5f, std::sin(a0), fr, fg, fb);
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
