#include "gwts_urban_builder.hpp"
#include <algorithm>
#include <cmath>

namespace gwts {

void UrbanBuilder::placeBuilding(BuildingType type, double cx, double cz, double wx, double lz, double hy,
                                 float rotRad, const float facade[3], bool storefront, bool loadingDock,
                                 const ContinentalTerrainWorld& world) {
    // Reject any placement intersecting a road, junction apron, bridge, tunnel, rail corridor, runway, or water
    if (!world.isClearForPropPlacement(cx, cz, wx * 0.5, lz * 0.5)) {
        return;
    }

    // Sample lowest ground corner to prevent floating foundations on sloped ground
    const double hw = wx * 0.5, hl = lz * 0.5;
    double minY = 1e9;
    const double cX[4] = {cx - hw, cx + hw, cx + hw, cx - hw};
    const double cZ[4] = {cz - hl, cz - hl, cz + hl, cz + hl};
    for (int i = 0; i < 4; ++i) {
        const double cornerY = world.sampleTerrainHeight(cX[i], cZ[i]);
        if (cornerY < 2.2) return;
        minY = std::min(minY, cornerY);
    }
    const double foundationY = minY - 0.60; // 0.6m buried skirt

    UrbanBuilding b{};
    b.id = static_cast<int32_t>(buildings.size());
    b.type = type;
    b.originX = cx;
    b.originZ = cz;
    b.foundationY = foundationY;
    b.widthX = wx;
    b.lengthZ = lz;
    b.heightY = hy + (minY - foundationY);
    b.rotationRad = rotRad;
    b.facadeColor[0] = facade[0];
    b.facadeColor[1] = facade[1];
    b.facadeColor[2] = facade[2];
    b.windowColor[0] = 0.20f;
    b.windowColor[1] = 0.34f;
    b.windowColor[2] = 0.48f;
    b.hasStorefront = storefront;
    b.hasLoadingDock = loadingDock;

    buildings.push_back(b);
}

void UrbanBuilder::buildCityParcels(const ContinentalTerrainWorld& world) {
    buildings.clear();
    buildings.reserve(256);

    // Metro Central City blocks: streets lie at k*210m, so block interiors are centered at (bx*210 + 105, bz*210 + 105)
    const float aptColors[4][3] = {
        {0.82f, 0.78f, 0.72f}, // Parisian cream limestone
        {0.74f, 0.48f, 0.38f}, // European red brick
        {0.86f, 0.84f, 0.80f}, // Berlin white stucco
        {0.68f, 0.64f, 0.60f}  // Zurich warm sandstone
    };

    int colorIdx = 0;
    for (int bz = -4; bz <= 3; ++bz) {
        for (int bx = -4; bx <= 3; ++bx) {
            // Keep M1 / E50 interchange blocks clear near core ramps
            if ((bx == -1 || bx == 0) && (bz == -1 || bz == 0)) continue;

            const double blockCenterX = bx * 210.0 + 105.0;
            const double blockCenterZ = bz * 210.0 + 105.0;

            // Skip blocks outside the Metro Ring arterial
            if (blockCenterX * blockCenterX + blockCenterZ * blockCenterZ > 1060.0 * 1060.0) continue;

            // Place 4 perimeter buildings set neatly behind 8.5m sidewalks/curbs
            placeBuilding(BuildingType::CENTRAL_APARTMENT, blockCenterX, blockCenterZ - 58.0, 72.0, 28.0, 21.0 + ((bx + bz) & 3) * 3.0, 0.0f,
                          aptColors[colorIdx % 4], true, false, world);
            colorIdx++;
            placeBuilding(BuildingType::CENTRAL_APARTMENT, blockCenterX, blockCenterZ + 58.0, 72.0, 28.0, 23.0 + (colorIdx & 3) * 3.0, 0.0f,
                          aptColors[colorIdx % 4], true, false, world);
            colorIdx++;
            placeBuilding(BuildingType::GLASS_OFFICE, blockCenterX + 58.0, blockCenterZ, 28.0, 62.0, 36.0 + (colorIdx % 3) * 8.0, 0.0f,
                          aptColors[colorIdx % 4], true, false, world);
            colorIdx++;
            placeBuilding(BuildingType::CENTRAL_APARTMENT, blockCenterX - 58.0, blockCenterZ, 28.0, 62.0, 19.0 + (colorIdx & 3) * 3.0, 0.0f,
                          aptColors[colorIdx % 4], true, false, world);
            colorIdx++;
        }
    }

    // Industrial Logistics Park & Warehouses (East of E50 Logistics Approach X=1200)
    const float steelGrey[3] = {0.42f, 0.45f, 0.48f};
    const float steelBlue[3] = {0.32f, 0.40f, 0.52f};
    placeBuilding(BuildingType::LOGISTICS_WAREHOUSE, 1360.0, 1260.0, 110.0, 72.0, 12.5, 0.0f, steelGrey, false, true, world);
    placeBuilding(BuildingType::LOGISTICS_WAREHOUSE, 1360.0, 1440.0, 130.0, 82.0, 13.0, 0.0f, steelBlue, false, true, world);
    placeBuilding(BuildingType::FREIGHT_DEPOT, 1360.0, 1620.0, 95.0, 65.0, 11.0, 0.0f, steelGrey, false, true, world);

    // Highway Service / Petrol Station off Metro Ring West-North (-1120, -1350)
    const float petrolYellow[3] = {0.88f, 0.72f, 0.22f};
    placeBuilding(BuildingType::PETROL_STATION, -1120.0, -1350.0, 48.0, 30.0, 6.5, 0.0f, petrolYellow, true, false, world);
}

bool UrbanBuilder::checkBuildingCollision(double x, double y, double z, double radiusM, double& pushX, double& pushZ) const {
    pushX = 0.0; pushZ = 0.0;
    for (const auto& b : buildings) {
        if (y < b.foundationY || y > b.foundationY + b.heightY + 2.0) continue;
        const double hw = b.widthX * 0.5 + radiusM;
        const double hl = b.lengthZ * 0.5 + radiusM;
        const double dx = x - b.originX;
        const double dz = z - b.originZ;
        if (std::abs(dx) < hw && std::abs(dz) < hl) {
            const double penX = hw - std::abs(dx);
            const double penZ = hl - std::abs(dz);
            if (penX < penZ) {
                pushX = (dx > 0) ? penX : -penX;
            } else {
                pushZ = (dz > 0) ? penZ : -penZ;
            }
            return true;
        }
    }
    return false;
}

bool UrbanBuilder::buildCellBuildingMesh(double cellOriginX, double cellOriginZ, double cellSizeM, RichMeshData& outMesh) const {
    std::vector<float> verts;
    std::vector<int32_t> inds;
    verts.reserve(8192);
    inds.reserve(8192);

    auto appendQuad = [&](float x0, float y0, float z0, float x1, float y1, float z1,
                          float x2, float y2, float z2, float x3, float y3, float z3,
                          float r, float g, float b, float uMax, float vMax) {
        const float e1x = x1 - x0, e1y = y1 - y0, e1z = z1 - z0;
        const float e2x = x2 - x0, e2y = y2 - y0, e2z = z2 - z0;
        float nx = e1y * e2z - e1z * e2y;
        float ny = e1z * e2x - e1x * e2z;
        float nz = e1x * e2y - e1y * e2x;
        const float len = std::max(1e-5f, std::sqrt(nx * nx + ny * ny + nz * nz));
        nx /= len; ny /= len; nz /= len;

        const int32_t base = static_cast<int32_t>(verts.size() / 10);
        const float qv[4][10] = {
            {x0, y0, z0, nx, ny, nz, r, g, b, 0.0f},
            {x1, y1, z1, nx, ny, nz, r, g, b, uMax},
            {x2, y2, z2, nx, ny, nz, r, g, b, uMax + vMax},
            {x3, y3, z3, nx, ny, nz, r, g, b, vMax}
        };
        for (int i = 0; i < 4; ++i) {
            verts.insert(verts.end(), qv[i], qv[i] + 10);
        }
        inds.push_back(base + 0); inds.push_back(base + 1); inds.push_back(base + 2);
        inds.push_back(base + 0); inds.push_back(base + 2); inds.push_back(base + 3);
    };

    for (const auto& b : buildings) {
        if (b.originX + b.widthX * 0.5 < cellOriginX || b.originX - b.widthX * 0.5 > cellOriginX + cellSizeM) continue;
        if (b.originZ + b.lengthZ * 0.5 < cellOriginZ || b.originZ - b.lengthZ * 0.5 > cellOriginZ + cellSizeM) continue;

        const float lx = static_cast<float>(b.originX - cellOriginX);
        const float lz = static_cast<float>(b.originZ - cellOriginZ);
        const float fy = static_cast<float>(b.foundationY);
        const float ty = static_cast<float>(b.foundationY + b.heightY);
        const float hw = static_cast<float>(b.widthX * 0.5);
        const float hl = static_cast<float>(b.lengthZ * 0.5);

        const float fr = b.facadeColor[0], fg = b.facadeColor[1], fb = b.facadeColor[2];
        const float wr = b.windowColor[0], wg = b.windowColor[1], wb = b.windowColor[2];

        // 4 Walls
        // South (+Z)
        appendQuad(lx - hw, fy, lz + hl, lx + hw, fy, lz + hl, lx + hw, ty, lz + hl, lx - hw, ty, lz + hl, fr, fg, fb, b.widthX / 4.0f, b.heightY / 3.0f);
        // North (-Z)
        appendQuad(lx + hw, fy, lz - hl, lx - hw, fy, lz - hl, lx - hw, ty, lz - hl, lx + hw, ty, lz - hl, fr, fg, fb, b.widthX / 4.0f, b.heightY / 3.0f);
        // East (+X)
        appendQuad(lx + hw, fy, lz + hl, lx + hw, fy, lz - hl, lx + hw, ty, lz - hl, lx + hw, ty, lz + hl, fr * 0.95f, fg * 0.95f, fb * 0.95f, b.lengthZ / 4.0f, b.heightY / 3.0f);
        // West (-X)
        appendQuad(lx - hw, fy, lz - hl, lx - hw, fy, lz + hl, lx - hw, ty, lz + hl, lx - hw, ty, lz - hl, fr * 0.95f, fg * 0.95f, fb * 0.95f, b.lengthZ / 4.0f, b.heightY / 3.0f);

        // Roof
        if (b.type == BuildingType::CENTRAL_APARTMENT) {
            // European Mansard Roof (dark slate zinc / copper roof with pitch)
            const float roofH = 3.8f;
            const float inset = 2.4f;
            const float my = ty + roofH;
            appendQuad(lx - hw + inset, my, lz + hl - inset, lx + hw - inset, my, lz + hl - inset,
                       lx + hw - inset, my, lz - hl + inset, lx - hw + inset, my, lz - hl + inset, 0.22f, 0.24f, 0.26f, 1.0f, 1.0f);
            // Slopes
            appendQuad(lx - hw, ty, lz + hl, lx + hw, ty, lz + hl, lx + hw - inset, my, lz + hl - inset, lx - hw + inset, my, lz + hl - inset, 0.28f, 0.30f, 0.32f, 1.0f, 1.0f);
            appendQuad(lx + hw, ty, lz - hl, lx - hw, ty, lz - hl, lx - hw + inset, my, lz - hl + inset, lx + hw - inset, my, lz - hl + inset, 0.28f, 0.30f, 0.32f, 1.0f, 1.0f);
            appendQuad(lx + hw, ty, lz + hl, lx + hw, ty, lz - hl, lx + hw - inset, my, lz - hl + inset, lx + hw - inset, my, lz + hl - inset, 0.25f, 0.27f, 0.29f, 1.0f, 1.0f);
            appendQuad(lx - hw, ty, lz - hl, lx - hw, ty, lz + hl, lx - hw + inset, my, lz + hl - inset, lx - hw + inset, my, lz - hl + inset, 0.25f, 0.27f, 0.29f, 1.0f, 1.0f);
        } else {
            // Flat roof with parapet
            appendQuad(lx - hw, ty, lz + hl, lx + hw, ty, lz + hl, lx + hw, ty, lz - hl, lx - hw, ty, lz - hl, 0.32f, 0.34f, 0.36f, 1.0f, 1.0f);
        }

        // Storefront / Loading bay accents
        if (b.hasStorefront) {
            // Ground-level glass arcade strip (+0.08m forward)
            const float gH = 3.6f;
            appendQuad(lx - hw + 1.0f, fy + 0.6f, lz + hl + 0.08f,
                       lx + hw - 1.0f, fy + 0.6f, lz + hl + 0.08f,
                       lx + hw - 1.0f, fy + 0.6f + gH, lz + hl + 0.08f,
                       lx - hw + 1.0f, fy + 0.6f + gH, lz + hl + 0.08f,
                       wr, wg, wb, b.widthX / 2.5f, 1.0f);
        }

        if (b.hasLoadingDock) {
            // 4.2m tall roll-up doors with 1.25m raised dock lip for Scania trucks
            const int bays = std::max(2, static_cast<int>(b.widthX / 16.0f));
            const float bayW = 3.4f, bayH = 4.2f, dockLipH = 1.25f;
            for (int k = 0; k < bays; ++k) {
                const float bx = lx - hw + 6.0f + k * (bayW + 4.0f);
                appendQuad(bx, fy + dockLipH, lz + hl + 0.06f,
                           bx + bayW, fy + dockLipH, lz + hl + 0.06f,
                           bx + bayW, fy + dockLipH + bayH, lz + hl + 0.06f,
                           bx, fy + dockLipH + bayH, lz + hl + 0.06f,
                           0.18f, 0.20f, 0.22f, 1.0f, 1.0f);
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
