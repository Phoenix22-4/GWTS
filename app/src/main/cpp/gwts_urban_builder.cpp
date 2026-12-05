#include "gwts_urban_builder.hpp"
#include <algorithm>
#include <cmath>

namespace gwts {

bool UrbanBuilder::overlapsExistingBuildings(double cx, double cz, double wx, double lz,
                                               float rotRad, double minGapM) const {
    const double c1 = std::cos(rotRad), s1 = std::sin(rotRad);
    const double hw1 = wx * 0.5 + minGapM;
    const double hl1 = lz * 0.5 + minGapM;
    const double r1 = std::hypot(hw1, hl1);

    for (const auto& b : buildings) {
        const double dx = cx - b.originX;
        const double dz = cz - b.originZ;
        const double r2 = std::hypot(b.widthX * 0.5 + minGapM, b.lengthZ * 0.5 + minGapM);
        if (dx * dx + dz * dz > (r1 + r2) * (r1 + r2)) continue;

        const double c2 = std::cos(b.rotationRad), s2 = std::sin(b.rotationRad);
        const double hw2 = b.widthX * 0.5 + minGapM;
        const double hl2 = b.lengthZ * 0.5 + minGapM;

        const double axes[4][2] = {{c1, s1}, {-s1, c1}, {c2, s2}, {-s2, c2}};
        bool separated = false;
        for (int k = 0; k < 4; ++k) {
            const double ax = axes[k][0], az = axes[k][1];
            const double dist = std::abs(dx * ax + dz * az);
            const double p1 = std::abs(c1 * ax + s1 * az) * hw1 + std::abs(-s1 * ax + c1 * az) * hl1;
            const double p2 = std::abs(c2 * ax + s2 * az) * hw2 + std::abs(-s2 * ax + c2 * az) * hl2;
            if (dist >= p1 + p2) {
                separated = true;
                break;
            }
        }
        if (!separated) return true;
    }
    return false;
}

void UrbanBuilder::placeBuilding(BuildingType type, double cx, double cz, double wx, double lz, double hy,
                                 float rotRad, const float facade[3], bool storefront, bool loadingDock,
                                 const ContinentalTerrainWorld& world) {
    // Reject any placement intersecting a road, junction apron, bridge, tunnel, rail corridor, runway, or water
    const double c = std::cos(rotRad), s = std::sin(rotRad);
    const double hw = wx * 0.5, hl = lz * 0.5;
    const double checkRadX = std::abs(hw * c) + std::abs(hl * s);
    const double checkRadZ = std::abs(hw * s) + std::abs(hl * c);
    if (!world.isClearForPropPlacement(cx, cz, checkRadX, checkRadZ)) {
        return;
    }
    if (overlapsExistingBuildings(cx, cz, wx, lz, rotRad, 2.5)) {
        return;
    }

    // Sample lowest rotated ground corner to prevent floating foundations on sloped ground
    double minY = 1e9;
    const double lx[4] = {-hw, hw, hw, -hw};
    const double localZ[4] = {-hl, -hl, hl, hl};
    for (int i = 0; i < 4; ++i) {
        const double wxCorner = cx + lx[i] * c - localZ[i] * s;
        const double wzCorner = cz + lx[i] * s + localZ[i] * c;
        const double cornerY = world.sampleTerrainHeight(wxCorner, wzCorner);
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
    buildings.reserve(512);

    // European city facade palette (ProceduralGenerator block zoning + European diversity)
    const float aptColors[5][3] = {
        {0.82f, 0.78f, 0.72f}, // Parisian cream limestone
        {0.74f, 0.48f, 0.38f}, // European red brick
        {0.86f, 0.84f, 0.80f}, // Berlin white stucco
        {0.68f, 0.64f, 0.60f}, // Zurich warm sandstone
        {0.58f, 0.64f, 0.70f}  // Glass & steel office blue-slate
    };
    int colorIdx = 0;
    constexpr float kHalfPi = 1.5707963f;
    constexpr float kPiF = 3.1415926f;

    // 0. Iconic Company HQ Depot & Glass Vehicle Showroom bordering the HQ street (z=210)
    const float hqSlate[3] = {0.34f, 0.39f, 0.45f};
    const float showroomGlass[3] = {0.50f, 0.64f, 0.76f};
    placeBuilding(BuildingType::FREIGHT_DEPOT, -525.0, 272.0, 64.0, 28.0, 12.0, kPiF, hqSlate, false, true, world);
    placeBuilding(BuildingType::GLASS_OFFICE,  -295.0, 272.0, 54.0, 28.0, 16.5, kPiF, showroomGlass, true, false, world);

    // 1. Planar city-block cycles inside Metro Central grid (streets lie at k*210m)
    //    Subdivide blocks into varied typologies: Courtyard Perimeters, Twin Office Plazas, Pocket Parks & Rowhouses

    for (int bz = -4; bz <= 3; ++bz) {
        for (int bx = -4; bx <= 3; ++bx) {
            // Keep M1 / E50 interchange blocks clear near core ramps
            if ((bx == -1 || bx == 0) && (bz == -1 || bz == 0)) continue;

            const double blockCenterX = bx * 210.0 + 105.0;
            const double blockCenterZ = bz * 210.0 + 105.0;

            // Skip blocks outside the Metro Ring arterial
            if (blockCenterX * blockCenterX + blockCenterZ * blockCenterZ > 1060.0 * 1060.0) continue;

            auto nextColor = [&]() -> const float* {
                const int idx = colorIdx++;
                return aptColors[idx % 4];
            };

            const int zoneHash = std::abs(bx * 7 + bz * 13) % 4;
            if (zoneHash == 0) {
                // Courtyard Block: 4 perimeter apartments facing outward toward their bordering streets
                placeBuilding(BuildingType::CENTRAL_APARTMENT, blockCenterX, blockCenterZ - 58.0, 82.0, 26.0, 22.0 + ((bx + bz) & 3) * 3.0, kPiF,
                              nextColor(), true, false, world);
                placeBuilding(BuildingType::CENTRAL_APARTMENT, blockCenterX, blockCenterZ + 58.0, 82.0, 26.0, 24.0 + (colorIdx & 3) * 3.0, 0.0f,
                              nextColor(), true, false, world);
                placeBuilding(BuildingType::CENTRAL_APARTMENT, blockCenterX + 58.0, blockCenterZ, 68.0, 26.0, 20.0 + (colorIdx & 3) * 3.0, -kHalfPi,
                              nextColor(), true, false, world);
                placeBuilding(BuildingType::CENTRAL_APARTMENT, blockCenterX - 58.0, blockCenterZ, 68.0, 26.0, 21.0 + (colorIdx & 3) * 3.0, kHalfPi,
                              nextColor(), true, false, world);
            } else if (zoneHash == 1) {
                // Commercial Office District: Tall glass towers + podium plaza
                placeBuilding(BuildingType::GLASS_OFFICE, blockCenterX - 38.0, blockCenterZ - 42.0, 44.0, 34.0, 42.0 + (colorIdx % 3) * 9.0, kPiF,
                              aptColors[4], true, false, world);
                colorIdx++;
                placeBuilding(BuildingType::GLASS_OFFICE, blockCenterX + 38.0, blockCenterZ + 42.0, 44.0, 34.0, 48.0 + (colorIdx % 3) * 9.0, 0.0f,
                              aptColors[4], true, false, world);
                colorIdx++;
                placeBuilding(BuildingType::CENTRAL_APARTMENT, blockCenterX + 44.0, blockCenterZ - 44.0, 36.0, 30.0, 24.0, kPiF,
                              nextColor(), true, false, world);
            } else if (zoneHash == 2) {
                // Subdivided Rowhouse Lots (6 narrow subdivided street-facing parcels + open pocket park side)
                for (int slot = -1; slot <= 1; ++slot) {
                    const double ox = blockCenterX + slot * 42.0;
                    placeBuilding(BuildingType::CENTRAL_APARTMENT, ox, blockCenterZ - 58.0, 34.0, 24.0, 17.5 + ((slot + 2) * 2.5), kPiF,
                                  nextColor(), true, false, world);
                    placeBuilding(BuildingType::CENTRAL_APARTMENT, ox, blockCenterZ + 58.0, 34.0, 24.0, 19.0 + ((1 - slot) * 2.5), 0.0f,
                                  nextColor(), true, false, world);
                }
            } else {
                // Mixed Urban Plaza: Asymmetric L-wing + Corner Office facing intersection
                placeBuilding(BuildingType::GLASS_OFFICE, blockCenterX - 46.0, blockCenterZ - 46.0, 42.0, 42.0, 38.0 + (colorIdx % 2) * 8.0, -0.785398f,
                              aptColors[4], true, false, world);
                colorIdx++;
                placeBuilding(BuildingType::CENTRAL_APARTMENT, blockCenterX + 54.0, blockCenterZ + 22.0, 74.0, 26.0, 23.0 + (colorIdx & 3) * 2.5, -kHalfPi,
                              nextColor(), true, false, world);
                placeBuilding(BuildingType::CENTRAL_APARTMENT, blockCenterX - 18.0, blockCenterZ + 56.0, 56.0, 26.0, 21.0 + (colorIdx & 3) * 2.5, 0.0f,
                              nextColor(), true, false, world);
            }
        }
    }

    // 2. Road-Graph Tangent-Aligned Corridor Parcels along Metro Ring, Regional Villages & Seaport/Airport
    double distSinceRingParcel = 0.0;
    double distSinceTownParcel = 0.0;
    for (const auto& seg : world.roadNetwork.segments) {
        if (seg.isBridge || seg.isTunnel) continue;
        const double midX = 0.5 * (seg.x0 + seg.x1);
        const double midZ = 0.5 * (seg.z0 + seg.z1);
        const auto& spec = roadTierSpec(seg.tier);

        if (seg.routeName == "Metro_Ring") {
            distSinceRingParcel += seg.lengthM;
            if (distSinceRingParcel >= 115.0) {
                distSinceRingParcel = 0.0;
                // Place outside Metro Ring radially so frontage faces the curved arterial tangent!
                const double rNorm = std::max(1.0, std::hypot(midX, midZ));
                const double outX = midX / rNorm;
                const double outZ = midZ / rNorm;
                const double lotDepth = 26.0;
                const double lotWidth = 44.0;
                const double offsetM = spec.halfWidthM + 14.0 + lotDepth * 0.5;
                const double cx = midX + outX * offsetM;
                const double cz = midZ + outZ * offsetM;
                // Front +Z should point inward (-outX, -outZ) toward Metro_Ring
                const float rotRad = static_cast<float>(std::atan2(outX, -outZ));
                const bool isOffice = (colorIdx % 3 == 0);
                placeBuilding(isOffice ? BuildingType::GLASS_OFFICE : BuildingType::CENTRAL_APARTMENT,
                              cx, cz, lotWidth, lotDepth, isOffice ? 32.0 : 20.0, rotRad,
                              aptColors[isOffice ? 4 : (colorIdx % 4)], true, false, world);
                colorIdx++;
            }
        } else if (seg.routeName == "North_Farmland_Loop" || seg.routeName == "Coastal_South" ||
                   seg.routeName == "Coastal_North" || seg.routeName == "E50_EastPass" ||
                   seg.routeName == "M1_Lille_North" || seg.routeName == "M2_Ruhr_NE" ||
                   seg.routeName == "E50_Milan_Corridor" || seg.routeName == "Iberia_Corridor" ||
                   seg.routeName == "East_Poland_Motorway" || seg.routeName == "Balkan_Corridor_E80") {
            const double distVillage = std::hypot(midX - (-2600.0), midZ - 2900.0);
            const double distSeaportTown = std::hypot(midX - (-5960.0), midZ - (-1400.0));
            const double distZurich = std::hypot(midX - 14200.0, midZ - 12800.0);
            const double distLondon = std::hypot(midX - (-5200.0), midZ - (-19500.0));
            const double distLille  = std::hypot(midX - (-5200.0), midZ - (-14200.0));
            const double distRuhr   = std::hypot(midX - 11500.0, midZ - (-12500.0));
            const double distMilan  = std::hypot(midX - 17500.0, midZ - 22500.0);
            const double distMadrid = std::hypot(midX - (-2600.0), midZ - 15800.0);
            const double distLisbon = std::hypot(midX - (-5960.0), midZ - 16500.0);
            const double distWarsaw = std::hypot(midX - 19500.0, midZ - (-6800.0));
            const double distIstanbul = std::hypot(midX - 23500.0, midZ - 14500.0);
            if (distVillage < 360.0 || distSeaportTown < 420.0 ||
                distZurich < 750.0 || distLondon < 750.0 || distLille < 600.0 ||
                distRuhr < 750.0 || distMilan < 750.0 || distMadrid < 750.0 ||
                distLisbon < 700.0 || distWarsaw < 750.0 || distIstanbul < 750.0) {
                distSinceTownParcel += seg.lengthM;
                if (distSinceTownParcel >= 85.0) {
                    distSinceTownParcel = 0.0;
                    const double side = (colorIdx % 2 == 0) ? 1.0 : -1.0;
                    const double lotDepth = 20.0;
                    const double lotWidth = 30.0;
                    const double off = spec.halfWidthM + 12.0 + lotDepth * 0.5;
                    const double cx = midX + seg.rightX * side * off;
                    const double cz = midZ + seg.rightZ * side * off;
                    const double toRoadX = -seg.rightX * side;
                    const double toRoadZ = -seg.rightZ * side;
                    const float rotRad = static_cast<float>(std::atan2(-toRoadX, toRoadZ));
                    const bool isGlass = (colorIdx % 5 == 0);
                    placeBuilding(isGlass ? BuildingType::GLASS_OFFICE : BuildingType::CENTRAL_APARTMENT,
                                  cx, cz, lotWidth, lotDepth, isGlass ? 26.0 : (14.5 + (colorIdx % 3) * 3.5), rotRad,
                                  aptColors[isGlass ? 4 : (colorIdx % 4)], true, false, world);
                    colorIdx++;
                }
            }
        }
    }

    // 3. Industrial Logistics Park, Factories, Container Depots & Wholesale Markets across Europe
    const float steelGrey[3] = {0.42f, 0.45f, 0.48f};
    const float steelBlue[3] = {0.32f, 0.40f, 0.52f};
    const float marketBrick[3] = {0.72f, 0.44f, 0.32f};
    placeBuilding(BuildingType::LOGISTICS_WAREHOUSE, 1340.0, 1460.0, 105.0, 70.0, 12.5, kHalfPi, steelGrey, false, true, world);
    placeBuilding(BuildingType::LOGISTICS_WAREHOUSE, 1340.0, 1620.0, 115.0, 76.0, 13.0, kHalfPi, steelBlue, false, true, world);
    placeBuilding(BuildingType::FREIGHT_DEPOT,       1340.0, 1780.0, 95.0,  64.0, 11.0, kHalfPi, steelGrey, false, true, world);
    // Metro Wholesale Market & Cold-Storage Hub
    placeBuilding(BuildingType::LOGISTICS_WAREHOUSE, -920.0,  295.0, 82.0,  46.0, 10.5, kPiF,    marketBrick, true, true, world);
    // Paris Metro Manufacturing Factory & Logistics Depot
    placeBuilding(BuildingType::LOGISTICS_WAREHOUSE,-2180.0,-2880.0, 88.0,  48.0, 13.5, 0.0f,    steelGrey,   false, true, world);
    placeBuilding(BuildingType::FREIGHT_DEPOT,      -2180.0,-3140.0, 72.0,  40.0, 11.0, kPiF,    steelBlue,   false, true, world);

    // Regional town, factory, market & freight depot clusters across pan-European hubs
    auto placeRegionalCluster = [&](double hubX, double hubZ, int cityColorBias) {
        const double offsets[6][4] = {
            {-130.0, -90.0, 36.0, 26.0},
            { 130.0, -90.0, 38.0, 26.0},
            {-130.0,  95.0, 40.0, 28.0},
            { 130.0,  95.0, 34.0, 24.0},
            {   0.0,-165.0, 58.0, 34.0},
            {   0.0, 175.0, 62.0, 36.0}
        };
        for (int k = 0; k < 6; ++k) {
            const double px = hubX + offsets[k][0];
            const double pz = hubZ + offsets[k][1];
            const bool depot = (k >= 4);
            const bool factory = (k == 5);
            const BuildingType bt = depot ? (factory ? BuildingType::LOGISTICS_WAREHOUSE : BuildingType::FREIGHT_DEPOT)
                                          : ((k % 2 == 0) ? BuildingType::CENTRAL_APARTMENT : BuildingType::GLASS_OFFICE);
            const double hy = depot ? (factory ? 13.0 : 11.5) : (bt == BuildingType::GLASS_OFFICE ? 28.0 : 18.0);
            const float rot = (offsets[k][1] < 0.0) ? 0.0f : kPiF;
            placeBuilding(bt, px, pz, offsets[k][2], offsets[k][3], hy, rot,
                          depot ? (factory ? steelGrey : steelBlue) : aptColors[(cityColorBias + k) % 4],
                          !depot, depot, world);
        }
    };
    placeRegionalCluster(-5960.0,  16500.0, 1); // Lisbon Port & Maritime Depot
    placeRegionalCluster(-2600.0,  15800.0, 0); // Madrid Hub & Wholesale Market
    placeRegionalCluster(-5200.0, -19500.0, 2); // London Docks & Thames Depot
    placeRegionalCluster(-5200.0, -14200.0, 1); // Lille Plains Logistics
    placeRegionalCluster(11500.0, -12500.0, 2); // Brussels / Ruhr Industrial
    placeRegionalCluster(14200.0,  12800.0, 3); // Zurich Alpine Piedmont
    placeRegionalCluster(17500.0,  22500.0, 0); // Milan South Manufacturing
    placeRegionalCluster(19500.0,  -6800.0, 3); // Warsaw East Freight Corridor
    placeRegionalCluster(23500.0,  14500.0, 2); // Istanbul Bosphorus Terminal
    placeBuilding(BuildingType::FREIGHT_DEPOT, 3860.0, 3830.0, 44.0, 26.0, 10.5, 0.785f, steelGrey, false, true, world);

    // 4. Highway Service / Petrol Stations across Metro & Pan-European Corridors
    const float petrolYellow[3] = {0.88f, 0.72f, 0.22f};
    placeBuilding(BuildingType::PETROL_STATION, -1120.0, -1350.0, 48.0, 30.0, 6.5, 0.0f, petrolYellow, true, false, world);
    placeBuilding(BuildingType::PETROL_STATION,  1480.0,  2720.0, 46.0, 28.0, 6.5, -0.68f, petrolYellow, true, false, world);
    placeBuilding(BuildingType::PETROL_STATION, -5090.0,-19360.0, 46.0, 28.0, 6.5, 0.0f, petrolYellow, true, false, world);
    placeBuilding(BuildingType::PETROL_STATION, -2460.0, 15920.0, 46.0, 28.0, 6.5, 0.2f, petrolYellow, true, false, world);
    placeBuilding(BuildingType::PETROL_STATION, 14080.0, 12920.0, 46.0, 28.0, 6.5, 0.65f, petrolYellow, true, false, world);
    placeBuilding(BuildingType::PETROL_STATION, 19360.0, -6660.0, 46.0, 28.0, 6.5, -0.4f, petrolYellow, true, false, world);
    placeBuilding(BuildingType::PETROL_STATION, 23350.0, 14620.0, 46.0, 28.0, 6.5, 0.5f, petrolYellow, true, false, world);
}

bool UrbanBuilder::checkBuildingCollision(double x, double y, double z, double radiusM, double& pushX, double& pushZ) const {
    pushX = 0.0; pushZ = 0.0;
    for (const auto& b : buildings) {
        if (y < b.foundationY || y > b.foundationY + b.heightY + 2.0) continue;
        const double c = std::cos(b.rotationRad), s = std::sin(b.rotationRad);
        const double dx = x - b.originX;
        const double dz = z - b.originZ;
        // Project into building's local OBB axes
        const double locX =  dx * c + dz * s;
        const double locZ = -dx * s + dz * c;
        const double hw = b.widthX * 0.5 + radiusM;
        const double hl = b.lengthZ * 0.5 + radiusM;
        if (std::abs(locX) < hw && std::abs(locZ) < hl) {
            const double penX = hw - std::abs(locX);
            const double penZ = hl - std::abs(locZ);
            double lpx = 0.0, lpz = 0.0;
            if (penX < penZ) {
                lpx = (locX > 0.0) ? penX : -penX;
            } else {
                lpz = (locZ > 0.0) ? penZ : -penZ;
            }
            pushX = lpx * c - lpz * s;
            pushZ = lpx * s + lpz * c;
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
        const float hw = static_cast<float>(b.widthX * 0.5);
        const float hl = static_cast<float>(b.lengthZ * 0.5);
        const float c = std::cos(b.rotationRad), s = std::sin(b.rotationRad);
        const double extX = std::abs(hw * c) + std::abs(hl * s);
        const double extZ = std::abs(hw * s) + std::abs(hl * c);
        if (b.originX + extX < cellOriginX || b.originX - extX > cellOriginX + cellSizeM) continue;
        if (b.originZ + extZ < cellOriginZ || b.originZ - extZ > cellOriginZ + cellSizeM) continue;

        const float lx = static_cast<float>(b.originX - cellOriginX);
        const float lz = static_cast<float>(b.originZ - cellOriginZ);
        const float fy = static_cast<float>(b.foundationY);
        const float ty = static_cast<float>(b.foundationY + b.heightY);

        auto rotPt = [&](float rx, float rz) -> std::pair<float, float> {
            return {lx + rx * c - rz * s, lz + rx * s + rz * c};
        };
        auto appendRotQuad = [&](float x0, float y0, float z0, float x1, float y1, float z1,
                                 float x2, float y2, float z2, float x3, float y3, float z3,
                                 float r, float g, float bl, float uMax, float vMax) {
            const auto p0 = rotPt(x0, z0);
            const auto p1 = rotPt(x1, z1);
            const auto p2 = rotPt(x2, z2);
            const auto p3 = rotPt(x3, z3);
            appendQuad(p0.first, y0, p0.second, p1.first, y1, p1.second,
                       p2.first, y2, p2.second, p3.first, y3, p3.second, r, g, bl, uMax, vMax);
        };

        const float fr = b.facadeColor[0], fg = b.facadeColor[1], fb = b.facadeColor[2];
        const float wr = b.windowColor[0], wg = b.windowColor[1], wb = b.windowColor[2];

        // 4 Rotated Walls
        appendRotQuad(-hw, fy,  hl,  hw, fy,  hl,  hw, ty,  hl, -hw, ty,  hl, fr, fg, fb, b.widthX / 4.0f, b.heightY / 3.0f);
        appendRotQuad( hw, fy, -hl, -hw, fy, -hl, -hw, ty, -hl,  hw, ty, -hl, fr, fg, fb, b.widthX / 4.0f, b.heightY / 3.0f);
        appendRotQuad( hw, fy,  hl,  hw, fy, -hl,  hw, ty, -hl,  hw, ty,  hl, fr * 0.95f, fg * 0.95f, fb * 0.95f, b.lengthZ / 4.0f, b.heightY / 3.0f);
        appendRotQuad(-hw, fy, -hl, -hw, fy,  hl, -hw, ty,  hl, -hw, ty, -hl, fr * 0.95f, fg * 0.95f, fb * 0.95f, b.lengthZ / 4.0f, b.heightY / 3.0f);

        // Roof
        if (b.type == BuildingType::CENTRAL_APARTMENT) {
            const float roofH = 3.8f;
            const float inset = std::min(2.4f, std::min(hw, hl) * 0.35f);
            const float my = ty + roofH;
            appendRotQuad(-hw + inset, my, hl - inset, hw - inset, my, hl - inset,
                          hw - inset, my, -hl + inset, -hw + inset, my, -hl + inset, 0.22f, 0.24f, 0.26f, 1.0f, 1.0f);
            appendRotQuad(-hw, ty,  hl,  hw, ty,  hl,  hw - inset, my,  hl - inset, -hw + inset, my,  hl - inset, 0.28f, 0.30f, 0.32f, 1.0f, 1.0f);
            appendRotQuad( hw, ty, -hl, -hw, ty, -hl, -hw + inset, my, -hl + inset,  hw - inset, my, -hl + inset, 0.28f, 0.30f, 0.32f, 1.0f, 1.0f);
            appendRotQuad( hw, ty,  hl,  hw, ty, -hl,  hw - inset, my, -hl + inset,  hw - inset, my,  hl - inset, 0.25f, 0.27f, 0.29f, 1.0f, 1.0f);
            appendRotQuad(-hw, ty, -hl, -hw, ty,  hl, -hw + inset, my,  hl - inset, -hw + inset, my, -hl + inset, 0.25f, 0.27f, 0.29f, 1.0f, 1.0f);
        } else {
            appendRotQuad(-hw, ty, hl, hw, ty, hl, hw, ty, -hl, -hw, ty, -hl, 0.32f, 0.34f, 0.36f, 1.0f, 1.0f);
        }

        // Storefront / Loading bay accents rotated into facade space
        if (b.hasStorefront) {
            const float gH = 3.6f;
            appendRotQuad(-hw + 1.0f, fy + 0.6f, hl + 0.08f,
                           hw - 1.0f, fy + 0.6f, hl + 0.08f,
                           hw - 1.0f, fy + 0.6f + gH, hl + 0.08f,
                          -hw + 1.0f, fy + 0.6f + gH, hl + 0.08f,
                          wr, wg, wb, b.widthX / 2.5f, 1.0f);
        }

        if (b.hasLoadingDock) {
            const int bays = std::max(2, static_cast<int>(b.widthX / 16.0f));
            const float bayW = 3.4f, bayH = 4.2f, dockLipH = 1.25f;
            for (int k = 0; k < bays; ++k) {
                const float bx = -hw + 6.0f + k * (bayW + 4.0f);
                appendRotQuad(bx, fy + dockLipH, hl + 0.06f,
                              bx + bayW, fy + dockLipH, hl + 0.06f,
                              bx + bayW, fy + dockLipH + bayH, hl + 0.06f,
                              bx, fy + dockLipH + bayH, hl + 0.06f,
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
