#include "gwts_street_furniture.hpp"
#include <algorithm>
#include <cmath>

namespace gwts {

void StreetFurnitureSystem::populateFurniture(const ContinentalTerrainWorld& world) {
    items.clear();
    items.reserve(512);

    // Place traffic light signals at all signalized junctions in Metro City
    for (const auto& junc : world.roadNetwork.junctions) {
        if (!junc.isSignalized) continue;

        // Place 4 signal masts at the 4 corner curb returns
        const double offsets[4][2] = {
            {-junc.radiusM * 0.72, -junc.radiusM * 0.72},
            { junc.radiusM * 0.72, -junc.radiusM * 0.72},
            { junc.radiusM * 0.72,  junc.radiusM * 0.72},
            {-junc.radiusM * 0.72,  junc.radiusM * 0.72}
        };

        for (int i = 0; i < 4; ++i) {
            StreetFurnitureItem item{};
            item.id = static_cast<int32_t>(items.size());
            item.type = FurnitureType::TRAFFIC_LIGHT_SIGNAL;
            item.signType = SignType::SPEED_LIMIT_50;
            item.x = junc.x + offsets[i][0];
            item.z = junc.z + offsets[i][1];
            item.y = junc.y;
            item.rotationRad = i * 1.570796f;
            item.currentSignalAspect = (i % 2 == 0) ? 2 : 0; // East-West Green, North-South Red
            items.push_back(item);
        }
    }

    // Place Highway Overhead Gantries at major motorway exits
    const double gantryLocs[4][2] = {
        {1200.0, 1600.0}, {1200.0, 2180.0}, {-2400.0, -2900.0}, {0.0, 1850.0}
    };
    for (int g = 0; g < 4; ++g) {
        StreetFurnitureItem item{};
        item.id = static_cast<int32_t>(items.size());
        item.type = FurnitureType::HIGHWAY_GANTRY;
        item.signType = SignType::SPEED_LIMIT_130;
        item.x = gantryLocs[g][0];
        item.z = gantryLocs[g][1];
        item.y = world.sampleTerrainHeight(item.x, item.z);
        item.rotationRad = 0.0f;
        items.push_back(item);
    }

    // Place European Kilometer Posts every 500m along E50 Motorway
    for (double x = -5600.0; x <= 4200.0; x += 500.0) {
        RoadSample rs;
        if (world.roadNetwork.sampleRoadAt(x, -100.0, rs)) {
            StreetFurnitureItem item{};
            item.id = static_cast<int32_t>(items.size());
            item.type = FurnitureType::KILOMETER_POST;
            item.signType = SignType::SPEED_LIMIT_130;
            item.x = x;
            item.z = -100.0 + rs.halfWidthM + 1.2;
            item.y = rs.roadDeckY;
            item.rotationRad = 1.570796f;
            items.push_back(item);
        }
    }

    // Place Alpine sharp turn chevron warning boards
    const double chevronLocs[6][2] = {
        {5000.0, 3400.0}, {5750.0, 3950.0}, {5550.0, 4650.0},
        {6250.0, 5100.0}, {5950.0, 5700.0}, {6250.0, 6200.0}
    };
    for (int c = 0; c < 6; ++c) {
        StreetFurnitureItem item{};
        item.id = static_cast<int32_t>(items.size());
        item.type = FurnitureType::STREET_SIGN;
        item.signType = (c % 2 == 0) ? SignType::CHEVRON_LEFT : SignType::CHEVRON_RIGHT;
        item.x = chevronLocs[c][0];
        item.z = chevronLocs[c][1];
        item.y = world.sampleTerrainHeight(item.x, item.z);
        item.rotationRad = c * 0.8f;
        items.push_back(item);
    }
}

void StreetFurnitureSystem::updateSignals(float timeSec) {
    // 60-second traffic light cycle: 26s Green, 4s Amber, 26s Red, 4s Red+Amber
    const float cyclePos = std::fmod(timeSec, 60.0f);
    const int aspectEW = (cyclePos < 26.0f) ? 2 : (cyclePos < 30.0f) ? 1 : 0;
    const int aspectNS = (cyclePos < 30.0f) ? 0 : (cyclePos < 56.0f) ? 2 : 1;

    for (auto& item : items) {
        if (item.type != FurnitureType::TRAFFIC_LIGHT_SIGNAL) continue;
        const int dir = static_cast<int>(std::round(item.rotationRad / 1.570796f)) % 4;
        item.currentSignalAspect = (dir % 2 == 0) ? aspectEW : aspectNS;
    }
}

bool StreetFurnitureSystem::buildCellFurnitureMesh(double cellOriginX, double cellOriginZ, double cellSizeM, RichMeshData& outMesh) const {
    std::vector<float> verts;
    std::vector<int32_t> inds;
    verts.reserve(4096);
    inds.reserve(4096);

    auto appendQuad = [&](float x0, float y0, float z0, float x1, float y1, float z1,
                          float x2, float y2, float z2, float x3, float y3, float z3,
                          float r, float g, float b) {
        const int32_t base = static_cast<int32_t>(verts.size() / 10);
        const float qv[4][10] = {
            {x0, y0, z0, 0.0f, 1.0f, 0.0f, r, g, b, 0.0f},
            {x1, y1, z1, 0.0f, 1.0f, 0.0f, r, g, b, 1.0f},
            {x2, y2, z2, 0.0f, 1.0f, 0.0f, r, g, b, 2.0f},
            {x3, y3, z3, 0.0f, 1.0f, 0.0f, r, g, b, 1.0f}
        };
        for (int i = 0; i < 4; ++i) verts.insert(verts.end(), qv[i], qv[i] + 10);
        inds.push_back(base + 0); inds.push_back(base + 1); inds.push_back(base + 2);
        inds.push_back(base + 0); inds.push_back(base + 2); inds.push_back(base + 3);
    };

    for (const auto& item : items) {
        if (item.x < cellOriginX || item.x > cellOriginX + cellSizeM) continue;
        if (item.z < cellOriginZ || item.z > cellOriginZ + cellSizeM) continue;

        const float lx = static_cast<float>(item.x - cellOriginX);
        const float lz = static_cast<float>(item.z - cellOriginZ);
        const float by = static_cast<float>(item.y);

        if (item.type == FurnitureType::TRAFFIC_LIGHT_SIGNAL) {
            // Signal post (5.5m tall steel pole with overhead cantilever arm)
            const float pr = 0.08f;
            appendQuad(lx - pr, by, lz, lx + pr, by, lz,
                       lx + pr, by + 5.5f, lz, lx - pr, by + 5.5f, lz, 0.22f, 0.24f, 0.26f);
            appendQuad(lx, by, lz - pr, lx, by, lz + pr,
                       lx, by + 5.5f, lz + pr, lx, by + 5.5f, lz - pr, 0.22f, 0.24f, 0.26f);

            // Signal head box (Black housing 0.35m x 1.05m x 0.25m)
            const float hy = by + 3.8f;
            appendQuad(lx - 0.18f, hy, lz + 0.12f, lx + 0.18f, hy, lz + 0.12f,
                       lx + 0.18f, hy + 1.1f, lz + 0.12f, lx - 0.18f, hy + 1.1f, lz + 0.12f, 0.08f, 0.08f, 0.08f);

            // 3 Lenses: Red (top), Amber (mid), Green (bottom)
            const float lr = (item.currentSignalAspect == 0) ? 1.0f : 0.25f;
            const float la = (item.currentSignalAspect == 1) ? 1.0f : 0.25f;
            const float lg = (item.currentSignalAspect == 2) ? 1.0f : 0.25f;

            // Red
            appendQuad(lx - 0.10f, hy + 0.75f, lz + 0.14f, lx + 0.10f, hy + 0.75f, lz + 0.14f,
                       lx + 0.10f, hy + 0.95f, lz + 0.14f, lx - 0.10f, hy + 0.95f, lz + 0.14f,
                       lr, 0.04f, 0.04f);
            // Amber
            appendQuad(lx - 0.10f, hy + 0.45f, lz + 0.14f, lx + 0.10f, hy + 0.45f, lz + 0.14f,
                       lx + 0.10f, hy + 0.65f, lz + 0.14f, lx - 0.10f, hy + 0.65f, lz + 0.14f,
                       la, la * 0.75f, 0.04f);
            // Green
            appendQuad(lx - 0.10f, hy + 0.15f, lz + 0.14f, lx + 0.10f, hy + 0.15f, lz + 0.14f,
                       lx + 0.10f, hy + 0.35f, lz + 0.14f, lx - 0.10f, hy + 0.35f, lz + 0.14f,
                       0.04f, lg, 0.12f);
        } else if (item.type == FurnitureType::HIGHWAY_GANTRY) {
            // Overhead motorway gantry spanning 24m with blue/green destination board
            const float spanW = 24.0f;
            const float clearanceH = 6.2f;
            const float gy = by + clearanceH;

            // Left & Right steel pillars
            appendQuad(lx - spanW * 0.5f - 0.25f, by, lz, lx - spanW * 0.5f + 0.25f, by, lz,
                       lx - spanW * 0.5f + 0.25f, gy + 3.0f, lz, lx - spanW * 0.5f - 0.25f, gy + 3.0f, lz, 0.52f, 0.54f, 0.56f);
            appendQuad(lx + spanW * 0.5f - 0.25f, by, lz, lx + spanW * 0.5f + 0.25f, by, lz,
                       lx + spanW * 0.5f + 0.25f, gy + 3.0f, lz, lx + spanW * 0.5f - 0.25f, gy + 3.0f, lz, 0.52f, 0.54f, 0.56f);

            // Overhead Sign Board (Blue European Motorway Sign)
            appendQuad(lx - spanW * 0.42f, gy + 0.4f, lz + 0.12f,
                       lx + spanW * 0.42f, gy + 0.4f, lz + 0.12f,
                       lx + spanW * 0.42f, gy + 2.8f, lz + 0.12f,
                       lx - spanW * 0.42f, gy + 2.8f, lz + 0.12f,
                       0.08f, 0.32f, 0.72f);
        } else if (item.type == FurnitureType::KILOMETER_POST) {
            // Small white stone post with black cap (0.35m x 0.85m)
            appendQuad(lx - 0.18f, by, lz - 0.18f, lx + 0.18f, by, lz - 0.18f,
                       lx + 0.18f, by + 0.85f, lz - 0.18f, lx - 0.18f, by + 0.85f, lz - 0.18f, 0.90f, 0.90f, 0.90f);
        } else if (item.type == FurnitureType::STREET_SIGN) {
            // Steel pole with warning sign
            appendQuad(lx - 0.05f, by, lz, lx + 0.05f, by, lz,
                       lx + 0.05f, by + 2.4f, lz, lx - 0.05f, by + 2.4f, lz, 0.65f, 0.65f, 0.68f);
            // Sign face (Yellow & Red Chevron)
            appendQuad(lx - 0.45f, by + 1.8f, lz + 0.06f, lx + 0.45f, by + 1.8f, lz + 0.06f,
                       lx + 0.45f, by + 2.4f, lz + 0.06f, lx - 0.45f, by + 2.4f, lz + 0.06f,
                       0.88f, 0.75f, 0.12f);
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
