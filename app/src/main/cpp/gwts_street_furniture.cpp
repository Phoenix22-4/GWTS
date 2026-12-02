#include "gwts_street_furniture.hpp"
#include <algorithm>
#include <cmath>

namespace gwts {

void StreetFurnitureSystem::populateFurniture(const ContinentalTerrainWorld& world) {
    items.clear();
    items.reserve(512);

    // 1. Place traffic light signals at all signalized junctions outside the asphalt corners
    for (const auto& junc : world.roadNetwork.junctions) {
        if (!junc.isSignalized) continue;

        const double mastOff = junc.radiusM * 0.78;
        const double offsets[4][2] = {
            {-mastOff, -mastOff},
            { mastOff, -mastOff},
            { mastOff,  mastOff},
            {-mastOff,  mastOff}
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

    // 2. Place Highway Overhead Gantries snapped to actual motorway splines
    const double gantryLocs[4][2] = {
        {1200.0, 1600.0}, {1200.0, 2180.0}, {-1350.0, 0.0}, {0.0, 1850.0}
    };
    RoadSample rs;
    for (int g = 0; g < 4; ++g) {
        StreetFurnitureItem item{};
        item.id = static_cast<int32_t>(items.size());
        item.type = FurnitureType::HIGHWAY_GANTRY;
        item.signType = SignType::SPEED_LIMIT_130;
        item.x = gantryLocs[g][0];
        item.z = gantryLocs[g][1];
        if (world.roadNetwork.sampleRoadAt(item.x, item.z, rs, true)) {
            item.y = rs.roadDeckY;
        } else {
            item.y = world.sampleTerrainHeight(item.x, item.z);
        }
        item.rotationRad = (g == 2) ? 1.570796f : 0.0f;
        items.push_back(item);
    }

    // 3. Place European Kilometer Posts every 500m along actual E50 motorway segments
    double e50DistAccum = 0.0;
    double nextKmPostDist = 250.0;
    for (const auto& seg : world.roadNetwork.segments) {
        if (seg.routeName.rfind("E50_", 0) != 0) continue;
        e50DistAccum += seg.lengthM;
        if (seg.isBridge || seg.isTunnel) continue;
        if (e50DistAccum >= nextKmPostDist) {
            nextKmPostDist = e50DistAccum + 500.0;
            const auto& spec = roadTierSpec(seg.tier);
            const double off = spec.halfWidthM + 1.4;
            StreetFurnitureItem item{};
            item.id = static_cast<int32_t>(items.size());
            item.type = FurnitureType::KILOMETER_POST;
            item.signType = SignType::SPEED_LIMIT_130;
            item.x = seg.x0 + seg.rightX * off;
            item.z = seg.z0 + seg.rightZ * off;
            item.y = seg.y0;
            item.rotationRad = static_cast<float>(std::atan2(seg.dirX, seg.dirZ));
            items.push_back(item);
        }
    }

    // 4. Place Alpine sharp turn chevron warning boards
    const double chevronLocs[6][2] = {
        {5000.0, 3400.0}, {5750.0, 3950.0}, {5550.0, 4650.0},
        {6250.0, 5100.0}, {5950.0, 5700.0}, {6250.0, 6200.0}
    };
    for (int c = 0; c < 6; ++c) {
        StreetFurnitureItem item{};
        item.id = static_cast<int32_t>(items.size());
        item.type = FurnitureType::STREET_SIGN;
        item.signType = (c % 2 == 0) ? SignType::CHEVRON_LEFT : SignType::CHEVRON_RIGHT;
        if (world.roadNetwork.sampleRoadAt(chevronLocs[c][0], chevronLocs[c][1], rs, true)) {
            item.x = chevronLocs[c][0] + 6.5;
            item.z = chevronLocs[c][1] + 6.5;
            item.y = rs.roadDeckY;
        } else {
            item.x = chevronLocs[c][0];
            item.z = chevronLocs[c][1];
            item.y = world.sampleTerrainHeight(item.x, item.z);
        }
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
        if (item.x < cellOriginX - 15.0 || item.x > cellOriginX + cellSizeM + 15.0) continue;
        if (item.z < cellOriginZ - 15.0 || item.z > cellOriginZ + cellSizeM + 15.0) continue;

        const float lx = static_cast<float>(item.x - cellOriginX);
        const float lz = static_cast<float>(item.z - cellOriginZ);
        const float by = static_cast<float>(item.y);
        const float cosR = std::cos(item.rotationRad);
        const float sinR = std::sin(item.rotationRad);

        auto rotX = [&](float dx, float dz) { return lx + dx * cosR - dz * sinR; };
        auto rotZ = [&](float dx, float dz) { return lz + dx * sinR + dz * cosR; };

        if (item.type == FurnitureType::TRAFFIC_LIGHT_SIGNAL) {
            const float pr = 0.09f;
            appendQuad(lx - pr, by, lz - pr, lx + pr, by, lz - pr,
                       lx + pr, by + 5.5f, lz - pr, lx - pr, by + 5.5f, lz - pr, 0.22f, 0.24f, 0.26f);
            appendQuad(lx + pr, by, lz + pr, lx - pr, by, lz + pr,
                       lx - pr, by + 5.5f, lz + pr, lx + pr, by + 5.5f, lz + pr, 0.22f, 0.24f, 0.26f);

            const float hy = by + 3.8f;
            appendQuad(rotX(-0.20f, 0.12f), hy, rotZ(-0.20f, 0.12f),
                       rotX( 0.20f, 0.12f), hy, rotZ( 0.20f, 0.12f),
                       rotX( 0.20f, 0.12f), hy + 1.15f, rotZ( 0.20f, 0.12f),
                       rotX(-0.20f, 0.12f), hy + 1.15f, rotZ(-0.20f, 0.12f), 0.08f, 0.08f, 0.08f);

            const float lr = (item.currentSignalAspect == 0) ? 1.0f : 0.25f;
            const float la = (item.currentSignalAspect == 1) ? 1.0f : 0.25f;
            const float lg = (item.currentSignalAspect == 2) ? 1.0f : 0.25f;

            // Red
            appendQuad(rotX(-0.11f, 0.15f), hy + 0.78f, rotZ(-0.11f, 0.15f),
                       rotX( 0.11f, 0.15f), hy + 0.78f, rotZ( 0.11f, 0.15f),
                       rotX( 0.11f, 0.15f), hy + 1.00f, rotZ( 0.11f, 0.15f),
                       rotX(-0.11f, 0.15f), hy + 1.00f, rotZ(-0.11f, 0.15f), lr, 0.04f, 0.04f);
            // Amber
            appendQuad(rotX(-0.11f, 0.15f), hy + 0.46f, rotZ(-0.11f, 0.15f),
                       rotX( 0.11f, 0.15f), hy + 0.46f, rotZ( 0.11f, 0.15f),
                       rotX( 0.11f, 0.15f), hy + 0.68f, rotZ( 0.11f, 0.15f),
                       rotX(-0.11f, 0.15f), hy + 0.68f, rotZ(-0.11f, 0.15f), la, la * 0.75f, 0.04f);
            // Green
            appendQuad(rotX(-0.11f, 0.15f), hy + 0.14f, rotZ(-0.11f, 0.15f),
                       rotX( 0.11f, 0.15f), hy + 0.14f, rotZ( 0.11f, 0.15f),
                       rotX( 0.11f, 0.15f), hy + 0.36f, rotZ( 0.11f, 0.15f),
                       rotX(-0.11f, 0.15f), hy + 0.36f, rotZ(-0.11f, 0.15f), 0.04f, lg, 0.12f);
        } else if (item.type == FurnitureType::HIGHWAY_GANTRY) {
            const float spanW = 24.0f;
            const float clearanceH = 6.4f;
            const float gy = by + clearanceH;

            // Left & Right steel pillars (outside motorway lanes)
            appendQuad(rotX(-spanW * 0.5f - 0.25f, 0.0f), by, rotZ(-spanW * 0.5f - 0.25f, 0.0f),
                       rotX(-spanW * 0.5f + 0.25f, 0.0f), by, rotZ(-spanW * 0.5f + 0.25f, 0.0f),
                       rotX(-spanW * 0.5f + 0.25f, 0.0f), gy + 3.0f, rotZ(-spanW * 0.5f + 0.25f, 0.0f),
                       rotX(-spanW * 0.5f - 0.25f, 0.0f), gy + 3.0f, rotZ(-spanW * 0.5f - 0.25f, 0.0f), 0.52f, 0.54f, 0.56f);
            appendQuad(rotX( spanW * 0.5f - 0.25f, 0.0f), by, rotZ( spanW * 0.5f - 0.25f, 0.0f),
                       rotX( spanW * 0.5f + 0.25f, 0.0f), by, rotZ( spanW * 0.5f + 0.25f, 0.0f),
                       rotX( spanW * 0.5f + 0.25f, 0.0f), gy + 3.0f, rotZ( spanW * 0.5f + 0.25f, 0.0f),
                       rotX( spanW * 0.5f - 0.25f, 0.0f), gy + 3.0f, rotZ( spanW * 0.5f - 0.25f, 0.0f), 0.52f, 0.54f, 0.56f);

            // Overhead Sign Board (Blue European Motorway Sign, double-sided)
            appendQuad(rotX(-spanW * 0.42f, 0.14f), gy + 0.4f, rotZ(-spanW * 0.42f, 0.14f),
                       rotX( spanW * 0.42f, 0.14f), gy + 0.4f, rotZ( spanW * 0.42f, 0.14f),
                       rotX( spanW * 0.42f, 0.14f), gy + 2.8f, rotZ( spanW * 0.42f, 0.14f),
                       rotX(-spanW * 0.42f, 0.14f), gy + 2.8f, rotZ(-spanW * 0.42f, 0.14f), 0.08f, 0.32f, 0.72f);
            appendQuad(rotX( spanW * 0.42f, -0.14f), gy + 0.4f, rotZ( spanW * 0.42f, -0.14f),
                       rotX(-spanW * 0.42f, -0.14f), gy + 0.4f, rotZ(-spanW * 0.42f, -0.14f),
                       rotX(-spanW * 0.42f, -0.14f), gy + 2.8f, rotZ(-spanW * 0.42f, -0.14f),
                       rotX( spanW * 0.42f, -0.14f), gy + 2.8f, rotZ( spanW * 0.42f, -0.14f), 0.08f, 0.32f, 0.72f);
        } else if (item.type == FurnitureType::KILOMETER_POST) {
            appendQuad(lx - 0.18f, by, lz - 0.18f, lx + 0.18f, by, lz - 0.18f,
                       lx + 0.18f, by + 0.85f, lz - 0.18f, lx - 0.18f, by + 0.85f, lz - 0.18f, 0.90f, 0.90f, 0.90f);
            appendQuad(lx + 0.18f, by, lz + 0.18f, lx - 0.18f, by, lz + 0.18f,
                       lx - 0.18f, by + 0.85f, lz + 0.18f, lx + 0.18f, by + 0.85f, lz + 0.18f, 0.90f, 0.90f, 0.90f);
        } else if (item.type == FurnitureType::STREET_SIGN) {
            appendQuad(lx - 0.05f, by, lz, lx + 0.05f, by, lz,
                       lx + 0.05f, by + 2.4f, lz, lx - 0.05f, by + 2.4f, lz, 0.65f, 0.65f, 0.68f);
            appendQuad(rotX(-0.45f, 0.06f), by + 1.8f, rotZ(-0.45f, 0.06f),
                       rotX( 0.45f, 0.06f), by + 1.8f, rotZ( 0.45f, 0.06f),
                       rotX( 0.45f, 0.06f), by + 2.4f, rotZ( 0.45f, 0.06f),
                       rotX(-0.45f, 0.06f), by + 2.4f, rotZ(-0.45f, 0.06f), 0.88f, 0.75f, 0.12f);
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
