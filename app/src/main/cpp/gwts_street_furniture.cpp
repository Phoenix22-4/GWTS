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

    // 4. Place Alpine sharp turn chevron warning boards & ice warning sign
    const double chevronLocs[6][2] = {
        {5000.0, 3400.0}, {5750.0, 3950.0}, {5550.0, 4650.0},
        {6250.0, 5100.0}, {5950.0, 5700.0}, {6250.0, 6200.0}
    };
    for (int c = 0; c < 6; ++c) {
        StreetFurnitureItem item{};
        item.id = static_cast<int32_t>(items.size());
        item.type = FurnitureType::STREET_SIGN;
        item.signType = (c == 0) ? SignType::SLIPPERY_ICE
                                 : ((c % 2 == 0) ? SignType::CHEVRON_LEFT : SignType::CHEVRON_RIGHT);
        if (world.roadNetwork.sampleRoadAt(chevronLocs[c][0], chevronLocs[c][1], rs, true)) {
            double bestD2 = 1e18;
            double bestDirX = 0.0, bestDirZ = 1.0, bestRightX = 1.0, bestRightZ = 0.0;
            for (const auto& seg : world.roadNetwork.segments) {
                const double mx = 0.5 * (seg.x0 + seg.x1) - chevronLocs[c][0];
                const double mz = 0.5 * (seg.z0 + seg.z1) - chevronLocs[c][1];
                const double d2 = mx * mx + mz * mz;
                if (d2 < bestD2) {
                    bestD2 = d2;
                    bestDirX = seg.dirX; bestDirZ = seg.dirZ;
                    bestRightX = seg.rightX; bestRightZ = seg.rightZ;
                }
            }
            item.x = chevronLocs[c][0] + bestRightX * 6.8;
            item.z = chevronLocs[c][1] + bestRightZ * 6.8;
            item.y = rs.roadDeckY;
            item.rotationRad = static_cast<float>(std::atan2(bestDirX, bestDirZ));
        } else {
            item.x = chevronLocs[c][0];
            item.z = chevronLocs[c][1];
            item.y = world.sampleTerrainHeight(item.x, item.z);
            item.rotationRad = c * 0.8f;
        }
        items.push_back(item);
    }

    // 5. ProceduralGenerator-aligned Street Lamps, Transit Bus Shelters & Speed Limit Signs
    double lampAccum = 0.0;
    double shelterAccum = 0.0;
    double speedSignAccum = 0.0;
    int lampSideIdx = 0;
    for (const auto& seg : world.roadNetwork.segments) {
        if (seg.isBridge || seg.isTunnel) continue;
        const auto& spec = roadTierSpec(seg.tier);

        // Street Lamps along Metro Central city streets and Metro Ring arterial
        if (seg.tier == RoadTier::CITY_STREET || seg.routeName == "Metro_Ring") {
            lampAccum += seg.lengthM;
            if (lampAccum >= 72.0) {
                lampAccum = 0.0;
                const double side = (lampSideIdx++ % 2 == 0) ? 1.0 : -1.0;
                const double off = spec.halfWidthM + ((seg.tier == RoadTier::CITY_STREET) ? 0.95 : 1.35);
                const double lx = 0.5 * (seg.x0 + seg.x1) + seg.rightX * side * off;
                const double lz = 0.5 * (seg.z0 + seg.z1) + seg.rightZ * side * off;
                const double toRoadX = -seg.rightX * side;
                const double toRoadZ = -seg.rightZ * side;

                StreetFurnitureItem lamp{};
                lamp.id = static_cast<int32_t>(items.size());
                lamp.type = FurnitureType::STREET_LAMP;
                lamp.signType = SignType::SPEED_LIMIT_50;
                lamp.x = lx;
                lamp.z = lz;
                lamp.y = 0.5 * (seg.y0 + seg.y1) + ((seg.tier == RoadTier::CITY_STREET) ? 0.16 : 0.02);
                lamp.rotationRad = static_cast<float>(std::atan2(-toRoadX, toRoadZ));
                items.push_back(lamp);
            }
        }

        // Covered Transit Bus Shelters along urban avenues
        if (seg.tier == RoadTier::CITY_STREET && (seg.routeName == "Metro_EW" || seg.routeName == "Metro_NS")) {
            shelterAccum += seg.lengthM;
            if (shelterAccum >= 380.0) {
                shelterAccum = 0.0;
                const double side = 1.0;
                const double off = spec.halfWidthM + 1.95;
                const double bx = 0.5 * (seg.x0 + seg.x1) + seg.rightX * side * off;
                const double bz = 0.5 * (seg.z0 + seg.z1) + seg.rightZ * side * off;
                if (!world.roadNetwork.sampleRoadAt(bx, bz, rs, false) || !rs.onRoadSurface) {
                    const double toRoadX = -seg.rightX * side;
                    const double toRoadZ = -seg.rightZ * side;
                    StreetFurnitureItem shelter{};
                    shelter.id = static_cast<int32_t>(items.size());
                    shelter.type = FurnitureType::BUS_SHELTER;
                    shelter.signType = SignType::SPEED_LIMIT_50;
                    shelter.x = bx;
                    shelter.z = bz;
                    shelter.y = 0.5 * (seg.y0 + seg.y1) + 0.16;
                    shelter.rotationRad = static_cast<float>(std::atan2(-toRoadX, toRoadZ));
                    items.push_back(shelter);
                }
            }
        }

        // Speed Limit Signage along Arterials & Motorways
        if (seg.tier == RoadTier::ARTERIAL || seg.tier == RoadTier::MOTORWAY) {
            speedSignAccum += seg.lengthM;
            if (speedSignAccum >= 620.0) {
                speedSignAccum = 0.0;
                const double off = spec.halfWidthM + 1.5;
                StreetFurnitureItem sign{};
                sign.id = static_cast<int32_t>(items.size());
                sign.type = FurnitureType::STREET_SIGN;
                sign.signType = (seg.tier == RoadTier::MOTORWAY) ? SignType::SPEED_LIMIT_130 : SignType::SPEED_LIMIT_80;
                sign.x = 0.5 * (seg.x0 + seg.x1) + seg.rightX * off;
                sign.z = 0.5 * (seg.z0 + seg.z1) + seg.rightZ * off;
                sign.y = 0.5 * (seg.y0 + seg.y1);
                sign.rotationRad = static_cast<float>(std::atan2(-seg.dirX, -seg.dirZ));
                items.push_back(sign);
            }
        }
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
            float sr = 0.88f, sg = 0.75f, sb = 0.12f;
            if (item.signType == SignType::SPEED_LIMIT_50 || item.signType == SignType::SPEED_LIMIT_80 ||
                item.signType == SignType::SPEED_LIMIT_130) {
                sr = 0.94f; sg = 0.94f; sb = 0.94f; // Crisp white reflective backing
                // Red regulatory ring border
                appendQuad(rotX(-0.50f, 0.04f), by + 1.75f, rotZ(-0.50f, 0.04f),
                           rotX( 0.50f, 0.04f), by + 1.75f, rotZ( 0.50f, 0.04f),
                           rotX( 0.50f, 0.04f), by + 2.65f, rotZ( 0.50f, 0.04f),
                           rotX(-0.50f, 0.04f), by + 2.65f, rotZ(-0.50f, 0.04f), 0.86f, 0.12f, 0.12f);
            }
            appendQuad(rotX(-0.40f, 0.07f), by + 1.85f, rotZ(-0.40f, 0.07f),
                       rotX( 0.40f, 0.07f), by + 1.85f, rotZ( 0.40f, 0.07f),
                       rotX( 0.40f, 0.07f), by + 2.55f, rotZ( 0.40f, 0.07f),
                       rotX(-0.40f, 0.07f), by + 2.55f, rotZ(-0.40f, 0.07f), sr, sg, sb);
        } else if (item.type == FurnitureType::STREET_LAMP) {
            // Galvanized tapered pole + gooseneck arm toward road (+Z local) + warm LED luminaire
            appendQuad(rotX(-0.07f, -0.07f), by, rotZ(-0.07f, -0.07f),
                       rotX( 0.07f, -0.07f), by, rotZ( 0.07f, -0.07f),
                       rotX( 0.05f, -0.05f), by + 6.4f, rotZ( 0.05f, -0.05f),
                       rotX(-0.05f, -0.05f), by + 6.4f, rotZ(-0.05f, -0.05f), 0.32f, 0.35f, 0.38f);
            appendQuad(rotX(-0.05f, 0.0f), by + 6.32f, rotZ(-0.05f, 0.0f),
                       rotX( 0.05f, 0.0f), by + 6.32f, rotZ( 0.05f, 0.0f),
                       rotX( 0.05f, 1.35f), by + 6.65f, rotZ( 0.05f, 1.35f),
                       rotX(-0.05f, 1.35f), by + 6.65f, rotZ(-0.05f, 1.35f), 0.38f, 0.40f, 0.44f);
            // Warm glowing lamp lens facing road below
            appendQuad(rotX(-0.18f, 1.05f), by + 6.60f, rotZ(-0.18f, 1.05f),
                       rotX( 0.18f, 1.05f), by + 6.60f, rotZ( 0.18f, 1.05f),
                       rotX( 0.18f, 1.55f), by + 6.60f, rotZ( 0.18f, 1.55f),
                       rotX(-0.18f, 1.55f), by + 6.60f, rotZ(-0.18f, 1.55f), 1.00f, 0.90f, 0.65f);
        } else if (item.type == FurnitureType::BUS_SHELTER) {
            // Covered European steel/glass transit shelter (3.6m wide x 1.4m deep x 2.5m tall)
            appendQuad(rotX(-1.8f, -0.65f), by, rotZ(-1.8f, -0.65f),
                       rotX( 1.8f, -0.65f), by, rotZ( 1.8f, -0.65f),
                       rotX( 1.8f, -0.65f), by + 2.45f, rotZ( 1.8f, -0.65f),
                       rotX(-1.8f, -0.65f), by + 2.45f, rotZ(-1.8f, -0.65f), 0.36f, 0.54f, 0.64f);
            appendQuad(rotX(-1.9f, -0.75f), by + 2.45f, rotZ(-1.9f, -0.75f),
                       rotX( 1.9f, -0.75f), by + 2.45f, rotZ( 1.9f, -0.75f),
                       rotX( 1.9f,  0.75f), by + 2.55f, rotZ( 1.9f,  0.75f),
                       rotX(-1.9f,  0.75f), by + 2.55f, rotZ(-1.9f,  0.75f), 0.18f, 0.22f, 0.28f);
            // Red/amber bus timetable header & bench
            appendQuad(rotX(-1.2f, -0.45f), by + 0.45f, rotZ(-1.2f, -0.45f),
                       rotX( 1.2f, -0.45f), by + 0.45f, rotZ( 1.2f, -0.45f),
                       rotX( 1.2f,  0.05f), by + 0.45f, rotZ( 1.2f,  0.05f),
                       rotX(-1.2f,  0.05f), by + 0.45f, rotZ(-1.2f,  0.05f), 0.56f, 0.34f, 0.18f);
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
