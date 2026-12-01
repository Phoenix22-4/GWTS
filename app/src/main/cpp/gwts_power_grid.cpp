#include "gwts_power_grid.hpp"
#include <algorithm>
#include <cmath>

namespace gwts {

void PowerGridSystem::buildGridCorridors(const ContinentalTerrainWorld& world) {
    pylons.clear();
    cables.clear();
    pylons.reserve(128);
    cables.reserve(128);

    // 400kV HV transmission corridor from Seaport (-5800, -100) across country to Metro (0, -2200) and Alpine Substation (4500, 3200)
    const std::vector<std::pair<double, double>> corridorWaypoints = {
        {-5700.0, -150.0}, {-4600.0, -650.0}, {-3500.0, -1450.0}, {-2200.0, -2100.0},
        {-1100.0, -2350.0}, {0.0, -2400.0}, {1400.0, -1800.0}, {2600.0, -600.0},
        {3400.0, 950.0}, {4200.0, 2400.0}, {4800.0, 3600.0}
    };

    // Subdivide corridor with 280m tower spacing
    std::vector<std::pair<double, double>> towerPoints;
    for (size_t i = 0; i + 1 < corridorWaypoints.size(); ++i) {
        const double x0 = corridorWaypoints[i].first, z0 = corridorWaypoints[i].second;
        const double x1 = corridorWaypoints[i + 1].first, z1 = corridorWaypoints[i + 1].second;
        const double dist = std::sqrt((x1 - x0) * (x1 - x0) + (z1 - z0) * (z1 - z0));
        const int steps = std::max(1, static_cast<int>(dist / 280.0));
        for (int s = 0; s < steps; ++s) {
            const double t = static_cast<double>(s) / steps;
            towerPoints.emplace_back(x0 + (x1 - x0) * t, z0 + (z1 - z0) * t);
        }
    }
    towerPoints.push_back(corridorWaypoints.back());

    // Place HV Lattice Pylons (34m tall, 14m crossarm)
    for (size_t i = 0; i < towerPoints.size(); ++i) {
        const double tx = towerPoints[i].first, tz = towerPoints[i].second;
        const double ty = world.sampleTerrainHeight(tx, tz);

        float rot = 0.0f;
        if (i + 1 < towerPoints.size()) {
            rot = static_cast<float>(std::atan2(towerPoints[i + 1].first - tx, towerPoints[i + 1].second - tz));
        } else if (i > 0) {
            rot = static_cast<float>(std::atan2(tx - towerPoints[i - 1].first, tz - towerPoints[i - 1].second));
        }

        PowerPylon p{};
        p.id = static_cast<int32_t>(pylons.size());
        p.x = tx;
        p.y = ty;
        p.z = tz;
        p.heightM = 34.0f;
        p.crossarmWidthM = 14.0f;
        p.rotationRad = rot;
        p.isHighVoltageLattice = true;
        pylons.push_back(p);

        // Add 3-phase catenary cables to previous pylon
        if (i > 0) {
            const auto& prev = pylons[i - 1];
            for (int phase = -1; phase <= 1; ++phase) {
                const float armOffset = phase * 6.5f;
                const double cosRot0 = std::cos(prev.rotationRad + 1.570796f);
                const double sinRot0 = std::sin(prev.rotationRad + 1.570796f);
                const double cosRot1 = std::cos(p.rotationRad + 1.570796f);
                const double sinRot1 = std::sin(p.rotationRad + 1.570796f);

                PowerCableSpan cable{};
                cable.fromPylonId = prev.id;
                cable.toPylonId = p.id;
                cable.x0 = prev.x + cosRot0 * armOffset;
                cable.y0 = prev.y + prev.heightM - 2.5f;
                cable.z0 = prev.z + sinRot0 * armOffset;
                cable.x1 = p.x + cosRot1 * armOffset;
                cable.y1 = p.y + p.heightM - 2.5f;
                cable.z1 = p.z + sinRot1 * armOffset;

                const double spanDist = std::sqrt((cable.x1 - cable.x0) * (cable.x1 - cable.x0) +
                                                  (cable.z1 - cable.z0) * (cable.z1 - cable.z0));
                cable.sagM = static_cast<float>(std::min(14.0, spanDist * 0.045));
                cables.push_back(cable);
            }
        }
    }

    // Roadside distribution poles (9.5m tall wooden/concrete utility poles along rural roads)
    for (double rz = -2200.0; rz <= 2600.0; rz += 48.0) {
        const double rx = -2600.0 + std::sin(rz * 0.005) * 85.0;
        const double ry = world.sampleTerrainHeight(rx, rz);
        PowerPylon pole{};
        pole.id = static_cast<int32_t>(pylons.size());
        pole.x = rx + 6.5; // 6.5m offset from road edge
        pole.y = ry;
        pole.z = rz;
        pole.heightM = 9.5f;
        pole.crossarmWidthM = 2.2f;
        pole.rotationRad = 0.0f;
        pole.isHighVoltageLattice = false;
        pylons.push_back(pole);
    }
}

bool PowerGridSystem::buildCellPowerGridMesh(double cellOriginX, double cellOriginZ, double cellSizeM, RichMeshData& outMesh) const {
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

    // Draw pylons
    for (const auto& p : pylons) {
        if (p.x < cellOriginX - 10.0 || p.x > cellOriginX + cellSizeM + 10.0) continue;
        if (p.z < cellOriginZ - 10.0 || p.z > cellOriginZ + cellSizeM + 10.0) continue;

        const float lx = static_cast<float>(p.x - cellOriginX);
        const float lz = static_cast<float>(p.z - cellOriginZ);
        const float by = static_cast<float>(p.y);
        const float ty = by + p.heightM;

        if (p.isHighVoltageLattice) {
            // Steel lattice tower (tapered 4-legged pyramidal lattice)
            const float bHalf = 3.6f;
            const float tHalf = 1.1f;
            const float gr = 0.55f, gg = 0.58f, gb = 0.62f; // Galvanized steel

            // 4 Corner Legs
            appendQuad(lx - bHalf, by, lz - bHalf, lx - bHalf + 0.35f, by, lz - bHalf,
                       lx - tHalf + 0.25f, ty, lz - tHalf, lx - tHalf, ty, lz - tHalf, gr, gg, gb);
            appendQuad(lx + bHalf - 0.35f, by, lz - bHalf, lx + bHalf, by, lz - bHalf,
                       lx + tHalf, ty, lz - tHalf, lx + tHalf - 0.25f, ty, lz - tHalf, gr, gg, gb);
            appendQuad(lx + bHalf - 0.35f, by, lz + bHalf, lx + bHalf, by, lz + bHalf,
                       lx + tHalf, ty, lz + tHalf, lx + tHalf - 0.25f, ty, lz + tHalf, gr, gg, gb);
            appendQuad(lx - bHalf, by, lz + bHalf, lx - bHalf + 0.35f, by, lz + bHalf,
                       lx - tHalf + 0.25f, ty, lz + tHalf, lx - tHalf, ty, lz + tHalf, gr, gg, gb);

            // Crossarm horizontal girder at top
            const float cw = p.crossarmWidthM * 0.5f;
            const float armY = ty - 2.5f;
            appendQuad(lx - cw, armY, lz - 0.4f, lx + cw, armY, lz - 0.4f,
                       lx + cw, armY + 0.6f, lz - 0.4f, lx - cw, armY + 0.6f, lz - 0.4f, gr, gg, gb);
            appendQuad(lx - cw, armY, lz + 0.4f, lx + cw, armY, lz + 0.4f,
                       lx + cw, armY + 0.6f, lz + 0.4f, lx - cw, armY + 0.6f, lz + 0.4f, gr, gg, gb);
        } else {
            // Wooden utility pole
            const float pr = 0.16f;
            appendQuad(lx - pr, by, lz, lx + pr, by, lz,
                       lx + pr * 0.8f, ty, lz, lx - pr * 0.8f, ty, lz, 0.42f, 0.32f, 0.22f);
            appendQuad(lx, by, lz - pr, lx, by, lz + pr,
                       lx, ty, lz + pr * 0.8f, lx, ty, lz - pr * 0.8f, 0.42f, 0.32f, 0.22f);
            // Crossarm
            appendQuad(lx - 1.1f, ty - 0.4f, lz - 0.08f, lx + 1.1f, ty - 0.4f, lz - 0.08f,
                       lx + 1.1f, ty - 0.25f, lz - 0.08f, lx - 1.1f, ty - 0.25f, lz - 0.08f, 0.38f, 0.30f, 0.20f);
        }
    }

    // Draw Catenary Cables with hyperbolic cosine sag
    for (const auto& c : cables) {
        const double minX = std::min(c.x0, c.x1) - 5.0, maxX = std::max(c.x0, c.x1) + 5.0;
        const double minZ = std::min(c.z0, c.z1) - 5.0, maxZ = std::max(c.z0, c.z1) + 5.0;
        if (maxX < cellOriginX || minX > cellOriginX + cellSizeM) continue;
        if (maxZ < cellOriginZ || minZ > cellOriginZ + cellSizeM) continue;

        constexpr int kSegments = 8;
        for (int s = 0; s < kSegments; ++s) {
            const float t0 = s / static_cast<float>(kSegments);
            const float t1 = (s + 1) / static_cast<float>(kSegments);

            // Hyperbolic cosine sag profile: 4 * t * (1 - t)
            const float sag0 = c.sagM * (4.0f * t0 * (1.0f - t0));
            const float sag1 = c.sagM * (4.0f * t1 * (1.0f - t1));

            const float x0 = static_cast<float>(c.x0 + (c.x1 - c.x0) * t0 - cellOriginX);
            const float y0 = static_cast<float>(c.y0 + (c.y1 - c.y0) * t0 - sag0);
            const float z0 = static_cast<float>(c.z0 + (c.z1 - c.z0) * t0 - cellOriginZ);

            const float x1 = static_cast<float>(c.x0 + (c.x1 - c.x0) * t1 - cellOriginX);
            const float y1 = static_cast<float>(c.y0 + (c.y1 - c.y0) * t1 - sag1);
            const float z1 = static_cast<float>(c.z0 + (c.z1 - c.z0) * t1 - cellOriginZ);

            // Thin ribbon cable (0.06m thick)
            appendQuad(x0, y0 - 0.03f, z0, x1, y1 - 0.03f, z1,
                       x1, y1 + 0.03f, z1, x0, y0 + 0.03f, z0, 0.15f, 0.16f, 0.18f);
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
