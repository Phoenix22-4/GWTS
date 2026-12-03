#include "gwts_power_grid.hpp"
#include <algorithm>
#include <cmath>

namespace gwts {

void PowerGridSystem::buildGridCorridors(const ContinentalTerrainWorld& world) {
    pylons.clear();
    cables.clear();
    pylons.reserve(128);
    cables.reserve(160);

    // 400kV HV transmission corridor from Seaport (-5700, -150) across country to Metro (0, -2400) and Alpine Substation (4800, 3600)
    const std::vector<std::pair<double, double>> corridorWaypoints = {
        {-5700.0, -150.0}, {-4600.0, -650.0}, {-3500.0, -1450.0}, {-2200.0, -2100.0},
        {-1100.0, -2350.0}, {180.0, -2400.0}, {1400.0, -1800.0}, {2600.0, -600.0},
        {3400.0, 950.0}, {4200.0, 2400.0}, {4800.0, 3600.0}
    };

    // Subdivide corridor with 280m tower spacing, skipping any point overlapping roads/rail/water/hubs
    std::vector<std::pair<double, double>> towerPoints;
    for (size_t i = 0; i + 1 < corridorWaypoints.size(); ++i) {
        const double x0 = corridorWaypoints[i].first, z0 = corridorWaypoints[i].second;
        const double x1 = corridorWaypoints[i + 1].first, z1 = corridorWaypoints[i + 1].second;
        const double dist = std::sqrt((x1 - x0) * (x1 - x0) + (z1 - z0) * (z1 - z0));
        const int steps = std::max(1, static_cast<int>(dist / 280.0));
        for (int s = 0; s < steps; ++s) {
            const double t = static_cast<double>(s) / steps;
            const double candX = x0 + (x1 - x0) * t;
            const double candZ = z0 + (z1 - z0) * t;
            if (world.sampleTerrainHeight(candX, candZ) >= 2.0 &&
                world.isClearForPropPlacement(candX, candZ, 4.5, 4.5)) {
                towerPoints.emplace_back(candX, candZ);
            }
        }
    }
    const auto& lastWp = corridorWaypoints.back();
    if (world.isClearForPropPlacement(lastWp.first, lastWp.second, 4.5, 4.5)) {
        towerPoints.push_back(lastWp);
    }

    // Place HV Lattice Pylons (34m tall, 14m crossarm)
    int prevHvIdx = -1;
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
        const int curIdx = static_cast<int>(pylons.size());
        pylons.push_back(p);

        // Add 3-phase catenary cables to previous HV pylon
        if (prevHvIdx >= 0) {
            const auto& prev = pylons[prevHvIdx];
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
        prevHvIdx = curIdx;
    }

    // Roadside distribution poles (9.5m tall utility poles placed along rural & secondary road corridors with overhead distribution lines)
    int prevDistIdx = -1;
    for (const auto& seg : world.roadNetwork.segments) {
        if (seg.isBridge || seg.isTunnel) { prevDistIdx = -1; continue; }
        const float roadHalfW = roadTierSpec(seg.tier).halfWidthM;
        if (roadHalfW > 5.8f) { prevDistIdx = -1; continue; }
        const double mx = (seg.x0 + seg.x1) * 0.5;
        const double mz = (seg.z0 + seg.z1) * 0.5;
        const double dx = seg.x1 - seg.x0, dz = seg.z1 - seg.z0;
        const double len = std::max(1.0, std::sqrt(dx * dx + dz * dz));
        const double rx = -dz / len, rz = dx / len;
        const double px = mx + rx * (roadHalfW + 4.5);
        const double pz = mz + rz * (roadHalfW + 4.5);

        if (prevDistIdx >= 0) {
            const auto& prevP = pylons[prevDistIdx];
            const double dPrev = std::hypot(px - prevP.x, pz - prevP.z);
            if (dPrev < 52.0) continue;
        }
        if (!world.isClearForPropPlacement(px, pz, 1.8, 1.8)) { prevDistIdx = -1; continue; }
        RoadSample rs;
        if (world.roadNetwork.sampleRoadAt(px, pz, rs, false) && rs.distanceM < roadHalfW + 3.0) continue;
        const double py = world.sampleTerrainHeight(px, pz);
        if (py < 2.0) continue;

        PowerPylon pole{};
        pole.id = static_cast<int32_t>(pylons.size());
        pole.x = px;
        pole.y = py;
        pole.z = pz;
        pole.heightM = 9.5f;
        pole.crossarmWidthM = 2.2f;
        pole.rotationRad = static_cast<float>(std::atan2(dx, dz));
        pole.isHighVoltageLattice = false;
        const int curIdx = static_cast<int>(pylons.size());
        pylons.push_back(pole);

        if (prevDistIdx >= 0) {
            const auto& prevP = pylons[prevDistIdx];
            const double span = std::hypot(pole.x - prevP.x, pole.z - prevP.z);
            if (span > 25.0 && span < 95.0) {
                for (int ph = -1; ph <= 1; ph += 2) {
                    const float off = ph * 0.85f;
                    const double c0 = std::cos(prevP.rotationRad + 1.570796), s0 = std::sin(prevP.rotationRad + 1.570796);
                    const double c1 = std::cos(pole.rotationRad + 1.570796), s1 = std::sin(pole.rotationRad + 1.570796);
                    PowerCableSpan wire{};
                    wire.fromPylonId = prevP.id;
                    wire.toPylonId = pole.id;
                    wire.x0 = prevP.x + c0 * off; wire.y0 = prevP.y + prevP.heightM - 0.35; wire.z0 = prevP.z + s0 * off;
                    wire.x1 = pole.x  + c1 * off; wire.y1 = pole.y  + pole.heightM  - 0.35; wire.z1 = pole.z  + s1 * off;
                    wire.sagM = static_cast<float>(std::min(2.2, span * 0.025));
                    cables.push_back(wire);
                }
            }
        }
        prevDistIdx = curIdx;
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
        const float e1x = x1 - x0, e1y = y1 - y0, e1z = z1 - z0;
        const float e2x = x2 - x0, e2y = y2 - y0, e2z = z2 - z0;
        float nx = e1y * e2z - e1z * e2y;
        float ny = e1z * e2x - e1x * e2z;
        float nz = e1x * e2y - e1y * e2x;
        const float nLen = std::max(1e-5f, std::sqrt(nx * nx + ny * ny + nz * nz));
        nx /= nLen; ny /= nLen; nz /= nLen;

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

    // Draw oriented pylons & poles strictly within owning cell
    for (const auto& p : pylons) {
        if (p.x < cellOriginX || p.x >= cellOriginX + cellSizeM) continue;
        if (p.z < cellOriginZ || p.z >= cellOriginZ + cellSizeM) continue;

        const float lx = static_cast<float>(p.x - cellOriginX);
        const float lz = static_cast<float>(p.z - cellOriginZ);
        const float by = static_cast<float>(p.y - 0.35);
        const float ty = static_cast<float>(p.y) + p.heightM;
        const float c = std::cos(p.rotationRad), s = std::sin(p.rotationRad);
        auto rotXZ = [&](float rx, float rz) -> std::pair<float, float> {
            return {lx + rx * c - rz * s, lz + rx * s + rz * c};
        };
        auto appendRotQuad = [&](float x0, float y0, float z0, float x1, float y1, float z1,
                                 float x2, float y2, float z2, float x3, float y3, float z3,
                                 float r, float g, float b) {
            const auto p0 = rotXZ(x0, z0), p1 = rotXZ(x1, z1), p2 = rotXZ(x2, z2), p3 = rotXZ(x3, z3);
            appendQuad(p0.first, y0, p0.second, p1.first, y1, p1.second,
                       p2.first, y2, p2.second, p3.first, y3, p3.second, r, g, b);
        };

        if (p.isHighVoltageLattice) {
            const float bHalf = 3.6f;
            const float tHalf = 1.1f;
            const float gr = 0.55f, gg = 0.58f, gb = 0.62f;

            // 4 Tapered Rotated Steel Corner Legs
            appendRotQuad(-bHalf, by, -bHalf, -bHalf + 0.38f, by, -bHalf,
                          -tHalf + 0.25f, ty, -tHalf, -tHalf, ty, -tHalf, gr, gg, gb);
            appendRotQuad(bHalf - 0.38f, by, -bHalf, bHalf, by, -bHalf,
                          tHalf, ty, -tHalf, tHalf - 0.25f, ty, -tHalf, gr, gg, gb);
            appendRotQuad(bHalf, by, bHalf, bHalf - 0.38f, by, bHalf,
                          tHalf - 0.25f, ty, tHalf, tHalf, ty, tHalf, gr, gg, gb);
            appendRotQuad(-bHalf + 0.38f, by, bHalf, -bHalf, by, bHalf,
                          -tHalf, ty, tHalf, -tHalf + 0.25f, ty, tHalf, gr, gg, gb);

            // Oriented crossarm horizontal girders
            const float cw = p.crossarmWidthM * 0.5f;
            const float armY = ty - 2.5f;
            appendRotQuad(-cw, armY, -0.4f, cw, armY, -0.4f, cw, armY + 0.6f, -0.4f, -cw, armY + 0.6f, -0.4f, gr, gg, gb);
            appendRotQuad(cw, armY, 0.4f, -cw, armY, 0.4f, -cw, armY + 0.6f, 0.4f, cw, armY + 0.6f, 0.4f, gr, gg, gb);
            appendRotQuad(-cw, armY + 0.6f, 0.4f, cw, armY + 0.6f, 0.4f, cw, armY + 0.6f, -0.4f, -cw, armY + 0.6f, -0.4f, gr, gg, gb);
        } else {
            const float pr = 0.16f;
            appendRotQuad(-pr, by, -pr, pr, by, -pr, pr * 0.8f, ty, -pr * 0.8f, -pr * 0.8f, ty, -pr * 0.8f, 0.42f, 0.32f, 0.22f);
            appendRotQuad(pr, by, pr, -pr, by, pr, -pr * 0.8f, ty, pr * 0.8f, pr * 0.8f, ty, pr * 0.8f, 0.42f, 0.32f, 0.22f);
            appendRotQuad(-1.1f, ty - 0.4f, -0.08f, 1.1f, ty - 0.4f, -0.08f,
                          1.1f, ty - 0.22f, -0.08f, -1.1f, ty - 0.22f, -0.08f, 0.38f, 0.30f, 0.20f);
        }
    }

    // Draw Catenary Cables using true cosh profile and segment-midpoint cell ownership
    for (const auto& c : cables) {
        const double minX = std::min(c.x0, c.x1) - 1.0, maxX = std::max(c.x0, c.x1) + 1.0;
        const double minZ = std::min(c.z0, c.z1) - 1.0, maxZ = std::max(c.z0, c.z1) + 1.0;
        if (maxX < cellOriginX || minX >= cellOriginX + cellSizeM) continue;
        if (maxZ < cellOriginZ || minZ >= cellOriginZ + cellSizeM) continue;

        const double cdx = c.x1 - c.x0, cdz = c.z1 - c.z0;
        const double clen = std::max(1.0, std::sqrt(cdx * cdx + cdz * cdz));
        const float pxOff = static_cast<float>(-cdz / clen) * 0.05f;
        const float pzOff = static_cast<float>( cdx / clen) * 0.05f;

        // True catenary parameter scaled so normalized sag(0.5) == sagM and sag(0) == sag(1) == 0
        const double catDenom = std::max(1e-4, std::cosh(1.0) - 1.0);
        constexpr int kSegments = 8;
        for (int s = 0; s < kSegments; ++s) {
            const float t0 = s / static_cast<float>(kSegments);
            const float t1 = (s + 1) / static_cast<float>(kSegments);
            const double tm = 0.5 * (t0 + t1);
            const double wMidX = c.x0 + cdx * tm;
            const double wMidZ = c.z0 + cdz * tm;
            if (wMidX < cellOriginX || wMidX >= cellOriginX + cellSizeM) continue;
            if (wMidZ < cellOriginZ || wMidZ >= cellOriginZ + cellSizeM) continue;

            const float sag0 = c.sagM * static_cast<float>((std::cosh(1.0) - std::cosh(2.0 * t0 - 1.0)) / catDenom);
            const float sag1 = c.sagM * static_cast<float>((std::cosh(1.0) - std::cosh(2.0 * t1 - 1.0)) / catDenom);

            const float x0 = static_cast<float>(c.x0 + cdx * t0 - cellOriginX);
            const float y0 = static_cast<float>(c.y0 + (c.y1 - c.y0) * t0 - sag0);
            const float z0 = static_cast<float>(c.z0 + cdz * t0 - cellOriginZ);

            const float x1 = static_cast<float>(c.x0 + cdx * t1 - cellOriginX);
            const float y1 = static_cast<float>(c.y0 + (c.y1 - c.y0) * t1 - sag1);
            const float z1 = static_cast<float>(c.z0 + cdz * t1 - cellOriginZ);

            // Vertical & horizontal crossed conductor strips so cable stays crisp from any angle
            appendQuad(x0, y0 - 0.05f, z0, x1, y1 - 0.05f, z1,
                       x1, y1 + 0.05f, z1, x0, y0 + 0.05f, z0, 0.14f, 0.15f, 0.18f);
            appendQuad(x0 - pxOff, y0, z0 - pzOff, x0 + pxOff, y0, z0 + pzOff,
                       x1 + pxOff, y1, z1 + pzOff, x1 - pxOff, y1, z1 - pzOff, 0.14f, 0.15f, 0.18f);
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
