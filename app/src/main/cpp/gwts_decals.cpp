#include "gwts_decals.hpp"
#include <algorithm>
#include <cmath>

namespace gwts {

DecalSystem::DecalSystem() {
    clearSkids();
}

void DecalSystem::clearSkids() {
    skidHead_ = 0;
    skidCount_ = 0;
}

void DecalSystem::addSkidSegment(double x0, double y0, double z0, double x1, double y1, double z1, float widthM, float opacity) {
    DynamicSkidSegment seg{};
    seg.x0 = x0; seg.y0 = y0 + 0.030; seg.z0 = z0; // 10mm above +0.02m asphalt deck
    seg.x1 = x1; seg.y1 = y1 + 0.030; seg.z1 = z1;
    seg.widthM = widthM;
    seg.opacity = std::clamp(opacity, 0.0f, 1.0f);

    skidBuffer_[skidHead_] = seg;
    skidHead_ = (skidHead_ + 1) % kMaxSkidSegments;
    skidCount_ = std::min(skidCount_ + 1, kMaxSkidSegments);
}

void DecalSystem::populateStaticRoadDecals(const ContinentalTerrainWorld& world) {
    staticDecals.clear();
    staticDecals.reserve(4096);

    auto makeProjectedDecal = [&](DecalType type, double cx, double cz, double fallbackY,
                                  float widthM, float lengthM, float rotRad,
                                  float r, float g, float b, float alpha) {
        DecalQuad q{};
        q.type = type;
        q.x = cx;
        q.y = fallbackY;
        q.z = cz;
        q.widthM = widthM;
        q.lengthM = lengthM;
        q.rotationRad = rotRad;
        q.alpha = alpha;
        q.color[0] = r; q.color[1] = g; q.color[2] = b;

        const float hw = widthM * 0.5f;
        const float hl = lengthM * 0.5f;
        const float cosR = std::cos(rotRad);
        const float sinR = std::sin(rotRad);
        const float lx[4] = {-hw, -hw, hw, hw};
        const float lz[4] = {-hl,  hl, hl, -hl};
        RoadSample rs;
        for (int i = 0; i < 4; ++i) {
            const double wx = cx + lx[i] * cosR - lz[i] * sinR;
            const double wz = cz + lx[i] * sinR + lz[i] * cosR;
            if (world.roadNetwork.sampleRoadAt(wx, wz, rs, true)) {
                q.cornerY[i] = rs.roadDeckY + 0.036; // +16mm over +0.02m asphalt surface
            } else {
                q.cornerY[i] = fallbackY;
            }
        }
        q.y = 0.25 * (q.cornerY[0] + q.cornerY[1] + q.cornerY[2] + q.cornerY[3]);
        staticDecals.push_back(q);
    };

    // Crosswalk zebra stripes, stop lines, directional arrows & drains aligned to junction approach legs
    for (const auto& junc : world.roadNetwork.junctions) {
        if (junc.kind == RoadJunctionKind::OFF_RAMP_DIVERGE || junc.kind == RoadJunctionKind::ON_RAMP_MERGE) {
            continue;
        }
        const float mouthDist = static_cast<float>(junc.radiusM * 0.92);
        const double decalY = junc.y + 0.036;

        for (size_t aIdx = 0; aIdx < junc.approachAnglesRad.size(); ++aIdx) {
            const float fa = static_cast<float>(junc.approachAnglesRad[aIdx]);
            const double cosA = std::cos(fa);
            const double sinA = std::sin(fa);
            const float perpX = -std::sin(fa);
            const float perpZ =  std::cos(fa);
            const double mx = junc.x + cosA * mouthDist;
            const double mz = junc.z + sinA * mouthDist;

            // Stop line (solid white bar 0.45m x 4.6m in approach lane)
            makeProjectedDecal(DecalType::STOP_LINE, mx, mz, decalY,
                               4.6f, 0.45f, fa + 1.570796f, 0.92f, 0.92f, 0.90f, 0.95f);

            // Directional lane arrows painted 12m behind stop line (straight + turn pocket arrows)
            if (junc.primaryTier != RoadTier::RURAL_DIRT) {
                const double ax = junc.x + cosA * (mouthDist + 11.5) + perpX * 1.85;
                const double az = junc.z + sinA * (mouthDist + 11.5) + perpZ * 1.85;
                // Main shaft
                makeProjectedDecal(DecalType::ARROW_STRAIGHT, ax, az, decalY,
                                   0.32f, 3.2f, fa + 1.570796f, 0.90f, 0.90f, 0.87f, 0.92f);
                // Arrowhead wings
                const double tipX = ax - cosA * 1.6;
                const double tipZ = az - sinA * 1.6;
                makeProjectedDecal(DecalType::ARROW_STRAIGHT, tipX + cosA * 0.35 + perpX * 0.25, tipZ + sinA * 0.35 + perpZ * 0.25, decalY,
                                   0.26f, 1.1f, fa + 1.570796f + 0.55f, 0.90f, 0.90f, 0.87f, 0.92f);
                makeProjectedDecal(DecalType::ARROW_STRAIGHT, tipX + cosA * 0.35 - perpX * 0.25, tipZ + sinA * 0.35 - perpZ * 0.25, decalY,
                                   0.26f, 1.1f, fa + 1.570796f - 0.55f, 0.90f, 0.90f, 0.87f, 0.92f);
            }

            // Zebra stripes on urban/arterial legs
            if (!junc.isRoundabout && junc.primaryTier != RoadTier::RURAL_DIRT) {
                const double zx = junc.x + cosA * (mouthDist - 2.2);
                const double zz = junc.z + sinA * (mouthDist - 2.2);
                for (int s = -2; s <= 3; ++s) {
                    const float sOff = (s - 0.5f) * 0.85f;
                    makeProjectedDecal(DecalType::CROSSWALK_STRIPE, zx + perpX * sOff, zz + perpZ * sOff, decalY,
                                       0.48f, 2.8f, fa, 0.90f, 0.90f, 0.88f, 0.92f);
                }
            }
        }

        // Storm drain / manhole cover (placed near gutter outside roundabout islands)
        if (!junc.isRoundabout) {
            makeProjectedDecal(DecalType::MANHOLE_COVER, junc.x + 2.2, junc.z + 1.8, decalY - 0.002,
                               0.85f, 0.85f, 0.0f, 0.22f, 0.22f, 0.24f, 0.88f);
        }
    }

    // Road-projected oil stains & weathered asphalt crack strips breaking repetition along paved corridors
    for (size_t i = 0; i < world.roadNetwork.segments.size(); i += 19) {
        const auto& seg = world.roadNetwork.segments[i];
        if (seg.isBridge || seg.isTunnel || seg.tier == RoadTier::RURAL_DIRT) continue;
        const double mx = (seg.x0 + seg.x1) * 0.5;
        const double mz = (seg.z0 + seg.z1) * 0.5;
        const double my = (seg.y0 + seg.y1) * 0.5 + 0.034;
        const float ang = static_cast<float>(std::atan2(seg.dirZ, seg.dirX));
        if ((i % 38) == 0) {
            makeProjectedDecal(DecalType::OIL_STAIN, mx + seg.rightX * 2.1, mz + seg.rightZ * 2.1, my,
                               1.6f, 2.6f, ang, 0.06f, 0.06f, 0.07f, 0.52f);
        } else {
            makeProjectedDecal(DecalType::ASPHALT_CRACK, mx - seg.rightX * 1.4, mz - seg.rightZ * 1.4, my,
                               0.16f, 3.8f, ang + 0.35f, 0.05f, 0.05f, 0.06f, 0.65f);
        }
    }
}

bool DecalSystem::buildCellDecalMesh(double cellOriginX, double cellOriginZ, double cellSizeM, RichMeshData& outMesh) const {
    std::vector<float> verts;
    std::vector<int32_t> inds;
    verts.reserve(4096);
    inds.reserve(4096);

    auto appendQuad = [&](float x0, float y0, float z0, float x1, float y1, float z1,
                          float x2, float y2, float z2, float x3, float y3, float z3,
                          float r, float g, float b, float a) {
        const float e1x = x1 - x0, e1y = y1 - y0, e1z = z1 - z0;
        const float e2x = x2 - x0, e2y = y2 - y0, e2z = z2 - z0;
        float nx = e1y * e2z - e1z * e2y;
        float ny = e1z * e2x - e1x * e2z;
        float nz = e1x * e2y - e1y * e2x;
        const float len = std::sqrt(nx * nx + ny * ny + nz * nz);
        if (len > 1e-5f) {
            nx /= len; ny /= len; nz /= len;
            if (ny < 0.0f) { nx = -nx; ny = -ny; nz = -nz; }
        } else {
            nx = 0.0f; ny = 1.0f; nz = 0.0f;
        }
        const int32_t base = static_cast<int32_t>(verts.size() / 10);
        const float qv[4][10] = {
            {x0, y0, z0, nx, ny, nz, r, g, b, a},
            {x1, y1, z1, nx, ny, nz, r, g, b, a},
            {x2, y2, z2, nx, ny, nz, r, g, b, a},
            {x3, y3, z3, nx, ny, nz, r, g, b, a}
        };
        for (int i = 0; i < 4; ++i) verts.insert(verts.end(), qv[i], qv[i] + 10);
        inds.push_back(base + 0); inds.push_back(base + 1); inds.push_back(base + 2);
        inds.push_back(base + 0); inds.push_back(base + 2); inds.push_back(base + 3);
    };

    // Draw road-surface-projected static decals (CCW +Y upward winding)
    for (const auto& d : staticDecals) {
        if (d.x < cellOriginX || d.x >= cellOriginX + cellSizeM) continue;
        if (d.z < cellOriginZ || d.z >= cellOriginZ + cellSizeM) continue;

        const float lx = static_cast<float>(d.x - cellOriginX);
        const float lz = static_cast<float>(d.z - cellOriginZ);
        const float hw = d.widthM * 0.5f;
        const float hl = d.lengthM * 0.5f;
        const float cosR = std::cos(d.rotationRad);
        const float sinR = std::sin(d.rotationRad);

        const float c0x = -hw * cosR - -hl * sinR, c0z = -hw * sinR + -hl * cosR;
        const float c1x = -hw * cosR -  hl * sinR, c1z = -hw * sinR +  hl * cosR;
        const float c2x =  hw * cosR -  hl * sinR, c2z =  hw * sinR +  hl * cosR;
        const float c3x =  hw * cosR - -hl * sinR, c3z =  hw * sinR + -hl * cosR;

        appendQuad(lx + c0x, static_cast<float>(d.cornerY[0]), lz + c0z,
                   lx + c1x, static_cast<float>(d.cornerY[1]), lz + c1z,
                   lx + c2x, static_cast<float>(d.cornerY[2]), lz + c2z,
                   lx + c3x, static_cast<float>(d.cornerY[3]), lz + c3z,
                   d.color[0], d.color[1], d.color[2], d.alpha);
    }

    // Draw dynamic ABS skid marks
    for (size_t i = 0; i < skidCount_; ++i) {
        const auto& s = skidBuffer_[i];
        if (std::max(s.x0, s.x1) < cellOriginX || std::min(s.x0, s.x1) > cellOriginX + cellSizeM) continue;
        if (std::max(s.z0, s.z1) < cellOriginZ || std::min(s.z0, s.z1) > cellOriginZ + cellSizeM) continue;

        const float lx0 = static_cast<float>(s.x0 - cellOriginX);
        const float ly0 = static_cast<float>(s.y0);
        const float lz0 = static_cast<float>(s.z0 - cellOriginZ);
        const float lx1 = static_cast<float>(s.x1 - cellOriginX);
        const float ly1 = static_cast<float>(s.y1);
        const float lz1 = static_cast<float>(s.z1 - cellOriginZ);

        const float dx = lx1 - lx0, dz = lz1 - lz0;
        const float len = std::max(1e-4f, std::sqrt(dx * dx + dz * dz));
        const float rx = (-dz / len) * (s.widthM * 0.5f);
        const float rz = ( dx / len) * (s.widthM * 0.5f);

        appendQuad(lx0 - rx, ly0, lz0 - rz, lx1 - rx, ly1, lz1 - rz,
                   lx1 + rx, ly1, lz1 + rz, lx0 + rx, ly0, lz0 + rz,
                   0.08f, 0.08f, 0.08f, s.opacity * 0.78f);
    }

    if (inds.empty()) return false;
    outMesh.vertexCount = static_cast<int32_t>(verts.size() / 10);
    outMesh.indexCount = static_cast<int32_t>(inds.size());
    outMesh.vertices10 = std::move(verts);
    outMesh.indices = std::move(inds);
    return true;
}

} // namespace gwts
