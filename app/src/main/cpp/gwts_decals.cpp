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
    staticDecals.reserve(2048);

    // Crosswalk zebra stripes and stop lines aligned cleanly to actual junction approach legs
    for (const auto& junc : world.roadNetwork.junctions) {
        if (junc.kind == RoadJunctionKind::OFF_RAMP_DIVERGE || junc.kind == RoadJunctionKind::ON_RAMP_MERGE) {
            continue;
        }
        const float mouthDist = static_cast<float>(junc.radiusM * 0.92);
        const double decalY = junc.y + 0.032; // Flush above +0.02m asphalt & +0.014m lane paint

        for (double a : junc.approachAnglesRad) {
            const float fa = static_cast<float>(a);
            const double mx = junc.x + std::cos(fa) * mouthDist;
            const double mz = junc.z + std::sin(fa) * mouthDist;

            // Stop line (solid white bar 0.4m x 4.8m)
            DecalQuad stopBar{};
            stopBar.type = DecalType::STOP_LINE;
            stopBar.x = mx; stopBar.z = mz; stopBar.y = decalY;
            stopBar.widthM = 4.8f; stopBar.lengthM = 0.40f;
            stopBar.rotationRad = fa + 1.570796f;
            stopBar.alpha = 0.95f;
            stopBar.color[0] = 0.92f; stopBar.color[1] = 0.92f; stopBar.color[2] = 0.90f;
            staticDecals.push_back(stopBar);

            // Zebra stripes only on signalized/city street mouths (skip motorway-only roundabouts)
            if (!junc.isRoundabout && junc.primaryTier != RoadTier::RURAL_DIRT) {
                const double zx = junc.x + std::cos(fa) * (mouthDist - 2.2);
                const double zz = junc.z + std::sin(fa) * (mouthDist - 2.2);
                const float perpX = -std::sin(fa);
                const float perpZ =  std::cos(fa);

                for (int s = -2; s <= 3; ++s) {
                    const float sOff = (s - 0.5f) * 0.85f;
                    DecalQuad stripe{};
                    stripe.type = DecalType::CROSSWALK_STRIPE;
                    stripe.x = zx + perpX * sOff;
                    stripe.z = zz + perpZ * sOff;
                    stripe.y = decalY;
                    stripe.widthM = 0.48f;
                    stripe.lengthM = 2.8f;
                    stripe.rotationRad = fa;
                    stripe.alpha = 0.92f;
                    stripe.color[0] = 0.90f; stripe.color[1] = 0.90f; stripe.color[2] = 0.88f;
                    staticDecals.push_back(stripe);
                }
            }
        }

        // Storm drain / manhole cover (placed in lane outside roundabout islands)
        if (!junc.isRoundabout) {
            DecalQuad manhole{};
            manhole.type = DecalType::MANHOLE_COVER;
            manhole.x = junc.x + 2.2; manhole.z = junc.z + 1.8; manhole.y = decalY - 0.002;
            manhole.widthM = 0.85f; manhole.lengthM = 0.85f;
            manhole.rotationRad = 0.0f;
            manhole.alpha = 0.88f;
            manhole.color[0] = 0.22f; manhole.color[1] = 0.22f; manhole.color[2] = 0.24f;
            staticDecals.push_back(manhole);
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
        const int32_t base = static_cast<int32_t>(verts.size() / 10);
        const float qv[4][10] = {
            {x0, y0, z0, 0.0f, 1.0f, 0.0f, r, g, b, a},
            {x1, y1, z1, 0.0f, 1.0f, 0.0f, r, g, b, a},
            {x2, y2, z2, 0.0f, 1.0f, 0.0f, r, g, b, a},
            {x3, y3, z3, 0.0f, 1.0f, 0.0f, r, g, b, a}
        };
        for (int i = 0; i < 4; ++i) verts.insert(verts.end(), qv[i], qv[i] + 10);
        inds.push_back(base + 0); inds.push_back(base + 1); inds.push_back(base + 2);
        inds.push_back(base + 0); inds.push_back(base + 2); inds.push_back(base + 3);
    };

    // Draw static decals (with CCW +Y upward winding)
    for (const auto& d : staticDecals) {
        if (d.x < cellOriginX || d.x > cellOriginX + cellSizeM) continue;
        if (d.z < cellOriginZ || d.z > cellOriginZ + cellSizeM) continue;

        const float lx = static_cast<float>(d.x - cellOriginX);
        const float lz = static_cast<float>(d.z - cellOriginZ);
        const float ly = static_cast<float>(d.y);

        const float hw = d.widthM * 0.5f;
        const float hl = d.lengthM * 0.5f;
        const float cosR = std::cos(d.rotationRad);
        const float sinR = std::sin(d.rotationRad);

        const float c0x = -hw * cosR - -hl * sinR, c0z = -hw * sinR + -hl * cosR;
        const float c1x = -hw * cosR -  hl * sinR, c1z = -hw * sinR +  hl * cosR;
        const float c2x =  hw * cosR -  hl * sinR, c2z =  hw * sinR +  hl * cosR;
        const float c3x =  hw * cosR - -hl * sinR, c3z =  hw * sinR + -hl * cosR;

        appendQuad(lx + c0x, ly, lz + c0z, lx + c1x, ly, lz + c1z,
                   lx + c2x, ly, lz + c2z, lx + c3x, ly, lz + c3z,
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
