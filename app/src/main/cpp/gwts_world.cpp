#include "gwts_world.hpp"
#include <algorithm>
#include <cmath>
#include <unordered_set>

namespace gwts {

namespace {
inline double dist2D(double x0, double z0, double x1, double z1) {
    const double dx = x0 - x1, dz = z0 - z1;
    return std::sqrt(dx * dx + dz * dz);
}

inline double peakGauss(double x, double z, double px, double pz, double sigma, double amp) {
    if (amp <= 0.0) return 0.0;
    const double dx = x - px, dz = z - pz;
    const double d2 = dx * dx + dz * dz;
    if (d2 > sigma * sigma * 6.0) return 0.0;
    return amp * std::exp(-d2 / (2.0 * sigma * sigma));
}

void appendQuadComputedNormal(std::vector<float>& verts, std::vector<int32_t>& inds,
                              float x0, float y0, float z0,
                              float x1, float y1, float z1,
                              float x2, float y2, float z2,
                              float x3, float y3, float z3,
                              float r, float g, float b, float a = 1.0f) {
    const float ax = x1 - x0, ay = y1 - y0, az = z1 - z0;
    const float bx = x2 - x0, by = y2 - y0, bz = z2 - z0;
    float nx = ay * bz - az * by;
    float ny = az * bx - ax * bz;
    float nz = ax * by - ay * bx;
    const float len = std::sqrt(nx * nx + ny * ny + nz * nz);
    if (len > 1e-6f) { nx /= len; ny /= len; nz /= len; }
    else { nx = 0.0f; ny = 1.0f; nz = 0.0f; }

    const int32_t base = static_cast<int32_t>(verts.size() / 10);
    const float coords[12] = { x0,y0,z0, x1,y1,z1, x2,y2,z2, x3,y3,z3 };
    for (int i = 0; i < 4; ++i) {
        verts.push_back(coords[i * 3 + 0]);
        verts.push_back(coords[i * 3 + 1]);
        verts.push_back(coords[i * 3 + 2]);
        verts.push_back(nx); verts.push_back(ny); verts.push_back(nz);
        verts.push_back(r); verts.push_back(g); verts.push_back(b); verts.push_back(a);
    }
    inds.push_back(base); inds.push_back(base + 1); inds.push_back(base + 2);
    inds.push_back(base); inds.push_back(base + 2); inds.push_back(base + 3);
}

void appendQuadFixedNormal(std::vector<float>& verts, std::vector<int32_t>& inds,
                           float x0, float y0, float z0,
                           float x1, float y1, float z1,
                           float x2, float y2, float z2,
                           float x3, float y3, float z3,
                           float nx, float ny, float nz,
                           float r, float g, float b, float a = 1.0f) {
    const int32_t base = static_cast<int32_t>(verts.size() / 10);
    const float coords[12] = { x0,y0,z0, x1,y1,z1, x2,y2,z2, x3,y3,z3 };
    for (int i = 0; i < 4; ++i) {
        verts.push_back(coords[i * 3 + 0]);
        verts.push_back(coords[i * 3 + 1]);
        verts.push_back(coords[i * 3 + 2]);
        verts.push_back(nx); verts.push_back(ny); verts.push_back(nz);
        verts.push_back(r); verts.push_back(g); verts.push_back(b); verts.push_back(a);
    }
    inds.push_back(base); inds.push_back(base + 1); inds.push_back(base + 2);
    inds.push_back(base); inds.push_back(base + 2); inds.push_back(base + 3);
}

void appendBoxColumn(std::vector<float>& verts, std::vector<int32_t>& inds,
                     float cx, float bottomY, float cz,
                     float w, float h, float d,
                     float r, float g, float b) {
    const float hw = w * 0.5f, hd = d * 0.5f, topY = bottomY + h;
    appendQuadFixedNormal(verts, inds, cx - hw, bottomY, cz + hd, cx + hw, bottomY, cz + hd, cx + hw, topY, cz + hd, cx - hw, topY, cz + hd, 0,0,1, r,g,b);
    appendQuadFixedNormal(verts, inds, cx + hw, bottomY, cz - hd, cx - hw, bottomY, cz - hd, cx - hw, topY, cz - hd, cx + hw, topY, cz - hd, 0,0,-1, r,g,b);
    appendQuadFixedNormal(verts, inds, cx + hw, bottomY, cz + hd, cx + hw, bottomY, cz - hd, cx + hw, topY, cz - hd, cx + hw, topY, cz + hd, 1,0,0, r,g,b);
    appendQuadFixedNormal(verts, inds, cx - hw, bottomY, cz - hd, cx - hw, bottomY, cz + hd, cx - hw, topY, cz + hd, cx - hw, topY, cz - hd, -1,0,0, r,g,b);
}

void emitDashedLine(std::vector<float>& verts, std::vector<int32_t>& inds,
                    float sx, float sy0, float sz, float sy1,
                    float dx, float dz, float rx, float rz,
                    float segLen, float lateralOffset, float halfLineW,
                    float r, float g, float b) {
    const float dashLen = 4.5f, stride = 9.0f;
    float d = 0.5f;
    const float dyTotal = sy1 - sy0;
    while (d + 1.5f < segLen) {
        const float dEnd = std::min(d + dashLen, segLen - 0.3f);
        const float yA = sy0 + dyTotal * (d / segLen);
        const float yB = sy0 + dyTotal * (dEnd / segLen);
        const float ax = sx + dx * d + rx * lateralOffset;
        const float az = sz + dz * d + rz * lateralOffset;
        const float bx = sx + dx * dEnd + rx * lateralOffset;
        const float bz = sz + dz * dEnd + rz * lateralOffset;
        appendQuadComputedNormal(
            verts, inds,
            ax - rx * halfLineW, yA, az - rz * halfLineW,
            ax + rx * halfLineW, yA, az + rz * halfLineW,
            bx + rx * halfLineW, yB, bz + rz * halfLineW,
            bx - rx * halfLineW, yB, bz - rz * halfLineW,
            r, g, b
        );
        d += stride;
    }
}

bool isInsideCell(double wx, double wz, double cellOriginX, double cellOriginZ, double cellSizeM) {
    return wx >= cellOriginX && wx < cellOriginX + cellSizeM &&
           wz >= cellOriginZ && wz < cellOriginZ + cellSizeM;
}
} // namespace

const char* surfaceTypeName(SurfaceType s) {
    switch (s) {
        case SurfaceType::ASPHALT_DRY: return "ASPHALT_DRY";
        case SurfaceType::ASPHALT_WET: return "ASPHALT_WET";
        case SurfaceType::CONCRETE:    return "CONCRETE";
        case SurfaceType::COBBLESTONE: return "COBBLESTONE";
        case SurfaceType::GRAVEL:      return "GRAVEL";
        case SurfaceType::DIRT:        return "DIRT";
        case SurfaceType::GRASS:       return "GRASS";
        case SurfaceType::SOIL:        return "SOIL";
        case SurfaceType::ROCK:        return "ROCK";
        case SurfaceType::SNOW:        return "SNOW";
        case SurfaceType::BLACK_ICE:   return "BLACK_ICE";
        case SurfaceType::STEEL_DECK:  return "STEEL_DECK";
        case SurfaceType::WATER:       return "WATER";
        case SurfaceType::SEABED:      return "SEABED";
    }
    return "GRASS";
}

float surfaceTypeFriction(SurfaceType s) {
    switch (s) {
        case SurfaceType::ASPHALT_DRY: return 0.92f;
        case SurfaceType::ASPHALT_WET: return 0.64f;
        case SurfaceType::CONCRETE:    return 0.90f;
        case SurfaceType::COBBLESTONE: return 0.78f;
        case SurfaceType::GRAVEL:      return 0.68f;
        case SurfaceType::DIRT:        return 0.60f;
        case SurfaceType::GRASS:       return 0.56f;
        case SurfaceType::SOIL:        return 0.52f;
        case SurfaceType::ROCK:        return 0.74f;
        case SurfaceType::SNOW:        return 0.34f;
        case SurfaceType::BLACK_ICE:   return 0.14f;
        case SurfaceType::STEEL_DECK:  return 0.85f;
        case SurfaceType::WATER:       return 0.25f;
        case SurfaceType::SEABED:      return 0.42f;
    }
    return 0.56f;
}

// =========================================================================
// HydrologySystem
// =========================================================================
HydrologySystem::HydrologySystem() : buckets_(kGridCells * kGridCells) {
    nodes = {
        {6200.0, 7200.0, 2150.0, 5.5, 1.8, 2.2, HydroSegmentKind::SNOWMELT_STREAM},
        {5650.0, 6450.0, 1780.0, 6.5, 2.0, 2.2, HydroSegmentKind::SNOWMELT_STREAM},
        {5100.0, 5600.0, 1340.0, 7.5, 2.2, 2.4, HydroSegmentKind::SNOWMELT_STREAM},
        {4650.0, 4850.0, 960.0,  8.5, 2.4, 2.5, HydroSegmentKind::SNOWMELT_STREAM},
        {4250.0, 4280.0, 640.0, 10.0, 2.8, 2.8, HydroSegmentKind::SNOWMELT_STREAM},
        {4120.0, 4120.0, 420.0, 12.0, 4.0, 4.0, HydroSegmentKind::WATERFALL_CHUTE},
        {3980.0, 3980.0, 220.0, 52.0, 16.0, 4.5, HydroSegmentKind::PLUNGE_POOL},
        {3200.0, 3400.0, 145.0, 24.0, 5.5, 3.0, HydroSegmentKind::SLOPED_RIVER},
        {2350.0, 2850.0, 88.0,  28.0, 6.0, 3.0, HydroSegmentKind::SLOPED_RIVER},
        {1200.0, 2380.0, 48.0,  34.0, 6.5, 2.8, HydroSegmentKind::SLOPED_RIVER},
        {0.0,    2120.0, 26.0,  38.0, 7.0, 2.8, HydroSegmentKind::SLOPED_RIVER},
        {-1450.0,1950.0, 16.0,  42.0, 7.5, 2.6, HydroSegmentKind::SLOPED_RIVER},
        {-2900.0,1780.0, 9.0,   46.0, 8.0, 2.4, HydroSegmentKind::SLOPED_RIVER},
        {-3850.0,1680.0, 3.5,   68.0, 9.5, 2.5, HydroSegmentKind::SHORELINE_LAKE},
        {-4550.0,1610.0, 3.5,  135.0, 11.5,2.5, HydroSegmentKind::SHORELINE_LAKE},
        {-5250.0,1545.0, 2.2,   85.0, 9.0, 2.2, HydroSegmentKind::ESTUARY},
        {-6150.0,1480.0, 0.0,   68.0, 12.0,1.8, HydroSegmentKind::ESTUARY}
    };
    for (int32_t seg = 0; seg < static_cast<int32_t>(nodes.size()) - 1; ++seg) {
        const auto& a = nodes[seg];
        const auto& b = nodes[seg + 1];
        const double maxR = std::max(a.halfWidthM, b.halfWidthM) + 60.0;
        const int minCx = std::clamp(static_cast<int>(((std::min(a.x, b.x) - maxR) - kGridMin) / kBucketCellM), 0, kGridCells - 1);
        const int maxCx = std::clamp(static_cast<int>(((std::max(a.x, b.x) + maxR) - kGridMin) / kBucketCellM), 0, kGridCells - 1);
        const int minCz = std::clamp(static_cast<int>(((std::min(a.z, b.z) - maxR) - kGridMin) / kBucketCellM), 0, kGridCells - 1);
        const int maxCz = std::clamp(static_cast<int>(((std::max(a.z, b.z) + maxR) - kGridMin) / kBucketCellM), 0, kGridCells - 1);
        for (int cz = minCz; cz <= maxCz; ++cz) {
            for (int cx = minCx; cx <= maxCx; ++cx) {
                buckets_[cz * kGridCells + cx].push_back(seg);
            }
        }
    }
}

double HydrologySystem::coastlineXAtZ(double z) const {
    return kCoastlineBaseX + std::sin(z * 0.00065) * 210.0 + std::cos(z * 0.0017) * 85.0;
}

bool HydrologySystem::sampleOceanBathymetry(double x, double z, double& outY) const {
    const double coastX = coastlineXAtZ(z);
    if (x >= coastX + 280.0) return false;
    const double offshoreDist = coastX - x;
    if (offshoreDist <= 0.0) return false;

    const double shelfT = WorldNoise::smoothstep(0.0, 1150.0, offshoreDist);
    const double abyssT = WorldNoise::smoothstep(1150.0, 2550.0, offshoreDist);
    const double abyssFloorNoise = (WorldNoise::fbm(x * 0.0018, z * 0.0018, 3) - 0.5) * 14.0;
    double depthY = -35.0 * shelfT - 215.0 * abyssT + abyssFloorNoise * abyssT;

    if (z >= -580.0 && z <= 480.0 && x < -6150.0) {
        const double zMask = 1.0 - WorldNoise::smoothstep(260.0, 580.0, std::abs(z + 50.0));
        depthY = std::min(depthY, -16.5 * zMask);
    }
    outY = std::max(depthY, kAbyssMinY);
    return true;
}

bool HydrologySystem::sampleInlandHydrology(double x, double z, HydroSample& out) const {
    out.hasInlandWater = false;
    out.channelBlendWeight = 0.0;
    out.bankBlendWeight = 0.0;
    out.foamHint = 0.0f;

    const int cx = static_cast<int>((x - kGridMin) / kBucketCellM);
    const int cz = static_cast<int>((z - kGridMin) / kBucketCellM);
    if (cx < 0 || cx >= kGridCells || cz < 0 || cz >= kGridCells) return false;

    const auto& segList = buckets_[cz * kGridCells + cx];
    if (segList.empty()) return false;

    double bestDistNorm = std::numeric_limits<double>::max();
    double bestWaterY = 0.0, bestBedY = 0.0, maxBankY = -std::numeric_limits<double>::max();
    double bestHalfW = 10.0, bestDist = 1e9;
    HydroSegmentKind bestKind = HydroSegmentKind::SLOPED_RIVER;

    for (int32_t idx : segList) {
        const auto& a = nodes[idx];
        const auto& b = nodes[idx + 1];
        const double abx = b.x - a.x, abz = b.z - a.z;
        const double lenSq = abx * abx + abz * abz;
        const double t = lenSq > 1e-6 ? std::clamp(((x - a.x) * abx + (z - a.z) * abz) / lenSq, 0.0, 1.0) : 0.0;
        const double px = a.x + abx * t, pz = a.z + abz * t;
        const double dist = std::sqrt((x - px) * (x - px) + (z - pz) * (z - pz));
        const double hw = WorldNoise::lerp(a.halfWidthM, b.halfWidthM, t);
        if (dist <= hw + 32.0) {
            const double segWaterY = WorldNoise::lerp(a.waterY, b.waterY, t);
            const double segBankY = segWaterY + WorldNoise::lerp(a.bankFreeboardM, b.bankFreeboardM, t);
            maxBankY = std::max(maxBankY, segBankY);

            const double normD = dist / hw;
            if (normD < bestDistNorm) {
                bestDistNorm = normD;
                bestDist = dist;
                bestHalfW = hw;
                bestWaterY = segWaterY;
                const double depth = WorldNoise::lerp(a.bedDepthM, b.bedDepthM, t);
                const double cNorm = std::min(normD, 1.0);
                bestBedY = bestWaterY - depth * (1.0 - cNorm * cNorm * 0.45);
                bestKind = (t < 0.5) ? a.kind : b.kind;
            }
        }
    }

    if (bestDistNorm == std::numeric_limits<double>::max()) return false;
    out.waterY = bestWaterY;
    out.targetBedY = bestBedY;
    out.minBankY = maxBankY;
    out.kind = bestKind;

    if (bestDist <= bestHalfW) {
        out.hasInlandWater = true;
        out.channelBlendWeight = 1.0;
        out.bankBlendWeight = 0.0;
        switch (bestKind) {
            case HydroSegmentKind::WATERFALL_CHUTE: out.foamHint = 0.95f; break;
            case HydroSegmentKind::PLUNGE_POOL: out.foamHint = std::clamp(1.0f - static_cast<float>(bestDist / bestHalfW), 0.35f, 0.90f); break;
            case HydroSegmentKind::SNOWMELT_STREAM: out.foamHint = 0.45f; break;
            default: out.foamHint = (bestDist > bestHalfW * 0.80) ? 0.30f : 0.08f; break;
        }
    } else {
        const double rimWidth = 14.0;
        if (bestDist <= bestHalfW + rimWidth) {
            out.bankBlendWeight = 1.0;
        } else {
            const double bankFrac = std::clamp((bestDist - (bestHalfW + rimWidth)) / 18.0, 0.0, 1.0);
            out.bankBlendWeight = 1.0 - WorldNoise::smoothstep(0.0, 1.0, bankFrac);
        }
    }
    return true;
}

double HydrologySystem::applyTerrainCarving(double x, double z, double rawHeight, HydroSample& scratch) const {
    if (HubSeaport::isInsideQuay(x, z)) return HubSeaport::kQuayY;
    double h = rawHeight;
    double oceanH = 0.0;
    if (sampleOceanBathymetry(x, z, oceanH)) {
        const double coastX = coastlineXAtZ(z);
        const double shoreBlend = WorldNoise::smoothstep(0.0, 220.0, coastX - x);
        h = WorldNoise::lerp(std::max(h, 0.05), oceanH, shoreBlend);
    }
    if (sampleInlandHydrology(x, z, scratch)) {
        if (scratch.channelBlendWeight > 0.0) {
            h = std::min(h, scratch.targetBedY);
        } else if (scratch.bankBlendWeight > 0.0) {
            h = WorldNoise::lerp(h, std::max(h, scratch.minBankY), scratch.bankBlendWeight);
        }
    }
    return h;
}

bool HydrologySystem::buildCellWaterMesh(double cellOriginX, double cellOriginZ, double cellSizeM, double stepM,
                                          const ContinentalTerrainWorld& world, RichMeshData& outMesh) const {
    const int cols = static_cast<int>(cellSizeM / stepM);
    const int vCount = (cols + 1) * (cols + 1);
    std::vector<float> verts(vCount * 10);
    std::vector<double> gridWaterY(vCount);
    std::vector<float> gridDepth(vCount);
    std::vector<float> gridFoam(vCount);
    std::vector<uint8_t> gridHasWater(vCount, 0);
    bool anyWater = false;
    HydroSample sample;

    for (int iz = 0; iz <= cols; ++iz) {
        const double wz = cellOriginZ + iz * stepM;
        for (int ix = 0; ix <= cols; ++ix) {
            const double wx = cellOriginX + ix * stepM;
            const int vIdx = iz * (cols + 1) + ix;
            const double groundY = world.sampleTerrainHeight(wx, wz);

            double wY = -1e18;
            float foam = 0.0f;
            bool isWater = false;
            if (sampleInlandHydrology(wx, wz, sample) && sample.waterY > groundY + 0.03) {
                wY = sample.waterY;
                foam = sample.foamHint;
                isWater = true;
            } else if (wx <= coastlineXAtZ(wz) + 25.0 && groundY < kSeaLevelY - 0.02) {
                wY = kSeaLevelY;
                const float d = static_cast<float>(kSeaLevelY - groundY);
                foam = (d < 2.2f) ? (1.0f - d / 2.2f) * 0.7f : 0.05f;
                isWater = true;
            }

            if (isWater) {
                anyWater = true;
                gridHasWater[vIdx] = 1;
                gridWaterY[vIdx] = wY;
                gridDepth[vIdx] = std::max(0.05f, static_cast<float>(wY - groundY));
                gridFoam[vIdx] = foam;
            } else {
                gridWaterY[vIdx] = groundY - 0.8;
                gridDepth[vIdx] = 0.05f;
                gridFoam[vIdx] = 0.35f;
            }

            const int base = vIdx * 10;
            verts[base + 0] = static_cast<float>(wx - cellOriginX);
            verts[base + 1] = static_cast<float>(gridWaterY[vIdx]);
            verts[base + 2] = static_cast<float>(wz - cellOriginZ);
            verts[base + 3] = 0.0f; verts[base + 4] = 1.0f; verts[base + 5] = 0.0f;
            verts[base + 6] = gridFoam[vIdx]; verts[base + 7] = 0.45f;
            verts[base + 8] = 0.72f; verts[base + 9] = gridDepth[vIdx];
        }
    }
    if (!anyWater) return false;

    std::vector<int32_t> indices;
    indices.reserve(cols * cols * 6);
    for (int iz = 0; iz < cols; ++iz) {
        for (int ix = 0; ix < cols; ++ix) {
            const int i00 = iz * (cols + 1) + ix;
            const int i10 = i00 + 1;
            const int i01 = i00 + (cols + 1);
            const int i11 = i01 + 1;
            if (gridHasWater[i00] || gridHasWater[i10] || gridHasWater[i01] || gridHasWater[i11]) {
                indices.push_back(i00); indices.push_back(i01); indices.push_back(i11);
                indices.push_back(i00); indices.push_back(i11); indices.push_back(i10);
            }
        }
    }
    if (indices.empty()) return false;
    outMesh.vertices10 = std::move(verts);
    outMesh.vertexCount = vCount;
    outMesh.indexCount = static_cast<int32_t>(indices.size());
    outMesh.indices = std::move(indices);
    return true;
}

// =========================================================================
// TunnelAndBridgeManager
// =========================================================================
void TunnelVolume::finalize() {
    const double dx = endX - startX, dz = endZ - startZ;
    lengthM = std::sqrt(dx * dx + dz * dz);
    dirX = dx / lengthM; dirZ = dz / lengthM;
    rightX = -dirZ; rightZ = dirX;
}

bool TunnelVolume::shouldCutTerrainMouth(double x, double z, double quadHalfSizeM) const {
    const double rx = x - startX, rz = z - startZ;
    const double along = rx * dirX + rz * dirZ;
    const double lateral = std::abs(rx * rightX + rz * rightZ);
    const bool nearStart = along >= -quadHalfSizeM && along <= (28.0 + quadHalfSizeM);
    const bool nearEnd = along >= (lengthM - 28.0 - quadHalfSizeM) && along <= (lengthM + quadHalfSizeM);
    return (nearStart || nearEnd) && lateral <= (halfWidthM + quadHalfSizeM);
}

void BridgeSpan::finalize() {
    const double dx = endX - startX, dz = endZ - startZ;
    lengthM = std::sqrt(dx * dx + dz * dz);
    dirX = dx / lengthM; dirZ = dz / lengthM;
    rightX = -dirZ; rightZ = dirX;
}

double BridgeSpan::sampleDeckYOrNaN(double x, double z) const {
    const double rx = x - startX, rz = z - startZ;
    const double along = rx * dirX + rz * dirZ;
    if (along < 0.0 || along > lengthM) return std::numeric_limits<double>::quiet_NaN();
    const double lateral = std::abs(rx * rightX + rz * rightZ);
    if (lateral > halfWidthM) return std::numeric_limits<double>::quiet_NaN();
    const double t = std::clamp(along / lengthM, 0.0, 1.0);
    return startY + (endY - startY) * t;
}

void BridgeSpan::computePierPositions(std::vector<std::pair<double, double>>& outPiers) const {
    outPiers.clear();
    double s = pierSpacingM * 0.5;
    while (s < lengthM - pierSpacingM * 0.35) {
        const double t = s / lengthM;
        outPiers.emplace_back(startX + (endX - startX) * t, startZ + (endZ - startZ) * t);
        s += pierSpacingM;
    }
}

TunnelAndBridgeManager::TunnelAndBridgeManager() {
    TunnelVolume t;
    t.id = "alpine_mont_tunnel_1200m";
    t.startX = 4600.0; t.startY = 420.0; t.startZ = 6200.0;
    t.endX = 5800.0;   t.endY = 468.0;   t.endZ = 6200.0;
    t.halfWidthM = 7.5; t.archHeightM = 8.2;
    t.finalize();
    tunnels.push_back(t);

    auto addBridge = [&](const char* id, double sx, double sy, double sz, double ex, double ey, double ez,
                         double hw, double spacing, bool cableStayed) {
        BridgeSpan b{id, sx, sy, sz, ex, ey, ez, hw, spacing, cableStayed};
        b.finalize();
        bridges.push_back(b);
    };
    addBridge("metro_river_viaduct", 0.0, 48.0, 1980.0, 0.0, 48.0, 2260.0, 11.5, 70.0, true);
    addBridge("coastal_estuary_causeway", -5960.0, 26.0, 1380.0, -5960.0, 26.0, 1620.0, 10.0, 80.0, false);
    addBridge("e50_east_river_bridge", 1200.0, 70.0, 2240.0, 1200.0, 70.0, 2520.0, 11.5, 70.0, true);
    addBridge("orbital_west_estuary_bridge", -5600.0, 28.0, 1360.0, -5600.0, 28.0, 1680.0, 11.0, 100.0, false);
    addBridge("orbital_east_river_bridge", 2350.0, 112.0, 2680.0, 2350.0, 112.0, 3020.0, 11.0, 68.0, false);
}

bool TunnelAndBridgeManager::shouldCutTerrainAt(double x, double z, double quadHalfSizeM) const {
    for (const auto& t : tunnels) if (t.shouldCutTerrainMouth(x, z, quadHalfSizeM)) return true;
    return false;
}

double TunnelAndBridgeManager::sampleTunnelDeckOrNaN(double x, double z, double refY) const {
    for (const auto& t : tunnels) {
        const double rx = x - t.startX, rz = z - t.startZ;
        const double along = rx * t.dirX + rz * t.dirZ;
        if (along < -2.0 || along > t.lengthM + 2.0) continue;
        const double lateral = std::abs(rx * (-t.dirZ) + rz * t.dirX);
        if (lateral > t.halfWidthM + 1.5) continue;
        const double frac = std::clamp(along / t.lengthM, 0.0, 1.0);
        const double deckY = t.startY + (t.endY - t.startY) * frac;
        if (refY <= deckY + t.archHeightM + 4.0) return deckY;
    }
    return std::numeric_limits<double>::quiet_NaN();
}

double TunnelAndBridgeManager::sampleBridgeDeckOrNaN(double x, double z, double refY) const {
    for (const auto& b : bridges) {
        const double deckY = b.sampleDeckYOrNaN(x, z);
        if (!std::isnan(deckY) && refY >= deckY - 4.0) return deckY;
    }
    return std::numeric_limits<double>::quiet_NaN();
}

bool TunnelAndBridgeManager::buildStructuralMeshes(double cellOriginX, double cellOriginZ, double cellSizeM,
                                                   const ContinentalTerrainWorld& world, RichMeshData& outMesh) const {
    std::vector<float> verts;
    std::vector<int32_t> inds;
    std::vector<std::pair<double, double>> piers;

    for (const auto& b : bridges) {
        const int segs = std::max(8, static_cast<int>(b.lengthM / 20.0));
        const double dx = (b.endX - b.startX) / segs;
        const double dy = (b.endY - b.startY) / segs;
        const double dz = (b.endZ - b.startZ) / segs;
        for (int s = 0; s < segs; ++s) {
            const double wx0 = b.startX + dx * s, wz0 = b.startZ + dz * s;
            if (!isInsideCell(wx0, wz0, cellOriginX, cellOriginZ, cellSizeM)) continue;
            const double x0 = wx0 - cellOriginX, y0 = b.startY + dy * s, z0 = wz0 - cellOriginZ;
            const double x1 = x0 + dx, y1 = b.startY + dy * (s + 1), z1 = z0 + dz;
            const double rx = b.rightX * b.halfWidthM, rz = b.rightZ * b.halfWidthM;
            appendQuadFixedNormal(
                verts, inds,
                static_cast<float>(x0 - rx), static_cast<float>(y0), static_cast<float>(z0 - rz),
                static_cast<float>(x0 + rx), static_cast<float>(y0), static_cast<float>(z0 + rz),
                static_cast<float>(x1 + rx), static_cast<float>(y1), static_cast<float>(z1 + rz),
                static_cast<float>(x1 - rx), static_cast<float>(y1), static_cast<float>(z1 - rz),
                0.0f, 1.0f, 0.0f, 0.26f, 0.27f, 0.29f
            );
        }
        b.computePierPositions(piers);
        for (const auto& [px, pz] : piers) {
            if (!isInsideCell(px, pz, cellOriginX, cellOriginZ, cellSizeM)) continue;
            const double groundY = world.sampleTerrainHeight(px, pz);
            const double t = std::clamp(((px - b.startX) * b.dirX + (pz - b.startZ) * b.dirZ) / b.lengthM, 0.0, 1.0);
            const double deckY = b.startY + (b.endY - b.startY) * t;
            const double pierBottom = groundY - 2.5;
            const float lx = static_cast<float>(px - cellOriginX), lz = static_cast<float>(pz - cellOriginZ);
            appendBoxColumn(verts, inds, lx, static_cast<float>(pierBottom), lz, 2.8f, static_cast<float>(deckY - pierBottom), 2.8f, 0.56f, 0.55f, 0.52f);
            if (b.isCableStayed) {
                appendBoxColumn(verts, inds, lx, static_cast<float>(deckY), lz, 2.2f, 42.0f, 2.2f, 0.82f, 0.84f, 0.86f);
            }
        }
    }

    for (const auto& t : tunnels) {
        const int segs = std::max(12, static_cast<int>(t.lengthM / 24.0));
        const double dx = (t.endX - t.startX) / segs, dy = (t.endY - t.startY) / segs, dz = (t.endZ - t.startZ) / segs;
        const double rx = (t.endZ - t.startZ) / -t.lengthM, rz = (t.endX - t.startX) / t.lengthM;
        const int archSteps = 6;
        for (int s = 0; s < segs; ++s) {
            const double wx0 = t.startX + dx * s, wz0 = t.startZ + dz * s;
            if (!isInsideCell(wx0, wz0, cellOriginX, cellOriginZ, cellSizeM)) continue;
            const double cx0 = wx0 - cellOriginX, cy0 = t.startY + dy * s, cz0 = wz0 - cellOriginZ;
            const double cx1 = cx0 + dx, cy1 = t.startY + dy * (s + 1), cz1 = cz0 + dz;
            appendQuadFixedNormal(
                verts, inds,
                static_cast<float>(cx0 - rx * t.halfWidthM), static_cast<float>(cy0), static_cast<float>(cz0 - rz * t.halfWidthM),
                static_cast<float>(cx0 + rx * t.halfWidthM), static_cast<float>(cy0), static_cast<float>(cz0 + rz * t.halfWidthM),
                static_cast<float>(cx1 + rx * t.halfWidthM), static_cast<float>(cy1), static_cast<float>(cz1 + rz * t.halfWidthM),
                static_cast<float>(cx1 - rx * t.halfWidthM), static_cast<float>(cy1), static_cast<float>(cz1 - rz * t.halfWidthM),
                0.0f, 1.0f, 0.0f, 0.34f, 0.35f, 0.36f
            );
            for (int a = 0; a < archSteps; ++a) {
                const double a0 = kPi * a / archSteps, a1 = kPi * (a + 1) / archSteps;
                const double ox0 = std::cos(a0) * t.halfWidthM, oy0 = std::sin(a0) * t.archHeightM;
                const double ox1 = std::cos(a1) * t.halfWidthM, oy1 = std::sin(a1) * t.archHeightM;
                const float nx = static_cast<float>(-std::cos((a0 + a1) * 0.5));
                const float ny = static_cast<float>(-std::sin((a0 + a1) * 0.5));
                appendQuadFixedNormal(
                    verts, inds,
                    static_cast<float>(cx0 + rx * ox0), static_cast<float>(cy0 + oy0), static_cast<float>(cz0 + rz * ox0),
                    static_cast<float>(cx0 + rx * ox1), static_cast<float>(cy0 + oy1), static_cast<float>(cz0 + rz * ox1),
                    static_cast<float>(cx1 + rx * ox1), static_cast<float>(cy1 + oy1), static_cast<float>(cz1 + rz * ox1),
                    static_cast<float>(cx1 + rx * ox0), static_cast<float>(cy1 + oy0), static_cast<float>(cz1 + rz * ox0),
                    nx, ny, 0.0f, 0.48f, 0.47f, 0.45f
                );
            }
        }
        if (isInsideCell(t.startX, t.startZ, cellOriginX, cellOriginZ, cellSizeM)) {
            const float px = static_cast<float>(t.startX - cellOriginX), pz = static_cast<float>(t.startZ - cellOriginZ);
            const float hw = static_cast<float>(t.halfWidthM);
            appendBoxColumn(verts, inds, px - 2.0f, static_cast<float>(t.startY - 2.0), pz - hw - 3.5f, 6.0f, static_cast<float>(t.archHeightM + 5.0), 5.0f, 0.45f, 0.45f, 0.44f);
            appendBoxColumn(verts, inds, px - 2.0f, static_cast<float>(t.startY - 2.0), pz + hw + 3.5f, 6.0f, static_cast<float>(t.archHeightM + 5.0), 5.0f, 0.45f, 0.45f, 0.44f);
        }
        if (isInsideCell(t.endX, t.endZ, cellOriginX, cellOriginZ, cellSizeM)) {
            const float px = static_cast<float>(t.endX - cellOriginX), pz = static_cast<float>(t.endZ - cellOriginZ);
            const float hw = static_cast<float>(t.halfWidthM);
            appendBoxColumn(verts, inds, px + 2.0f, static_cast<float>(t.endY - 2.0), pz - hw - 3.5f, 6.0f, static_cast<float>(t.archHeightM + 5.0), 5.0f, 0.45f, 0.45f, 0.44f);
            appendBoxColumn(verts, inds, px + 2.0f, static_cast<float>(t.endY - 2.0), pz + hw + 3.5f, 6.0f, static_cast<float>(t.archHeightM + 5.0), 5.0f, 0.45f, 0.45f, 0.44f);
        }
    }

    if (inds.empty()) return false;
    outMesh.vertexCount = static_cast<int32_t>(verts.size() / 10);
    outMesh.indexCount = static_cast<int32_t>(inds.size());
    outMesh.vertices10 = std::move(verts);
    outMesh.indices = std::move(inds);
    return true;
}

// =========================================================================
// RoadNetwork
// =========================================================================
const RoadTierSpec& roadTierSpec(RoadTier t) {
    static const RoadTierSpec kSpecs[5] = {
        {11.0f, 3.0f, 3, 130, SurfaceType::ASPHALT_DRY},
        {7.0f,  2.0f, 2, 80,  SurfaceType::ASPHALT_DRY},
        {5.5f,  1.5f, 1, 50,  SurfaceType::ASPHALT_DRY},
        {5.5f,  1.8f, 1, 60,  SurfaceType::ASPHALT_DRY},
        {3.5f,  1.2f, 1, 45,  SurfaceType::DIRT}
    };
    return kSpecs[static_cast<int>(t)];
}

void RoadNetwork::build(const ContinentalTerrainWorld& world) {
    segments.clear();
    hubNodes.clear();
    buckets_.assign(kGridCells * kGridCells, {});
    totalCenterlineKm = 0.0;
    totalLaneKm = 0.0;
    maxGradePercent = 0.0;

    hubNodes["Metro"] = {0.0, 0.0};
    hubNodes["Seaport"] = {-5960.0, -100.0};
    hubNodes["Airport"] = {-2400.0, -3300.0};
    hubNodes["Farmland"] = {-2600.0, 2900.0};
    hubNodes["AlpineGateway"] = {4000.0, 3000.0};
    hubNodes["AlpineHighPass"] = {6200.0, 6200.0};

    addSplineRoute("E50_TransEurope_West", RoadTier::MOTORWAY, {
        {-5960.0,-100.0},{-4800.0,-900.0},{-3500.0,-2200.0},{-2400.0,-3000.0},
        {-1100.0,-1400.0},{0.0,0.0},{1200.0,1200.0},{1200.0,2240.0}
    }, world, 0.0, false, 80.0);
    addExplicitElevRoute("E50_EastRiverBridge", RoadTier::MOTORWAY, {{1200.0,70.0,2240.0},{1200.0,70.0,2520.0}}, true, false, 60.0);
    addSplineRoute("E50_TransEurope", RoadTier::MOTORWAY, {
        {1200.0,2520.0},{2000.0,3400.0},{2900.0,4400.0},{3800.0,5400.0},{4600.0,6200.0}
    }, world, 70.0, true, 80.0);
    addExplicitElevRoute("E50_AlpineTunnel", RoadTier::MOTORWAY, {{4600.0,420.0,6200.0},{5800.0,468.0,6200.0}}, false, true, 80.0);
    addSplineRoute("E50_EastPass", RoadTier::ALPINE_PASS, {
        {5800.0,6200.0},{6700.0,6400.0},{7700.0,7200.0},{8400.0,8200.0}
    }, world, 468.0, true, 80.0);

    addSplineRoute("M1_North", RoadTier::MOTORWAY, {{0.0,-8200.0},{0.0,-4500.0},{0.0,-1200.0},{0.0,0.0},{0.0,1980.0}}, world, 0.0, false, 80.0);
    addExplicitElevRoute("M1_RiverViaduct", RoadTier::MOTORWAY, {{0.0,48.0,1980.0},{0.0,48.0,2260.0}}, true, false, 60.0);
    addSplineRoute("M1_South", RoadTier::MOTORWAY, {{0.0,2260.0},{0.0,4500.0},{0.0,8200.0}}, world, 48.0, true, 80.0);

    addSplineRoute("Coastal_South", RoadTier::ARTERIAL, {{-5960.0,-7200.0},{-5960.0,-3800.0},{-5960.0,-100.0},{-5960.0,1380.0}}, world, 0.0, false, 80.0);
    addExplicitElevRoute("Coastal_CausewayBridge", RoadTier::ARTERIAL, {{-5960.0,26.0,1380.0},{-5960.0,26.0,1620.0}}, true, false, 45.0);
    addSplineRoute("Coastal_North", RoadTier::ARTERIAL, {{-5960.0,1620.0},{-5960.0,4600.0},{-5960.0,7800.0}}, world, 26.0, true, 80.0);

    addSplineRoute("Continental_Orbital_South", RoadTier::MOTORWAY, {
        {-5600.0,1360.0},{-5600.0,-2200.0},{-4200.0,-5200.0},{-1800.0,-6600.0},
        {1400.0,-6600.0},{4200.0,-4800.0},{5600.0,-1800.0},{5600.0,1600.0},{4000.0,2200.0},{2350.0,2680.0}
    }, world, 0.0, false, 110.0);
    addExplicitElevRoute("Orbital_EastBridge", RoadTier::MOTORWAY, {{2350.0,112.0,2680.0},{2350.0,112.0,3020.0}}, true, false, 60.0);
    addSplineRoute("Continental_Orbital_North", RoadTier::MOTORWAY, {
        {2350.0,3020.0},{2600.0,4800.0},{1800.0,6200.0},{0.0,6800.0},
        {-2400.0,6500.0},{-4400.0,5200.0},{-5600.0,3400.0},{-5600.0,1680.0}
    }, world, 112.0, true, 110.0);
    addExplicitElevRoute("Orbital_WestBridge", RoadTier::MOTORWAY, {{-5600.0,28.0,1680.0},{-5600.0,28.0,1360.0}}, true, false, 60.0);

    std::vector<std::pair<double, double>> innerRing;
    innerRing.reserve(25);
    for (int i = 0; i <= 24; ++i) {
        const double ang = i * (2.0 * kPi / 24.0);
        innerRing.emplace_back(std::cos(ang) * 1150.0, std::sin(ang) * 1150.0);
    }
    addSplineRoute("Metro_Ring", RoadTier::ARTERIAL, innerRing, world, 0.0, false, 60.0);

    for (int k = -4; k <= 4; ++k) {
        const double offset = k * 210.0;
        if (std::abs(offset) > 10.0) {
            addSplineRoute("Metro_EW", RoadTier::CITY_STREET, {{-900.0, offset}, {900.0, offset}}, world, 0.0, false, 75.0);
            addSplineRoute("Metro_NS", RoadTier::CITY_STREET, {{offset, -900.0}, {offset, 900.0}}, world, 0.0, false, 75.0);
        }
    }

    addSplineRoute("Airport_Connector", RoadTier::ARTERIAL, {{-2400.0,-3000.0},{-2400.0,-3300.0}}, world, 0.0, false, 60.0);
    addSplineRoute("South_Foothill_Link", RoadTier::ARTERIAL, {{1200.0,1200.0},{2600.0,2000.0},{4000.0,3000.0}}, world, 0.0, false, 90.0);
    addSplineRoute("North_Farmland_Loop", RoadTier::ARTERIAL, {{-5600.0,3200.0},{-2600.0,2900.0},{0.0,3600.0},{1600.0,3700.0},{2350.0,3020.0}}, world, 0.0, false, 90.0);

    const std::vector<std::vector<std::pair<double, double>>> dirtLanes = {
        {{-4800.0,-2200.0},{-3200.0,-2000.0},{-1800.0,-2200.0}},
        {{-4600.0,2600.0},{-3400.0,3400.0},{-2200.0,4400.0},{-800.0,4600.0}},
        {{-3800.0,4800.0},{-2600.0,2900.0},{-1800.0,2600.0}},
        {{-3200.0,800.0},{-2400.0,-1200.0},{-1600.0,-2400.0}},
        {{1200.0,-4200.0},{2600.0,-3400.0},{3800.0,-2600.0},{5100.0,-1800.0}},
        {{1800.0,4200.0},{3200.0,4400.0},{3720.0,4080.0}}
    };
    for (size_t i = 0; i < dirtLanes.size(); ++i) {
        addSplineRoute("Rural_Dirt", RoadTier::RURAL_DIRT, dirtLanes[i], world, 0.0, false, 85.0);
    }

    addSplineRoute("Alpine_Switchbacks", RoadTier::ALPINE_PASS, {
        {4000.0,3000.0},{5100.0,3400.0},{5900.0,4000.0},{5400.0,4600.0},
        {6300.0,5100.0},{5900.0,5700.0},{6200.0,6200.0},{7300.0,6700.0},{7000.0,7400.0}
    }, world, 0.0, false, 80.0);

    for (size_t i = 0; i < segments.size(); ++i) {
        const auto& s = segments[i];
        const auto& spec = roadTierSpec(s.tier);
        const double margin = spec.halfWidthM + spec.shoulderM + kEmbankmentSkirtM + 4.0;
        const int minCx = std::clamp(static_cast<int>(((std::min(s.x0, s.x1) - margin) - kGridMin) / kBucketCellM), 0, kGridCells - 1);
        const int maxCx = std::clamp(static_cast<int>(((std::max(s.x0, s.x1) + margin) - kGridMin) / kBucketCellM), 0, kGridCells - 1);
        const int minCz = std::clamp(static_cast<int>(((std::min(s.z0, s.z1) - margin) - kGridMin) / kBucketCellM), 0, kGridCells - 1);
        const int maxCz = std::clamp(static_cast<int>(((std::max(s.z0, s.z1) + margin) - kGridMin) / kBucketCellM), 0, kGridCells - 1);
        for (int cz = minCz; cz <= maxCz; ++cz) {
            for (int cx = minCx; cx <= maxCx; ++cx) {
                buckets_[cz * kGridCells + cx].push_back(static_cast<int32_t>(i));
            }
        }
    }
}

void RoadNetwork::addSplineRoute(const std::string& name, RoadTier tier,
                                 const std::vector<std::pair<double, double>>& waypoints,
                                 const ContinentalTerrainWorld& world,
                                 double forcedStartY, bool hasForcedStart, double stepLenM) {
    if (waypoints.size() < 2) return;
    std::vector<std::array<double, 3>> sampled;
    auto sampleGround = [&](double px, double pz) {
        const double raw = world.sampleBasePlusHydrology(px, pz);
        return (px < -5850.0) ? std::max(raw, 2.4) : std::max(raw, 3.2);
    };
    for (size_t i = 0; i + 1 < waypoints.size(); ++i) {
        const double ax = waypoints[i].first, az = waypoints[i].second;
        const double bx = waypoints[i + 1].first, bz = waypoints[i + 1].second;
        const double len = std::sqrt((bx - ax) * (bx - ax) + (bz - az) * (bz - az));
        const int steps = std::max(1, static_cast<int>(len / stepLenM));
        for (int s = 0; s < steps; ++s) {
            const double t = static_cast<double>(s) / steps;
            const double px = ax + (bx - ax) * t, pz = az + (bz - az) * t;
            sampled.push_back({px, sampleGround(px, pz), pz});
        }
    }
    const auto& last = waypoints.back();
    sampled.push_back({last.first, sampleGround(last.first, last.second), last.second});
    if (hasForcedStart && !sampled.empty()) sampled[0][1] = forcedStartY;

    for (int iter = 0; iter < 6; ++iter) {
        for (size_t i = 1; i < sampled.size(); ++i) {
            const auto& prev = sampled[i - 1];
            auto& curr = sampled[i];
            const double dx = curr[0] - prev[0], dz = curr[2] - prev[2];
            const double hDist = std::max(1.0, std::sqrt(dx * dx + dz * dz));
            const double maxDy = hDist * 0.075;
            curr[1] = std::clamp(curr[1], prev[1] - maxDy, prev[1] + maxDy);
        }
    }
    emitPolySegments(name, tier, sampled, false, false);
}

void RoadNetwork::addExplicitElevRoute(const std::string& name, RoadTier tier,
                                       const std::vector<std::array<double, 3>>& waypoints,
                                       bool isBridge, bool isTunnel, double stepLenM) {
    std::vector<std::array<double, 3>> sampled;
    for (size_t i = 0; i + 1 < waypoints.size(); ++i) {
        const auto& a = waypoints[i];
        const auto& b = waypoints[i + 1];
        const double len = std::sqrt((b[0] - a[0]) * (b[0] - a[0]) + (b[2] - a[2]) * (b[2] - a[2]));
        const int steps = std::max(1, static_cast<int>(len / stepLenM));
        for (int s = 0; s <= steps; ++s) {
            if (i > 0 && s == 0) continue;
            const double t = static_cast<double>(s) / steps;
            sampled.push_back({WorldNoise::lerp(a[0], b[0], t), WorldNoise::lerp(a[1], b[1], t), WorldNoise::lerp(a[2], b[2], t)});
        }
    }
    emitPolySegments(name, tier, sampled, isBridge, isTunnel);
}

void RoadNetwork::emitPolySegments(const std::string& name, RoadTier tier,
                                   const std::vector<std::array<double, 3>>& pts,
                                   bool isBridge, bool isTunnel) {
    const auto& spec = roadTierSpec(tier);
    for (size_t i = 0; i + 1 < pts.size(); ++i) {
        const double x0 = pts[i][0], y0 = pts[i][1], z0 = pts[i][2];
        const double x1 = pts[i + 1][0], y1 = pts[i + 1][1], z1 = pts[i + 1][2];
        const double dx = x1 - x0, dz = z1 - z0;
        const double len = std::sqrt(dx * dx + dz * dz);
        if (len < 0.5) continue;
        const double gradePct = (std::abs(y1 - y0) / len) * 100.0;
        maxGradePercent = std::max(maxGradePercent, gradePct);

        const double dirX = dx / len, dirZ = dz / len;
        const float bank = (tier == RoadTier::MOTORWAY && i > 0) ? 0.03f : 0.0f;
        segments.push_back({static_cast<int32_t>(segments.size()), name, tier, x0, y0, z0, x1, y1, z1, len, dirX, dirZ, -dirZ, dirX, bank, isBridge, isTunnel});
        totalCenterlineKm += len / 1000.0;
        totalLaneKm += (len / 1000.0) * (spec.lanesPerDir * 2);
    }
}

bool RoadNetwork::sampleRoadAt(double x, double z, RoadSample& out) const {
    out.onRoadSurface = false;
    out.inCarveZone = false;
    out.distanceM = 1e18;

    const int cx = static_cast<int>((x - kGridMin) / kBucketCellM);
    const int cz = static_cast<int>((z - kGridMin) / kBucketCellM);
    if (cx < 0 || cx >= kGridCells || cz < 0 || cz >= kGridCells) return false;
    const auto& ids = buckets_[cz * kGridCells + cx];
    if (ids.empty()) return false;

    const RoadPolySegment* bestSeg = nullptr;
    double bestT = 0.0, bestDist = 1e18;
    for (int32_t segId : ids) {
        const auto& s = segments[segId];
        const auto& spec = roadTierSpec(s.tier);
        const double abx = s.x1 - s.x0, abz = s.z1 - s.z0;
        const double lenSq = abx * abx + abz * abz;
        const double t = std::clamp(((x - s.x0) * abx + (z - s.z0) * abz) / lenSq, 0.0, 1.0);
        const double px = s.x0 + abx * t, pz = s.z0 + abz * t;
        const double dist = std::sqrt((x - px) * (x - px) + (z - pz) * (z - pz));
        const double env = spec.halfWidthM + spec.shoulderM + kEmbankmentSkirtM;
        if (dist <= env && dist < bestDist) {
            bestDist = dist; bestT = t; bestSeg = &s;
        }
    }
    if (!bestSeg) return false;
    const auto& spec = roadTierSpec(bestSeg->tier);
    const double surfaceW = spec.halfWidthM + spec.shoulderM;
    out.roadDeckY = WorldNoise::lerp(bestSeg->y0, bestSeg->y1, bestT);
    out.distanceM = bestDist;
    out.halfWidthM = spec.halfWidthM;
    out.surfaceType = spec.surface;
    out.isBridge = bestSeg->isBridge;
    out.isTunnel = bestSeg->isTunnel;
    out.onRoadSurface = bestDist <= surfaceW;
    out.inCarveZone = !bestSeg->isBridge && !bestSeg->isTunnel;
    out.embankmentBlend = (bestDist <= surfaceW) ? 1.0 : (1.0 - WorldNoise::smoothstep(0.0, 1.0, std::clamp((bestDist - surfaceW) / kEmbankmentSkirtM, 0.0, 1.0)));
    return true;
}

double RoadNetwork::applyRoadbedCarving(double x, double z, double terrainY, RoadSample& scratch) const {
    if (!sampleRoadAt(x, z, scratch)) return terrainY;
    if (!scratch.inCarveZone) return terrainY;
    const double maxAllowedY = scratch.roadDeckY - 0.04;
    if (scratch.onRoadSurface) return std::min(terrainY, maxAllowedY);
    return WorldNoise::lerp(terrainY, std::min(terrainY, maxAllowedY), scratch.embankmentBlend);
}

bool RoadNetwork::buildCellRoadMesh(double cellOriginX, double cellOriginZ, double cellSizeM, RichMeshData& outMesh) const {
    std::vector<float> verts;
    std::vector<int32_t> inds;
    verts.reserve(4096);
    inds.reserve(4096);
    std::unordered_set<int32_t> emitted;

    const int minCx = std::clamp(static_cast<int>((cellOriginX - kGridMin) / kBucketCellM), 0, kGridCells - 1);
    const int maxCx = std::clamp(static_cast<int>(((cellOriginX + cellSizeM) - kGridMin) / kBucketCellM), 0, kGridCells - 1);
    const int minCz = std::clamp(static_cast<int>((cellOriginZ - kGridMin) / kBucketCellM), 0, kGridCells - 1);
    const int maxCz = std::clamp(static_cast<int>(((cellOriginZ + cellSizeM) - kGridMin) / kBucketCellM), 0, kGridCells - 1);

    for (int cz = minCz; cz <= maxCz; ++cz) {
        for (int cx = minCx; cx <= maxCx; ++cx) {
            for (int32_t segId : buckets_[cz * kGridCells + cx]) {
                if (!emitted.insert(segId).second) continue;
                const auto& s = segments[segId];
                if (s.x0 < cellOriginX || s.x0 >= cellOriginX + cellSizeM || s.z0 < cellOriginZ || s.z0 >= cellOriginZ + cellSizeM) continue;
                const auto& spec = roadTierSpec(s.tier);
                const float hw = spec.halfWidthM, sh = hw + spec.shoulderM, skirtOut = sh + 2.8f;
                const float lx0 = static_cast<float>(s.x0 - cellOriginX), ly0 = static_cast<float>(s.y0 + 0.12), lz0 = static_cast<float>(s.z0 - cellOriginZ);
                const float lx1 = static_cast<float>(s.x1 - cellOriginX), ly1 = static_cast<float>(s.y1 + 0.12), lz1 = static_cast<float>(s.z1 - cellOriginZ);
                const float rx = static_cast<float>(s.rightX), rz = static_cast<float>(s.rightZ);
                const float dx = static_cast<float>(s.dirX), dz = static_cast<float>(s.dirZ);
                const float segLen = static_cast<float>(s.lengthM);
                const bool isDirt = (s.tier == RoadTier::RURAL_DIRT);
                const float ar = isDirt ? 0.34f : 0.12f, ag = isDirt ? 0.25f : 0.125f, ab = isDirt ? 0.16f : 0.14f;

                if (!s.isBridge && !s.isTunnel) {
                    appendQuadComputedNormal(verts, inds, lx0 - rx * skirtOut, ly0 - 0.50f, lz0 - rz * skirtOut, lx0 - rx * sh, ly0 - 0.03f, lz0 - rz * sh, lx1 - rx * sh, ly1 - 0.03f, lz1 - rz * sh, lx1 - rx * skirtOut, ly1 - 0.50f, lz1 - rz * skirtOut, 0.30f, 0.28f, 0.22f);
                    appendQuadComputedNormal(verts, inds, lx0 + rx * sh, ly0 - 0.03f, lz0 + rz * sh, lx0 + rx * skirtOut, ly0 - 0.50f, lz0 + rz * skirtOut, lx1 + rx * skirtOut, ly1 - 0.50f, lz1 + rz * skirtOut, lx1 + rx * sh, ly1 - 0.03f, lz1 + rz * sh, 0.30f, 0.28f, 0.22f);
                }
                appendQuadComputedNormal(verts, inds, lx0 - rx * sh, ly0 - 0.03f, lz0 - rz * sh, lx0 + rx * sh, ly0 - 0.03f, lz0 + rz * sh, lx1 + rx * sh, ly1 - 0.03f, lz1 + rz * sh, lx1 - rx * sh, ly1 - 0.03f, lz1 - rz * sh, 0.36f, 0.35f, 0.32f);
                appendQuadComputedNormal(verts, inds, lx0 - rx * hw, ly0, lz0 - rz * hw, lx0 + rx * hw, ly0, lz0 + rz * hw, lx1 + rx * hw, ly1, lz1 + rz * hw, lx1 - rx * hw, ly1, lz1 - rz * hw, ar, ag, ab);

                if (!isDirt) {
                    const float edgeInset = hw - 0.35f, lw = 0.14f;
                    for (int side = -1; side <= 1; side += 2) {
                        const float off = side * edgeInset;
                        appendQuadComputedNormal(verts, inds, lx0 + rx * (off - lw), ly0 + 0.015f, lz0 + rz * (off - lw), lx0 + rx * (off + lw), ly0 + 0.015f, lz0 + rz * (off + lw), lx1 + rx * (off + lw), ly1 + 0.015f, lz1 + rz * (off + lw), lx1 + rx * (off - lw), ly1 + 0.015f, lz1 + rz * (off - lw), 0.88f, 0.88f, 0.86f);
                    }
                    if (s.tier == RoadTier::MOTORWAY) {
                        const float medW = 0.45f;
                        appendQuadComputedNormal(verts, inds, lx0 - rx * medW, ly0 + 0.55f, lz0 - rz * medW, lx0 + rx * medW, ly0 + 0.55f, lz0 + rz * medW, lx1 + rx * medW, ly1 + 0.55f, lz1 + rz * medW, lx1 - rx * medW, ly1 + 0.55f, lz1 - rz * medW, 0.64f, 0.65f, 0.66f);
                        appendQuadComputedNormal(verts, inds, lx0 - rx * medW, ly0 + 0.55f, lz0 - rz * medW, lx0 - rx * medW, ly0, lz0 - rz * medW, lx1 - rx * medW, ly1, lz1 - rz * medW, lx1 - rx * medW, ly1 + 0.55f, lz1 - rz * medW, 0.52f, 0.53f, 0.54f);
                        appendQuadComputedNormal(verts, inds, lx0 + rx * medW, ly0, lz0 + rz * medW, lx0 + rx * medW, ly0 + 0.55f, lz0 + rz * medW, lx1 + rx * medW, ly1 + 0.55f, lz1 + rz * medW, lx1 + rx * medW, ly1, lz1 + rz * medW, 0.52f, 0.53f, 0.54f);
                        emitDashedLine(verts, inds, lx0, ly0 + 0.016f, lz0, ly1 + 0.016f, dx, dz, rx, rz, segLen, -hw * 0.5f, 0.12f, 0.90f, 0.90f, 0.86f);
                        emitDashedLine(verts, inds, lx0, ly0 + 0.016f, lz0, ly1 + 0.016f, dx, dz, rx, rz, segLen,  hw * 0.5f, 0.12f, 0.90f, 0.90f, 0.86f);
                    } else {
                        emitDashedLine(verts, inds, lx0, ly0 + 0.016f, lz0, ly1 + 0.016f, dx, dz, rx, rz, segLen, 0.0f, 0.13f, 0.92f, 0.88f, 0.78f);
                    }
                    if (s.tier == RoadTier::CITY_STREET) {
                        for (int side = -1; side <= 1; side += 2) {
                            const float cL = (side < 0) ? -(hw + 0.38f) : hw;
                            const float cR = (side < 0) ? -hw : (hw + 0.38f);
                            appendQuadComputedNormal(verts, inds, lx0 + rx * cL, ly0 + 0.18f, lz0 + rz * cL, lx0 + rx * cR, ly0 + 0.18f, lz0 + rz * cR, lx1 + rx * cR, ly1 + 0.18f, lz1 + rz * cR, lx1 + rx * cL, ly1 + 0.18f, lz1 + rz * cL, 0.58f, 0.57f, 0.55f);
                        }
                    } else if (s.tier == RoadTier::MOTORWAY || s.tier == RoadTier::ALPINE_PASS) {
                        for (int side = -1; side <= 1; side += 2) {
                            const float gOff = side * (hw + spec.shoulderM - 0.35f);
                            appendQuadComputedNormal(verts, inds, lx0 + rx * (gOff - 0.12f), ly0 + 0.68f, lz0 + rz * (gOff - 0.12f), lx0 + rx * (gOff + 0.12f), ly0 + 0.68f, lz0 + rz * (gOff + 0.12f), lx1 + rx * (gOff + 0.12f), ly1 + 0.68f, lz1 + rz * (gOff + 0.12f), lx1 + rx * (gOff - 0.12f), ly1 + 0.68f, lz1 + rz * (gOff - 0.12f), 0.70f, 0.72f, 0.75f);
                        }
                    }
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

// =========================================================================
// RailNetwork
// =========================================================================
void RailNetwork::build(const ContinentalTerrainWorld& world) {
    segments.clear();
    levelCrossings.clear();
    buckets_.assign(kGridCells * kGridCells, {});
    totalTrackKm = 0.0;
    maxGradePercent = 0.0;

    const std::vector<std::pair<double, double>> waypoints = {
        {-5900.0, 350.0}, {-4800.0, -600.0}, {-3600.0, -2600.0}, {-2100.0, -2900.0},
        {-800.0, -1200.0}, {250.0, -250.0}, {250.0, 1980.0}, {250.0, 2380.0},
        {1200.0, 3100.0}, {1800.0, 4200.0}, {600.0, 5600.0}, {-600.0, 7000.0},
        {-2900.0, 6600.0}, {-4900.0, 4900.0}, {-5650.0, 2400.0}
    };
    std::vector<std::array<double, 3>> sampled;
    for (size_t i = 0; i + 1 < waypoints.size(); ++i) {
        const double ax = waypoints[i].first, az = waypoints[i].second;
        const double bx = waypoints[i + 1].first, bz = waypoints[i + 1].second;
        const double dist = std::sqrt((bx - ax) * (bx - ax) + (bz - az) * (bz - az));
        const int steps = std::max(1, static_cast<int>(dist / 45.0));
        for (int s = 0; s < steps; ++s) {
            const double t = static_cast<double>(s) / steps;
            const double px = ax + (bx - ax) * t, pz = az + (bz - az) * t;
            sampled.push_back({px, std::max(3.0, world.sampleTerrainBeforeRail(px, pz)), pz});
        }
    }
    sampled.push_back({waypoints.back().first, std::max(3.0, world.sampleTerrainBeforeRail(waypoints.back().first, waypoints.back().second)), waypoints.back().second});

    for (int pass = 0; pass < 10; ++pass) {
        for (size_t i = 1; i < sampled.size(); ++i) {
            const double hDist = std::max(1.0, dist2D(sampled[i][0], sampled[i][2], sampled[i - 1][0], sampled[i - 1][2]));
            const double maxDy = hDist * kMaxGradeSlope;
            sampled[i][1] = std::clamp(sampled[i][1], sampled[i - 1][1] - maxDy, sampled[i - 1][1] + maxDy);
        }
        for (int i = static_cast<int>(sampled.size()) - 2; i >= 0; --i) {
            const double hDist = std::max(1.0, dist2D(sampled[i][0], sampled[i][2], sampled[i + 1][0], sampled[i + 1][2]));
            const double maxDy = hDist * kMaxGradeSlope;
            sampled[i][1] = std::clamp(sampled[i][1], sampled[i + 1][1] - maxDy, sampled[i + 1][1] + maxDy);
        }
    }

    for (size_t i = 0; i + 1 < sampled.size(); ++i) {
        const double x0 = sampled[i][0], y0 = sampled[i][1], z0 = sampled[i][2];
        const double x1 = sampled[i + 1][0], y1 = sampled[i + 1][1], z1 = sampled[i + 1][2];
        const double dx = x1 - x0, dz = z1 - z0;
        const double len = std::sqrt(dx * dx + dz * dz);
        if (len < 0.5) continue;
        maxGradePercent = std::max(maxGradePercent, (std::abs(y1 - y0) / len) * 100.0);
        const bool isRiverSpan = (x0 >= 180.0 && x0 <= 320.0 && z0 >= 2040.0 && z0 <= 2310.0);
        segments.push_back({static_cast<int32_t>(segments.size()), x0, y0, z0, x1, y1, z1, len, dx / len, dz / len, -dz / len, dx / len, isRiverSpan});
        totalTrackKm += len / 1000.0;
    }

    RoadSample rs;
    for (size_t i = 0; i < segments.size(); i += 2) {
        const auto& s = segments[i];
        if (!s.isBridge && world.roadNetwork.sampleRoadAt(s.x0, s.z0, rs) && rs.onRoadSurface) {
            bool nearExisting = false;
            for (const auto& lc : levelCrossings) {
                if ((lc.x - s.x0) * (lc.x - s.x0) + (lc.z - s.z0) * (lc.z - s.z0) < 45.0 * 45.0) { nearExisting = true; break; }
            }
            if (!nearExisting) levelCrossings.push_back({s.x0, s.y0, s.z0, 14.0});
        }
    }

    for (size_t i = 0; i < segments.size(); ++i) {
        const auto& s = segments[i];
        const double margin = kBallastHalfWidthM + 8.0;
        const int minCx = std::clamp(static_cast<int>(((std::min(s.x0, s.x1) - margin) - kGridMin) / kBucketCellM), 0, kGridCells - 1);
        const int maxCx = std::clamp(static_cast<int>(((std::max(s.x0, s.x1) + margin) - kGridMin) / kBucketCellM), 0, kGridCells - 1);
        const int minCz = std::clamp(static_cast<int>(((std::min(s.z0, s.z1) - margin) - kGridMin) / kBucketCellM), 0, kGridCells - 1);
        const int maxCz = std::clamp(static_cast<int>(((std::max(s.z0, s.z1) + margin) - kGridMin) / kBucketCellM), 0, kGridCells - 1);
        for (int cz = minCz; cz <= maxCz; ++cz) {
            for (int cx = minCx; cx <= maxCx; ++cx) buckets_[cz * kGridCells + cx].push_back(static_cast<int32_t>(i));
        }
    }
}

bool RailNetwork::sampleRailAt(double x, double z, RailSample& out) const {
    out.onRailCorridor = false;
    out.distanceM = 1e18;
    const int cx = static_cast<int>((x - kGridMin) / kBucketCellM);
    const int cz = static_cast<int>((z - kGridMin) / kBucketCellM);
    if (cx < 0 || cx >= kGridCells || cz < 0 || cz >= kGridCells) return false;
    const auto& ids = buckets_[cz * kGridCells + cx];
    if (ids.empty()) return false;

    const RailSegment* bestSeg = nullptr;
    double bestT = 0.0, bestDist = 1e18;
    for (int32_t segId : ids) {
        const auto& s = segments[segId];
        const double abx = s.x1 - s.x0, abz = s.z1 - s.z0;
        const double lenSq = abx * abx + abz * abz;
        const double t = std::clamp(((x - s.x0) * abx + (z - s.z0) * abz) / lenSq, 0.0, 1.0);
        const double px = s.x0 + abx * t, pz = s.z0 + abz * t;
        const double d = std::sqrt((x - px) * (x - px) + (z - pz) * (z - pz));
        if (d <= kBallastHalfWidthM + 6.0 && d < bestDist) {
            bestDist = d; bestT = t; bestSeg = &s;
        }
    }
    if (!bestSeg) return false;
    const double baseY = WorldNoise::lerp(bestSeg->y0, bestSeg->y1, bestT);
    out.ballastBaseY = baseY;
    out.railheadY = baseY + kBallastHeightM + kRailCrownOffsetM;
    out.distanceM = bestDist;
    out.isBridge = bestSeg->isBridge;
    out.onRailCorridor = bestDist <= kBallastHalfWidthM;
    out.blendWeight = (bestDist <= kBallastHalfWidthM) ? 1.0 : (1.0 - WorldNoise::smoothstep(kBallastHalfWidthM, kBallastHalfWidthM + 6.0, bestDist));
    return true;
}

double RailNetwork::applyRailbedGrounding(double x, double z, double terrainY, RailSample& scratch) const {
    if (!sampleRailAt(x, z, scratch) || scratch.isBridge) return terrainY;
    return WorldNoise::lerp(terrainY, scratch.ballastBaseY, scratch.blendWeight);
}

bool RailNetwork::buildCellRailMesh(double cellOriginX, double cellOriginZ, double cellSizeM,
                                    const ContinentalTerrainWorld& world, RichMeshData& outMesh) const {
    std::vector<float> verts;
    std::vector<int32_t> inds;
    std::unordered_set<int32_t> emitted;
    const int minCx = std::clamp(static_cast<int>((cellOriginX - kGridMin) / kBucketCellM), 0, kGridCells - 1);
    const int maxCx = std::clamp(static_cast<int>(((cellOriginX + cellSizeM) - kGridMin) / kBucketCellM), 0, kGridCells - 1);
    const int minCz = std::clamp(static_cast<int>((cellOriginZ - kGridMin) / kBucketCellM), 0, kGridCells - 1);
    const int maxCz = std::clamp(static_cast<int>(((cellOriginZ + cellSizeM) - kGridMin) / kBucketCellM), 0, kGridCells - 1);
    const float halfGauge = static_cast<float>(kGaugeM * 0.5);

    for (int cz = minCz; cz <= maxCz; ++cz) {
        for (int cx = minCx; cx <= maxCx; ++cx) {
            for (int32_t segId : buckets_[cz * kGridCells + cx]) {
                if (!emitted.insert(segId).second) continue;
                const auto& s = segments[segId];
                if (s.x0 < cellOriginX || s.x0 >= cellOriginX + cellSizeM || s.z0 < cellOriginZ || s.z0 >= cellOriginZ + cellSizeM) continue;
                const float lx0 = static_cast<float>(s.x0 - cellOriginX), ly0 = static_cast<float>(s.y0 + kBallastHeightM), lz0 = static_cast<float>(s.z0 - cellOriginZ);
                const float lx1 = static_cast<float>(s.x1 - cellOriginX), ly1 = static_cast<float>(s.y1 + kBallastHeightM), lz1 = static_cast<float>(s.z1 - cellOriginZ);
                const float rx = static_cast<float>(s.rightX), rz = static_cast<float>(s.rightZ);
                const float bw = 1.95f, bhw = static_cast<float>(kBallastHalfWidthM);

                appendQuadFixedNormal(verts, inds, lx0 - rx * bw, ly0, lz0 - rz * bw, lx0 + rx * bw, ly0, lz0 + rz * bw, lx1 + rx * bw, ly1, lz1 + rz * bw, lx1 - rx * bw, ly1, lz1 - rz * bw, 0,1,0, 0.38f,0.36f,0.34f);
                appendQuadComputedNormal(verts, inds, lx0 - rx * bhw, static_cast<float>(s.y0) - 0.35f, lz0 - rz * bhw, lx0 - rx * bw, ly0, lz0 - rz * bw, lx1 - rx * bw, ly1, lz1 - rz * bw, lx1 - rx * bhw, static_cast<float>(s.y1) - 0.35f, lz1 - rz * bhw, 0.32f,0.30f,0.28f);
                appendQuadComputedNormal(verts, inds, lx0 + rx * bw, ly0, lz0 + rz * bw, lx0 + rx * bhw, static_cast<float>(s.y0) - 0.35f, lz0 + rz * bhw, lx1 + rx * bhw, static_cast<float>(s.y1) - 0.35f, lz1 + rz * bhw, lx1 + rx * bw, ly1, lz1 + rz * bw, 0.32f,0.30f,0.28f);

                if (s.isBridge) {
                    const float groundY = static_cast<float>(world.sampleTerrainHeight(s.x0, s.z0));
                    const float pierBot = groundY - 2.5f, hwP = 1.2f;
                    appendBoxColumn(verts, inds, lx0, pierBot, lz0, hwP * 2.0f, static_cast<float>(s.y0) - pierBot, hwP * 2.0f, 0.48f,0.47f,0.45f);
                }

                const float ry0 = ly0 + static_cast<float>(kRailCrownOffsetM), ry1 = ly1 + static_cast<float>(kRailCrownOffsetM), railW = 0.08f;
                for (int side = -1; side <= 1; side += 2) {
                    const float off = side * halfGauge;
                    appendQuadFixedNormal(verts, inds, lx0 + rx * (off - railW), ry0, lz0 + rz * (off - railW), lx0 + rx * (off + railW), ry0, lz0 + rz * (off + railW), lx1 + rx * (off + railW), ry1, lz1 + rz * (off + railW), lx1 + rx * (off - railW), ry1, lz1 + rz * (off - railW), 0,1,0, 0.74f,0.76f,0.80f);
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

// =========================================================================
// Hubs & Farmland
// =========================================================================
namespace HubAirport {
bool isInsideRunwayPad(double x, double z) {
    return x >= kRunwayMinX && x <= kRunwayMaxX && std::abs(z - kRunwayCenterZ) <= kRunwayHalfWidthM;
}
bool isInsideApronOrTaxiway(double x, double z) {
    if (x >= kRunwayMinX && x <= kRunwayMaxX && std::abs(z - (kRunwayCenterZ + 120.0)) <= 12.0) return true;
    return x >= kApronMinX && x <= kApronMaxX && z >= kApronMinZ && z <= kApronMaxZ;
}
double applyFlatGrading(double x, double z, double terrainY) {
    if (isInsideRunwayPad(x, z) || isInsideApronOrTaxiway(x, z)) return kElevationY;
    double dx = 0.0, dz = 0.0;
    if (x < kRunwayMinX - 80.0) dx = (kRunwayMinX - 80.0) - x;
    else if (x > kRunwayMaxX + 80.0) dx = x - (kRunwayMaxX + 80.0);
    if (z < kRunwayCenterZ - 140.0) dz = (kRunwayCenterZ - 140.0) - z;
    else if (z > -3120.0) dz = z - (-3120.0);
    const double dist = std::sqrt(dx * dx + dz * dz);
    if (dist > 220.0) return terrainY;
    return WorldNoise::lerp(terrainY, kElevationY, 1.0 - WorldNoise::smoothstep(0.0, 220.0, dist));
}
bool buildAirportCellMesh(double cellOriginX, double cellOriginZ, double cellSizeM, RichMeshData& outMesh) {
    if (cellOriginX + cellSizeM < kRunwayMinX - 50.0 || cellOriginX > kRunwayMaxX + 50.0) return false;
    if (cellOriginZ + cellSizeM < kRunwayCenterZ - 80.0 || cellOriginZ > kApronMaxZ + 50.0) return false;
    std::vector<float> verts;
    std::vector<int32_t> inds;
    const double rx0 = std::max(kRunwayMinX, cellOriginX), rx1 = std::min(kRunwayMaxX, cellOriginX + cellSizeM);
    if (rx1 > rx0 && (kRunwayCenterZ - kRunwayHalfWidthM) < cellOriginZ + cellSizeM && (kRunwayCenterZ + kRunwayHalfWidthM) > cellOriginZ) {
        const float x0 = static_cast<float>(rx0 - cellOriginX), x1 = static_cast<float>(rx1 - cellOriginX);
        const float z0 = static_cast<float>(kRunwayCenterZ - kRunwayHalfWidthM - cellOriginZ), z1 = static_cast<float>(kRunwayCenterZ + kRunwayHalfWidthM - cellOriginZ);
        const float y = static_cast<float>(kElevationY + 0.02);
        appendQuadFixedNormal(verts, inds, x0,y,z0, x0,y,z1, x1,y,z1, x1,y,z0, 0,1,0, 0.14f,0.15f,0.17f);
        double mx = rx0 + 15.0;
        while (mx + 25.0 < rx1) {
            appendQuadFixedNormal(verts, inds, static_cast<float>(mx - cellOriginX), y + 0.015f, static_cast<float>(kRunwayCenterZ - 0.6 - cellOriginZ),
                                  static_cast<float>(mx - cellOriginX), y + 0.015f, static_cast<float>(kRunwayCenterZ + 0.6 - cellOriginZ),
                                  static_cast<float>(mx + 25.0 - cellOriginX), y + 0.015f, static_cast<float>(kRunwayCenterZ + 0.6 - cellOriginZ),
                                  static_cast<float>(mx + 25.0 - cellOriginX), y + 0.015f, static_cast<float>(kRunwayCenterZ - 0.6 - cellOriginZ), 0,1,0, 0.94f,0.94f,0.94f);
            mx += 55.0;
        }
    }
    const double ax0 = std::max(kApronMinX, cellOriginX), ax1 = std::min(kApronMaxX, cellOriginX + cellSizeM);
    const double az0 = std::max(kApronMinZ, cellOriginZ), az1 = std::min(kApronMaxZ, cellOriginZ + cellSizeM);
    if (ax1 > ax0 && az1 > az0) {
        const float y = static_cast<float>(kElevationY + 0.02);
        appendQuadFixedNormal(verts, inds, static_cast<float>(ax0 - cellOriginX), y, static_cast<float>(az0 - cellOriginZ),
                              static_cast<float>(ax0 - cellOriginX), y, static_cast<float>(az1 - cellOriginZ),
                              static_cast<float>(ax1 - cellOriginX), y, static_cast<float>(az1 - cellOriginZ),
                              static_cast<float>(ax1 - cellOriginX), y, static_cast<float>(az0 - cellOriginZ), 0,1,0, 0.42f,0.43f,0.44f);
    }
    if (inds.empty()) return false;
    outMesh.vertexCount = static_cast<int32_t>(verts.size() / 10);
    outMesh.indexCount = static_cast<int32_t>(inds.size());
    outMesh.vertices10 = std::move(verts);
    outMesh.indices = std::move(inds);
    return true;
}
} // namespace HubAirport

namespace HubSeaport {
bool isInsideQuay(double x, double z) {
    return x >= kQuayMinX && x <= kQuayMaxX && z >= kQuayMinZ && z <= kQuayMaxZ;
}
double sampleRampYOrNaN(double x, double z) {
    if (x >= kRampMinX && x <= kQuayMinX && z >= -60.0 && z <= 40.0) {
        const double t = std::clamp((x - kRampMinX) / (kQuayMinX - kRampMinX), 0.0, 1.0);
        return WorldNoise::lerp(1.2, kQuayY, t);
    }
    return std::numeric_limits<double>::quiet_NaN();
}
double applyQuayGrading(double x, double z, double terrainY) {
    return isInsideQuay(x, z) ? kQuayY : terrainY;
}
bool buildSeaportCellMesh(double cellOriginX, double cellOriginZ, double cellSizeM, RichMeshData& outMesh) {
    if (cellOriginX + cellSizeM < kRampMinX - 20.0 || cellOriginX > kQuayMaxX + 20.0) return false;
    if (cellOriginZ + cellSizeM < kQuayMinZ - 20.0 || cellOriginZ > kQuayMaxZ + 20.0) return false;
    std::vector<float> verts;
    std::vector<int32_t> inds;
    const double qx0 = std::max(kQuayMinX, cellOriginX), qx1 = std::min(kQuayMaxX, cellOriginX + cellSizeM);
    const double qz0 = std::max(kQuayMinZ, cellOriginZ), qz1 = std::min(kQuayMaxZ, cellOriginZ + cellSizeM);
    if (qx1 > qx0 && qz1 > qz0) {
        const float x0 = static_cast<float>(qx0 - cellOriginX), x1 = static_cast<float>(qx1 - cellOriginX);
        const float z0 = static_cast<float>(qz0 - cellOriginZ), z1 = static_cast<float>(qz1 - cellOriginZ);
        const float y = static_cast<float>(kQuayY + 0.03);
        appendQuadFixedNormal(verts, inds, x0,y,z0, x0,y,z1, x1,y,z1, x1,y,z0, 0,1,0, 0.44f,0.45f,0.46f);
        if (kQuayMinX >= cellOriginX && kQuayMinX <= cellOriginX + cellSizeM) {
            const float wx = static_cast<float>(kQuayMinX - cellOriginX);
            appendQuadFixedNormal(verts, inds, wx,-18.0f,z1, wx,-18.0f,z0, wx,y,z0, wx,y,z1, -1,0,0, 0.30f,0.31f,0.32f);
            appendQuadFixedNormal(verts, inds, wx,y+0.01f,z0, wx,y+0.01f,z1, wx+2.0f,y+0.01f,z1, wx+2.0f,y+0.01f,z0, 0,1,0, 0.88f,0.72f,0.14f);
        }
    }
    const double rx0 = std::max(kRampMinX, cellOriginX), rx1 = std::min(kQuayMinX, cellOriginX + cellSizeM);
    const double rz0 = std::max(-60.0, cellOriginZ), rz1 = std::min(40.0, cellOriginZ + cellSizeM);
    if (rx1 > rx0 && rz1 > rz0) {
        const float y0 = static_cast<float>(WorldNoise::lerp(1.2, kQuayY, (rx0 - kRampMinX) / (kQuayMinX - kRampMinX))) + 0.03f;
        const float y1 = static_cast<float>(WorldNoise::lerp(1.2, kQuayY, (rx1 - kRampMinX) / (kQuayMinX - kRampMinX))) + 0.03f;
        appendQuadFixedNormal(verts, inds, static_cast<float>(rx0 - cellOriginX),y0,static_cast<float>(rz0 - cellOriginZ),
                              static_cast<float>(rx0 - cellOriginX),y0,static_cast<float>(rz1 - cellOriginZ),
                              static_cast<float>(rx1 - cellOriginX),y1,static_cast<float>(rz1 - cellOriginZ),
                              static_cast<float>(rx1 - cellOriginX),y1,static_cast<float>(rz0 - cellOriginZ), 0,1,0, 0.24f,0.27f,0.31f);
    }
    if (inds.empty()) return false;
    outMesh.vertexCount = static_cast<int32_t>(verts.size() / 10);
    outMesh.indexCount = static_cast<int32_t>(inds.size());
    outMesh.vertices10 = std::move(verts);
    outMesh.indices = std::move(inds);
    return true;
}
} // namespace HubSeaport

namespace FarmlandGenerator {
CropColor sampleCropParcel(double x, double z) {
    const double cellSize = 260.0;
    const int gx = static_cast<int>(std::floor(x / cellSize));
    const int gz = static_cast<int>(std::floor(z / cellSize));
    double bestDist = 1e18;
    int32_t bestId = 0;
    for (int dz = -1; dz <= 1; ++dz) {
        for (int dx = -1; dx <= 1; ++dx) {
            const int cx = gx + dx, cz = gz + dz;
            const double jx = (cx + 0.25 + 0.5 * WorldNoise::hash2(cx * 17, cz * 31)) * cellSize;
            const double jz = (cz + 0.25 + 0.5 * WorldNoise::hash2(cx * 53, cz * 19)) * cellSize;
            const double distSq = (x - jx) * (x - jx) + (z - jz) * (z - jz);
            if (distSq < bestDist) {
                bestDist = distSq;
                bestId = std::abs((cx * 73856093) ^ (cz * 19349663));
            }
        }
    }
    switch (bestId % 4) {
        case 0: return {0.28f, 0.20f, 0.13f, FarmlandCropType::PLOWED_SOIL};
        case 1: return {0.68f, 0.56f, 0.24f, FarmlandCropType::GOLDEN_WHEAT};
        case 2: return {0.24f, 0.44f, 0.18f, FarmlandCropType::GREEN_BARLEY};
        default: return {0.20f, 0.38f, 0.16f, FarmlandCropType::MEADOW_PASTURE};
    }
}
} // namespace FarmlandGenerator

// =========================================================================
// WorldPartitionManager
// =========================================================================
WorldPartitionManager::WorldPartitionManager(int fullCap, int hlodCap)
    : maxFullCells(fullCap), maxHlodCells(hlodCap) {}

void WorldPartitionManager::configure(int fullCap, int hlodCap) {
    maxFullCells = fullCap; maxHlodCells = hlodCap;
    enforceMemoryBudgets();
}

void WorldPartitionManager::updateStreaming(double worldX, double worldZ, int64_t frameStamp, int maxUploadsPerFrame) {
    centerCx_ = std::clamp(static_cast<int>(std::floor((worldX + kWorldHalfExtentM) / kCellSizeM)), 0, kGridDim - 1);
    centerCz_ = std::clamp(static_cast<int>(std::floor((worldZ + kWorldHalfExtentM) / kCellSizeM)), 0, kGridDim - 1);

    int uploads = 0;
    for (int dz = -1; dz <= 1; ++dz) {
        for (int dx = -1; dx <= 1; ++dx) {
            const int cx = std::clamp(centerCx_ + dx, 0, kGridDim - 1);
            const int cz = std::clamp(centerCz_ + dz, 0, kGridDim - 1);
            auto& rec = cells_[cz * kGridDim + cx];
            if (rec.state != CellState::FULL) {
                rec.state = CellState::FULL;
                uploads++;
            }
            rec.lastUsedFrame = frameStamp;
        }
    }
    for (int dz = -3; dz <= 3; ++dz) {
        for (int dx = -3; dx <= 3; ++dx) {
            if (std::abs(dx) <= 1 && std::abs(dz) <= 1) continue;
            if (uploads >= maxUploadsPerFrame) break;
            const int cx = centerCx_ + dx, cz = centerCz_ + dz;
            if (cx < 0 || cx >= kGridDim || cz < 0 || cz >= kGridDim) continue;
            auto& rec = cells_[cz * kGridDim + cx];
            if (rec.state == CellState::UNLOADED) {
                rec.state = CellState::HLOD;
                uploads++;
            }
            rec.lastUsedFrame = frameStamp;
        }
    }
    enforceMemoryBudgets();
}

void WorldPartitionManager::teleportAndBarrier(double worldX, double worldZ, int64_t frameStamp) {
    centerCx_ = std::clamp(static_cast<int>(std::floor((worldX + kWorldHalfExtentM) / kCellSizeM)), 0, kGridDim - 1);
    centerCz_ = std::clamp(static_cast<int>(std::floor((worldZ + kWorldHalfExtentM) / kCellSizeM)), 0, kGridDim - 1);
    for (int dz = -1; dz <= 1; ++dz) {
        for (int dx = -1; dx <= 1; ++dx) {
            const int cx = std::clamp(centerCx_ + dx, 0, kGridDim - 1);
            const int cz = std::clamp(centerCz_ + dz, 0, kGridDim - 1);
            cells_[cz * kGridDim + cx] = {CellState::FULL, frameStamp};
        }
    }
    enforceMemoryBudgets();
}

bool WorldPartitionManager::isImmediateNeighborhoodReady() const {
    for (int dz = -1; dz <= 1; ++dz) {
        for (int dx = -1; dx <= 1; ++dx) {
            const int cx = std::clamp(centerCx_ + dx, 0, kGridDim - 1);
            const int cz = std::clamp(centerCz_ + dz, 0, kGridDim - 1);
            if (cells_[cz * kGridDim + cx].state != CellState::FULL) return false;
        }
    }
    return true;
}

void WorldPartitionManager::enforceMemoryBudgets() {
    activeFullCount = 0;
    activeHlodCount = 0;
    for (const auto& c : cells_) {
        if (c.state == CellState::FULL) activeFullCount++;
        else if (c.state == CellState::HLOD) activeHlodCount++;
    }
    while (activeFullCount > maxFullCells) {
        int oldestIdx = -1; int64_t oldestFrame = std::numeric_limits<int64_t>::max();
        for (int i = 0; i < kGridDim * kGridDim; ++i) {
            const int cx = i % kGridDim, cz = i / kGridDim;
            if (std::abs(cx - centerCx_) <= 1 && std::abs(cz - centerCz_) <= 1) continue;
            if (cells_[i].state == CellState::FULL && cells_[i].lastUsedFrame < oldestFrame) {
                oldestFrame = cells_[i].lastUsedFrame; oldestIdx = i;
            }
        }
        if (oldestIdx < 0) break;
        cells_[oldestIdx].state = CellState::HLOD;
        activeFullCount--; activeHlodCount++;
    }
    while (activeHlodCount > maxHlodCells) {
        int oldestIdx = -1; int64_t oldestFrame = std::numeric_limits<int64_t>::max();
        for (int i = 0; i < kGridDim * kGridDim; ++i) {
            if (cells_[i].state == CellState::HLOD && cells_[i].lastUsedFrame < oldestFrame) {
                oldestFrame = cells_[i].lastUsedFrame; oldestIdx = i;
            }
        }
        if (oldestIdx < 0) break;
        cells_[oldestIdx].state = CellState::UNLOADED;
        activeHlodCount--;
    }
}

// =========================================================================
// ContinentalTerrainWorld
// =========================================================================
ContinentalTerrainWorld::ContinentalTerrainWorld() {
    roadNetwork.build(*this);
    railNetwork.build(*this);
}

double ContinentalTerrainWorld::sampleBaseRelief(double x, double z) const {
    const double macroHills = (WorldNoise::fbm(x * 0.00028 + 11.3, z * 0.00028 - 4.7, 4) - 0.45) * 75.0;
    const double rolling = (WorldNoise::fbm(x * 0.0014, z * 0.0014, 3) - 0.5) * 18.0;
    double h = 16.0 + macroHills + rolling;

    const double metroDist = std::sqrt(x * x + z * z);
    if (metroDist < 1450.0) {
        h = WorldNoise::lerp(h, 14.0, 1.0 - WorldNoise::smoothstep(750.0, 1450.0, metroDist));
    }

    const double alpineMaskX = WorldNoise::smoothstep(2200.0, 4800.0, x);
    const double alpineMaskZ = WorldNoise::smoothstep(2600.0, 5400.0, z);
    const double alpineRegion = std::max(alpineMaskX * 0.65, alpineMaskX * alpineMaskZ);
    if (alpineRegion > 0.001) {
        const double ridged = WorldNoise::ridgedFbm(x * 0.00055 + 3.1, z * 0.00055 + 7.9, 5);
        const double cliffNoise = WorldNoise::ridgedFbm(x * 0.0019, z * 0.0019, 3) * 180.0;
        h += alpineRegion * (420.0 + ridged * 1380.0 + cliffNoise);
    }

    h += peakGauss(x, z, 6800.0, 7800.0, 1450.0, 2800.0 - std::max(h, 500.0));
    h += peakGauss(x, z, 8400.0, 5400.0, 1300.0, 2720.0 - std::max(h, 500.0));
    h += peakGauss(x, z, 5400.0, 8800.0, 1200.0, 2660.0 - std::max(h, 500.0));

    const double dMont = dist2D(x, z, 6800.0, 7800.0);
    if (dMont < 1600.0) {
        const double ridgeDetail = WorldNoise::ridgedFbm(x * 0.0024, z * 0.0024, 3) * 65.0;
        h = std::max(h, 2765.0 + ridgeDetail - (dMont * dMont) / (1600.0 * 1600.0) * 1450.0);
    }
    const double dMatt = dist2D(x, z, 8400.0, 5400.0);
    if (dMatt < 1400.0) {
        const double ridgeDetail = WorldNoise::ridgedFbm(x * 0.0026 + 5.0, z * 0.0026, 3) * 55.0;
        h = std::max(h, 2690.0 + ridgeDetail - (dMatt * dMatt) / (1400.0 * 1400.0) * 1380.0);
    }

    const double wMouthD = dist2D(x, z, 4600.0, 6200.0);
    if (wMouthD < 260.0) h = WorldNoise::lerp(h, 420.0, 1.0 - WorldNoise::smoothstep(35.0, 260.0, wMouthD));
    const double eMouthD = dist2D(x, z, 5800.0, 6200.0);
    if (eMouthD < 260.0) h = WorldNoise::lerp(h, 468.0, 1.0 - WorldNoise::smoothstep(35.0, 260.0, eMouthD));
    const double tunnelMidD = dist2D(x, z, 5200.0, 6200.0);
    if (tunnelMidD < 520.0) h = std::max(h, 444.0 + (1.0 - WorldNoise::smoothstep(180.0, 520.0, tunnelMidD)) * 620.0);

    const double coastX = hydrology.coastlineXAtZ(z);
    if (x < coastX) h = 1.5;
    else if (x < coastX + 500.0) h = WorldNoise::lerp(1.5, std::max(h, 2.0), WorldNoise::smoothstep(coastX, coastX + 500.0, x));

    h = HubAirport::applyFlatGrading(x, z, h);
    h = HubSeaport::applyQuayGrading(x, z, h);
    return std::clamp(h, -250.0, 2800.0);
}

double ContinentalTerrainWorld::sampleBasePlusHydrology(double x, double z) const {
    HydroSample hs;
    return hydrology.applyTerrainCarving(x, z, sampleBaseRelief(x, z), hs);
}

double ContinentalTerrainWorld::sampleTerrainBeforeRail(double x, double z) const {
    RoadSample rs;
    return roadNetwork.applyRoadbedCarving(x, z, sampleBasePlusHydrology(x, z), rs);
}

double ContinentalTerrainWorld::sampleTerrainHeight(double x, double z) const {
    RailSample railS;
    HydroSample hydroS;
    double h = railNetwork.applyRailbedGrounding(x, z, sampleTerrainBeforeRail(x, z), railS);
    if (hydrology.sampleInlandHydrology(x, z, hydroS) && !hydroS.hasInlandWater && hydroS.bankBlendWeight > 0.5) {
        h = std::max(h, hydroS.minBankY);
    }
    return std::clamp(h, -250.0, 2800.0);
}

void ContinentalTerrainWorld::sampleTerrainNormal(double x, double z, float* outNormal3) const {
    const double eps = 2.0;
    const double hL = sampleTerrainHeight(x - eps, z);
    const double hR = sampleTerrainHeight(x + eps, z);
    const double hD = sampleTerrainHeight(x, z - eps);
    const double hU = sampleTerrainHeight(x, z + eps);
    const float nx = static_cast<float>(hL - hR), ny = static_cast<float>(2.0 * eps), nz = static_cast<float>(hD - hU);
    const float len = std::max(1e-5f, std::sqrt(nx * nx + ny * ny + nz * nz));
    outNormal3[0] = nx / len; outNormal3[1] = ny / len; outNormal3[2] = nz / len;
}

bool ContinentalTerrainWorld::sampleGroundSurface(double x, double z, double refY, int32_t layerMask, GroundHit& outHit) const {
    outHit.reset();
    const double terrainY = sampleTerrainHeight(x, z);
    const double effectiveRefY = std::isnan(refY) ? std::max(terrainY + 2.0, 100.0) : refY;

    if ((layerMask & GroundLayerMask::TUNNEL) != 0) {
        const double td = tunnelBridgeManager.sampleTunnelDeckOrNaN(x, z, effectiveRefY);
        if (!std::isnan(td)) {
            outHit.hit = true; outHit.hitY = td; outHit.surfaceType = SurfaceType::CONCRETE;
            outHit.frictionMu = surfaceTypeFriction(SurfaceType::CONCRETE); outHit.inTunnel = true;
            return true;
        }
    }
    if ((layerMask & GroundLayerMask::BRIDGE) != 0) {
        const double bd = tunnelBridgeManager.sampleBridgeDeckOrNaN(x, z, effectiveRefY);
        if (!std::isnan(bd)) {
            outHit.hit = true; outHit.hitY = bd; outHit.surfaceType = SurfaceType::ASPHALT_DRY;
            outHit.frictionMu = surfaceTypeFriction(SurfaceType::ASPHALT_DRY); outHit.onBridge = true;
            return true;
        }
    }
    if ((layerMask & GroundLayerMask::HUB) != 0) {
        if (HubAirport::isInsideRunwayPad(x, z) || HubAirport::isInsideApronOrTaxiway(x, z)) {
            const auto st = HubAirport::isInsideRunwayPad(x, z) ? SurfaceType::ASPHALT_DRY : SurfaceType::CONCRETE;
            outHit.hit = true; outHit.hitY = HubAirport::kElevationY; outHit.surfaceType = st;
            outHit.frictionMu = surfaceTypeFriction(st); outHit.onRunwayOrQuay = true;
            return true;
        }
        const double rampY = HubSeaport::sampleRampYOrNaN(x, z);
        if (!std::isnan(rampY)) {
            outHit.hit = true; outHit.hitY = rampY; outHit.surfaceType = SurfaceType::STEEL_DECK;
            outHit.frictionMu = surfaceTypeFriction(SurfaceType::STEEL_DECK); outHit.onRunwayOrQuay = true;
            return true;
        }
        if (HubSeaport::isInsideQuay(x, z)) {
            outHit.hit = true; outHit.hitY = HubSeaport::kQuayY; outHit.surfaceType = SurfaceType::CONCRETE;
            outHit.frictionMu = surfaceTypeFriction(SurfaceType::CONCRETE); outHit.onRunwayOrQuay = true;
            return true;
        }
    }
    if ((layerMask & GroundLayerMask::ROAD) != 0) {
        RoadSample rs;
        if (roadNetwork.sampleRoadAt(x, z, rs) && !rs.isBridge && !rs.isTunnel && rs.onRoadSurface) {
            outHit.hit = true; outHit.hitY = rs.roadDeckY; outHit.surfaceType = rs.surfaceType;
            outHit.frictionMu = surfaceTypeFriction(rs.surfaceType);
            return true;
        }
    }
    if ((layerMask & GroundLayerMask::RAIL) != 0) {
        RailSample rails;
        if (railNetwork.sampleRailAt(x, z, rails) && rails.onRailCorridor) {
            outHit.hit = true; outHit.hitY = rails.ballastBaseY + RailNetwork::kBallastHeightM;
            outHit.surfaceType = SurfaceType::GRAVEL; outHit.frictionMu = surfaceTypeFriction(SurfaceType::GRAVEL);
            return true;
        }
    }

    double waterY = -1e18;
    HydroSample hs;
    if (hydrology.sampleInlandHydrology(x, z, hs) && hs.hasInlandWater) waterY = hs.waterY;
    else if (x <= hydrology.coastlineXAtZ(z) + 25.0 && terrainY < HydrologySystem::kSeaLevelY) waterY = HydrologySystem::kSeaLevelY;

    const float depth = (waterY > terrainY) ? static_cast<float>(waterY - terrainY) : 0.0f;
    outHit.waterDepthM = depth;
    if ((layerMask & GroundLayerMask::WATER) != 0 && depth > 0.05f && effectiveRefY >= waterY - 0.5) {
        outHit.hit = true; outHit.hitY = waterY; outHit.surfaceType = SurfaceType::WATER;
        outHit.frictionMu = surfaceTypeFriction(SurfaceType::WATER);
        return true;
    }
    if ((layerMask & GroundLayerMask::TERRAIN) != 0) {
        float norm[3];
        sampleTerrainNormal(x, z, norm);
        SurfaceType st = SurfaceType::GRASS;
        if (depth > 0.05f || terrainY < -0.5) st = SurfaceType::SEABED;
        else if (terrainY >= 1850.0 && norm[1] >= 0.45f) st = SurfaceType::SNOW;
        else if (norm[1] < 0.65f) st = SurfaceType::ROCK;
        else if (terrainY < 4.5 && x < -5500.0) st = SurfaceType::GRAVEL;
        else if (FarmlandGenerator::sampleCropParcel(x, z).type == FarmlandCropType::PLOWED_SOIL) st = SurfaceType::SOIL;

        outHit.hit = true; outHit.hitY = terrainY;
        outHit.normalX = norm[0]; outHit.normalY = norm[1]; outHit.normalZ = norm[2];
        outHit.surfaceType = st; outHit.frictionMu = surfaceTypeFriction(st);
        return true;
    }
    return false;
}

void ContinentalTerrainWorld::buildQuantizedTerrainCellMesh(double cellOriginX, double cellOriginZ,
                                                            double cellSizeM, double stepM,
                                                            TerrainCellPackage& outPkg) const {
    const int cols = static_cast<int>(cellSizeM / stepM);
    const int vCount = (cols + 1) * (cols + 1);
    std::vector<double> rawHeights(vCount);
    double minH = 1e18, maxH = -1e18;
    for (int iz = 0; iz <= cols; ++iz) {
        const double wz = cellOriginZ + iz * stepM;
        for (int ix = 0; ix <= cols; ++ix) {
            const double wx = cellOriginX + ix * stepM;
            const double h = sampleTerrainHeight(wx, wz);
            rawHeights[iz * (cols + 1) + ix] = h;
            minH = std::min(minH, h); maxH = std::max(maxH, h);
        }
    }
    const double span = std::max(1.0, maxH - minH);
    outPkg.minHeight = minH;
    outPkg.heightSpan = span;
    outPkg.quantizedHeights.resize(vCount);
    for (int i = 0; i < vCount; ++i) {
        const double norm = std::clamp((rawHeights[i] - minH) / span, 0.0, 1.0);
        outPkg.quantizedHeights[i] = static_cast<int16_t>((norm * 65535.0) - 32768.0);
    }

    std::vector<float> verts(vCount * 10);
    float normTmp[3];
    for (int iz = 0; iz <= cols; ++iz) {
        const double wz = cellOriginZ + iz * stepM;
        for (int ix = 0; ix <= cols; ++ix) {
            const double wx = cellOriginX + ix * stepM;
            const int idx = iz * (cols + 1) + ix;
            sampleTerrainNormal(wx, wz, normTmp);
            const auto crop = FarmlandGenerator::sampleCropParcel(wx, wz);
            const int base = idx * 10;
            verts[base + 0] = static_cast<float>(wx - cellOriginX);
            verts[base + 1] = static_cast<float>(rawHeights[idx]);
            verts[base + 2] = static_cast<float>(wz - cellOriginZ);
            verts[base + 3] = normTmp[0]; verts[base + 4] = normTmp[1]; verts[base + 5] = normTmp[2];
            verts[base + 6] = crop.r; verts[base + 7] = crop.g; verts[base + 8] = crop.b; verts[base + 9] = 1.0f;
        }
    }

    std::vector<int32_t> indices;
    indices.reserve(cols * cols * 6);
    for (int iz = 0; iz < cols; ++iz) {
        const double cz = cellOriginZ + (iz + 0.5) * stepM;
        for (int ix = 0; ix < cols; ++ix) {
            const double cx = cellOriginX + (ix + 0.5) * stepM;
            if (tunnelBridgeManager.shouldCutTerrainAt(cx, cz, stepM * 0.5)) continue;
            const int i00 = iz * (cols + 1) + ix;
            const int i10 = i00 + 1, i01 = i00 + (cols + 1), i11 = i01 + 1;
            indices.push_back(i00); indices.push_back(i01); indices.push_back(i11);
            indices.push_back(i00); indices.push_back(i11); indices.push_back(i10);
        }
    }
    outPkg.mesh.vertexCount = vCount;
    outPkg.mesh.indexCount = static_cast<int32_t>(indices.size());
    outPkg.mesh.vertices10 = std::move(verts);
    outPkg.mesh.indices = std::move(indices);
}

void ContinentalTerrainWorld::buildFarContinentalTerrainMesh(RichMeshData& outMesh) const {
    const double stepM = 400.0;
    const int cols = 50;
    const int vCount = (cols + 1) * (cols + 1);
    std::vector<float> verts(vCount * 10);
    float normTmp[3];
    for (int iz = 0; iz <= cols; ++iz) {
        const double wz = -10000.0 + iz * stepM;
        for (int ix = 0; ix <= cols; ++ix) {
            const double wx = -10000.0 + ix * stepM;
            const double h = sampleTerrainHeight(wx, wz);
            sampleTerrainNormal(wx, wz, normTmp);
            const auto crop = FarmlandGenerator::sampleCropParcel(wx, wz);
            const int base = (iz * (cols + 1) + ix) * 10;
            verts[base + 0] = static_cast<float>(wx);
            verts[base + 1] = static_cast<float>(h);
            verts[base + 2] = static_cast<float>(wz);
            verts[base + 3] = normTmp[0]; verts[base + 4] = normTmp[1]; verts[base + 5] = normTmp[2];
            verts[base + 6] = crop.r; verts[base + 7] = crop.g; verts[base + 8] = crop.b; verts[base + 9] = 1.0f;
        }
    }
    std::vector<int32_t> indices;
    indices.reserve(cols * cols * 6);
    for (int iz = 0; iz < cols; ++iz) {
        for (int ix = 0; ix < cols; ++ix) {
            const int i00 = iz * (cols + 1) + ix;
            const int i10 = i00 + 1, i01 = i00 + (cols + 1), i11 = i01 + 1;
            indices.push_back(i00); indices.push_back(i01); indices.push_back(i11);
            indices.push_back(i00); indices.push_back(i11); indices.push_back(i10);
        }
    }
    outMesh.vertexCount = vCount;
    outMesh.indexCount = static_cast<int32_t>(indices.size());
    outMesh.vertices10 = std::move(verts);
    outMesh.indices = std::move(indices);
}

bool ContinentalTerrainWorld::isClearForPropPlacement(double wx, double wz, double halfX, double halfZ) const {
    const double pad = 3.5;
    const double cx[5] = {wx, wx - halfX - pad, wx + halfX + pad, wx - halfX - pad, wx + halfX + pad};
    const double cz[5] = {wz, wz - halfZ - pad, wz - halfZ - pad, wz + halfZ + pad, wz + halfZ + pad};
    RoadSample rs;
    RailSample rails;
    GroundHit gh;
    for (int i = 0; i < 5; ++i) {
        const double px = cx[i], pz = cz[i];
        if (roadNetwork.sampleRoadAt(px, pz, rs)) {
            if (rs.onRoadSurface || rs.inCarveZone || rs.distanceM < 20.0) return false;
        }
        if (railNetwork.sampleRailAt(px, pz, rails)) {
            if (rails.onRailCorridor || rails.distanceM < 10.0) return false;
        }
        if (HubAirport::isInsideRunwayPad(px, pz) || HubAirport::isInsideApronOrTaxiway(px, pz)) return false;
        if (!sampleGroundSurface(px, pz, std::numeric_limits<double>::quiet_NaN(), GroundLayerMask::ALL_WITH_WATER, gh)) return false;
        if (gh.waterDepthM > 0.01f || gh.onBridge || gh.inTunnel) return false;
    }
    return true;
}

void ContinentalTerrainWorld::populateGroundedWorldProps(std::vector<MeshletCluster>& outProps) const {
    outProps.clear();
    outProps.reserve(1024);
    GroundHit gh;
    auto addProp = [&](double wx, double wz, float sx, float sy, float sz,
                       float r, float g, float b, float boundR, PropMeshKind kind) {
        sampleGroundSurface(wx, wz, std::numeric_limits<double>::quiet_NaN(), GroundLayerMask::ALL_SOLID, gh);
        const double embeddedBaseY = FarmlandGenerator::computeEmbeddedFoundationY(gh.hitY, 0.25);
        MeshletCluster c;
        c.boundRadiusM = boundR;
        c.isDoubleSidedOrFoliage = true;
        c.meshKind = kind;
        c.colorR = r; c.colorG = g; c.colorB = b; c.colorA = 1.0f;
        c.transform.position.set(wx, embeddedBaseY + sy * 0.5, wz);
        c.transform.scaleX = sx; c.transform.scaleY = sy; c.transform.scaleZ = sz;
        outProps.push_back(c);
    };

    for (int ix = -4; ix <= 3; ++ix) {
        for (int iz = -4; iz <= 3; ++iz) {
            const double bx = ix * 210.0 + 105.0, bz = iz * 210.0 + 105.0;
            const double ox[2] = {-42.0, 42.0}, oz[2] = {-42.0, 42.0};
            for (int q = 0; q < 2; ++q) {
                const double wx = bx + ox[q], wz = bz + oz[q];
                const float sx = 20.0f + (std::abs(ix * 5 + iz * 11) % 3) * 4.0f;
                const float sz = 20.0f + (std::abs(ix * 7 + iz * 3) % 3) * 4.0f;
                const float h = 18.0f + (std::abs(ix * 7 + iz * 13 + static_cast<int>(ox[q])) % 6) * 8.5f;
                if (isClearForPropPlacement(wx, wz, sx * 0.5, sz * 0.5)) {
                    const float shade = 0.46f + (std::abs(ix + iz) % 4) * 0.06f;
                    addProp(wx, wz, sx, h, sz, shade, shade + 0.03f, shade + 0.08f, h, PropMeshKind::TOWER);
                }
            }
        }
    }

    for (int i = 0; i < 12; ++i) {
        const double wx = -6140.0 + (i % 3) * 32.0, wz = -420.0 + (i / 3) * 140.0;
        if ((wz < -85.0 || wz > 65.0) && isClearForPropPlacement(wx, wz, 7.0, 16.0)) {
            const bool isBlue = (i % 2 == 0);
            addProp(wx, wz, 14.0f, 11.0f, 32.0f, isBlue ? 0.16f : 0.78f, isBlue ? 0.36f : 0.26f, isBlue ? 0.62f : 0.16f, 20.0f, PropMeshKind::BOX);
        }
    }

    if (isClearForPropPlacement(-2400.0, -3130.0, 24.0, 14.0)) addProp(-2400.0, -3130.0, 48.0f, 18.0f, 28.0f, 0.72f, 0.76f, 0.80f, 32.0f, PropMeshKind::BARN);
    if (isClearForPropPlacement(-2220.0, -3140.0, 6.0, 6.0))   addProp(-2220.0, -3140.0, 12.0f, 36.0f, 12.0f, 0.88f, 0.88f, 0.90f, 24.0f, PropMeshKind::TOWER);

    for (int i = 0; i < 90; ++i) {
        const double angle = i * 2.39996, r = 1350.0 + i * 68.0;
        const double wx = std::cos(angle) * r, wz = std::sin(angle) * r;
        if (sampleGroundSurface(wx, wz, std::numeric_limits<double>::quiet_NaN(), GroundLayerMask::TERRAIN, gh)) {
            if (gh.waterDepthM <= 0.01f && gh.hitY < 1600.0 && gh.normalY > 0.85f && isClearForPropPlacement(wx, wz, 12.0, 12.0)) {
                const auto crop = FarmlandGenerator::sampleCropParcel(wx, wz);
                addProp(wx, wz, 12.0f, 8.5f, 18.0f, crop.r * 0.75f + 0.30f, 0.22f, 0.16f, 14.0f, PropMeshKind::BARN);
                for (int p = 1; p <= 4; ++p) {
                    const double fx = wx + p * 8.0, fz = wz + 14.0;
                    if (isClearForPropPlacement(fx, fz, 0.5, 0.5)) {
                        addProp(fx, fz, 0.45f, 1.4f, 0.45f, 0.42f, 0.28f, 0.16f, 1.5f, PropMeshKind::BOX);
                    }
                }
            }
        }
    }

    for (int i = 0; i < 320; ++i) {
        const double angle = i * 2.39996 + 0.8, r = 1080.0 + i * 26.0;
        const double wx = std::cos(angle) * r, wz = std::sin(angle) * r;
        if (sampleGroundSurface(wx, wz, std::numeric_limits<double>::quiet_NaN(), GroundLayerMask::ALL_WITH_WATER, gh)) {
            if (gh.waterDepthM <= 0.01f && !gh.onRunwayOrQuay && gh.hitY >= 2.5 && gh.hitY <= 1850.0 && gh.normalY > 0.72f && isClearForPropPlacement(wx, wz, 2.5, 2.5)) {
                const float h = 9.0f + (i % 5) * 2.2f, spread = 4.2f + (i % 3) * 0.7f;
                addProp(wx, wz, spread, h, spread, 0.10f, 0.28f + (i % 3) * 0.05f, 0.09f, h, PropMeshKind::CONIFER);
            }
        }
    }
}

} // namespace gwts
