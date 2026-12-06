#include "gwts_world.hpp"
#include "gwts_road_solver.hpp"
#include <algorithm>
#include <cmath>
#include <cstring>
#include <fstream>
#include <queue>
#include <unordered_set>
#include <zlib.h>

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

bool isSegmentOwnedByCell(double x0, double z0, double x1, double z1,
                          double cellOriginX, double cellOriginZ, double cellSizeM) {
    const double mx = (x0 + x1) * 0.5;
    const double mz = (z0 + z1) * 0.5;
    return isInsideCell(mx, mz, cellOriginX, cellOriginZ, cellSizeM);
}

inline std::pair<double, double> catmullRom2D(const std::pair<double, double>& p0,
                                               const std::pair<double, double>& p1,
                                               const std::pair<double, double>& p2,
                                               const std::pair<double, double>& p3,
                                               double t) {
    const double t2 = t * t;
    const double t3 = t2 * t;
    const double x = 0.5 * ((2.0 * p1.first) +
                            (-p0.first + p2.first) * t +
                            (2.0 * p0.first - 5.0 * p1.first + 4.0 * p2.first - p3.first) * t2 +
                            (-p0.first + 3.0 * p1.first - 3.0 * p2.first + p3.first) * t3);
    const double z = 0.5 * ((2.0 * p1.second) +
                            (-p0.second + p2.second) * t +
                            (2.0 * p0.second - 5.0 * p1.second + 4.0 * p2.second - p3.second) * t2 +
                            (-p0.second + 3.0 * p1.second - 3.0 * p2.second + p3.second) * t3);
    return {x, z};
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
// EuropeDemAsset (Copernicus GLO-30-scale 20x20km compressed heightmap)
// =========================================================================
void EuropeDemAsset::clear() {
    width_ = 0;
    height_ = 0;
    heightsM_.clear();
}

bool EuropeDemAsset::loadFromMemory(const uint8_t* data, size_t len) {
    constexpr size_t kHeaderBytes = 32;
    if (!data || len <= kHeaderBytes) return false;
    if (std::memcmp(data, "GWTD", 4) != 0) return false;

    uint16_t w = 0, h = 0;
    float minX = 0.0f, maxX = 0.0f, minZ = 0.0f, maxZ = 0.0f, minE = 0.0f, maxE = 0.0f;
    std::memcpy(&w, data + 4, 2);
    std::memcpy(&h, data + 6, 2);
    std::memcpy(&minX, data + 8, 4);
    std::memcpy(&maxX, data + 12, 4);
    std::memcpy(&minZ, data + 16, 4);
    std::memcpy(&maxZ, data + 20, 4);
    std::memcpy(&minE, data + 24, 4);
    std::memcpy(&maxE, data + 28, 4);

    if (w < 4 || h < 4 || w > 4096 || h > 4096) return false;
    if (maxX <= minX || maxZ <= minZ || maxE <= minE) return false;

    const size_t count = static_cast<size_t>(w) * static_cast<size_t>(h);
    uLongf rawBytes = static_cast<uLongf>(count * sizeof(uint16_t));
    std::vector<uint8_t> raw(rawBytes);
    const int zres = uncompress(raw.data(), &rawBytes, data + kHeaderBytes, static_cast<uLong>(len - kHeaderBytes));
    if (zres != Z_OK || rawBytes != count * sizeof(uint16_t)) return false;

    width_ = static_cast<int>(w);
    height_ = static_cast<int>(h);
    minX_ = static_cast<double>(minX);
    maxX_ = static_cast<double>(maxX);
    minZ_ = static_cast<double>(minZ);
    maxZ_ = static_cast<double>(maxZ);
    minElevM_ = minE;
    maxElevM_ = maxE;
    heightsM_.resize(count);

    const double elevSpan = static_cast<double>(maxE - minE);
    uint16_t prevQ = 0;
    for (size_t i = 0; i < count; ++i) {
        const uint16_t delta = static_cast<uint16_t>(raw[i * 2]) |
                               (static_cast<uint16_t>(raw[i * 2 + 1]) << 8);
        const uint16_t q = static_cast<uint16_t>((prevQ + delta) & 0xFFFFu);
        prevQ = q;
        heightsM_[i] = static_cast<float>(minE + (static_cast<double>(q) / 65535.0) * elevSpan);
    }
    return true;
}

bool EuropeDemAsset::loadFromFile(const char* path) {
    if (!path) return false;
    std::ifstream ifs(path, std::ios::binary | std::ios::ate);
    if (!ifs.is_open()) return false;
    const std::streamsize sz = ifs.tellg();
    if (sz <= 32) return false;
    ifs.seekg(0, std::ios::beg);
    std::vector<uint8_t> buf(static_cast<size_t>(sz));
    if (!ifs.read(reinterpret_cast<char*>(buf.data()), sz)) return false;
    return loadFromMemory(buf.data(), buf.size());
}

float EuropeDemAsset::atClamped(int ix, int iz) const {
    const int cx = std::clamp(ix, 0, width_ - 1);
    const int cz = std::clamp(iz, 0, height_ - 1);
    return heightsM_[static_cast<size_t>(cz) * static_cast<size_t>(width_) + static_cast<size_t>(cx)];
}

double EuropeDemAsset::sampleBicubic(double x, double z) const {
    if (!isLoaded()) return 0.0;
    const double u = std::clamp((x - minX_) / (maxX_ - minX_), 0.0, 1.0) * static_cast<double>(width_ - 1);
    const double v = std::clamp((z - minZ_) / (maxZ_ - minZ_), 0.0, 1.0) * static_cast<double>(height_ - 1);
    const int ix = static_cast<int>(std::floor(u));
    const int iz = static_cast<int>(std::floor(v));
    const double tx = u - static_cast<double>(ix);
    const double tz = v - static_cast<double>(iz);

    auto cubic = [](double p0, double p1, double p2, double p3, double t) -> double {
        const double t2 = t * t;
        const double t3 = t2 * t;
        return 0.5 * ((2.0 * p1) +
                      (-p0 + p2) * t +
                      (2.0 * p0 - 5.0 * p1 + 4.0 * p2 - p3) * t2 +
                      (-p0 + 3.0 * p1 - 3.0 * p2 + p3) * t3);
    };

    double rowVals[4];
    for (int j = -1; j <= 2; ++j) {
        rowVals[j + 1] = cubic(
            static_cast<double>(atClamped(ix - 1, iz + j)),
            static_cast<double>(atClamped(ix + 0, iz + j)),
            static_cast<double>(atClamped(ix + 1, iz + j)),
            static_cast<double>(atClamped(ix + 2, iz + j)),
            tx
        );
    }
    const double h = cubic(rowVals[0], rowVals[1], rowVals[2], rowVals[3], tz);
    return std::clamp(h, static_cast<double>(minElevM_), static_cast<double>(maxElevM_));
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
    // Cut ONLY the tight bore portal aperture where concrete portals & wingwalls seal cleanly
    const bool nearStart = along >= -(6.0 + quadHalfSizeM) && along <= (16.0 + quadHalfSizeM);
    const bool nearEnd = along >= (lengthM - 16.0 - quadHalfSizeM) && along <= (lengthM + 6.0 + quadHalfSizeM);
    return (nearStart || nearEnd) && lateral <= (halfWidthM + quadHalfSizeM * 0.65);
}

double TunnelVolume::applyPortalAndMassifProfile(double x, double z, double terrainY) const {
    const double rx = x - startX, rz = z - startZ;
    const double along = rx * dirX + rz * dirZ;
    const double lateral = std::abs(rx * rightX + rz * rightZ);

    double h = terrainY;
    // 1. Towering Alpine massif continuously above the bored tunnel interior (no sunken center)
    if (along >= 18.0 && along <= lengthM - 18.0 && lateral < 520.0) {
        const double spanFrac = std::clamp(along / lengthM, 0.0, 1.0);
        const double archCurve = std::sin(spanFrac * kPi);
        const double latMask = 1.0 - WorldNoise::smoothstep(140.0, 520.0, lateral);
        const double deckY = startY + (endY - startY) * spanFrac;
        const double massifTop = deckY + archHeightM + 26.0 + archCurve * 640.0;
        h = std::max(h, WorldNoise::lerp(deckY + archHeightM + 18.0, massifTop, latMask));
    }

    // 2. Oriented narrow approach trenches outside West/East portals (zero circular craters!)
    const double approachSpanM = 175.0;
    if (lateral <= halfWidthM + 28.0) {
        if (along >= -approachSpanM && along < 22.0) {
            const double distOut = std::max(0.0, -along);
            const double alongFade = 1.0 - WorldNoise::smoothstep(24.0, approachSpanM, distOut);
            const double batter = WorldNoise::smoothstep(halfWidthM + 1.5, halfWidthM + 26.0, lateral);
            const double cutY = WorldNoise::lerp(startY - 0.15, h, batter);
            h = WorldNoise::lerp(h, cutY, alongFade);
        } else if (along > lengthM - 22.0 && along <= lengthM + approachSpanM) {
            const double distOut = std::max(0.0, along - lengthM);
            const double alongFade = 1.0 - WorldNoise::smoothstep(24.0, approachSpanM, distOut);
            const double batter = WorldNoise::smoothstep(halfWidthM + 1.5, halfWidthM + 26.0, lateral);
            const double cutY = WorldNoise::lerp(endY - 0.15, h, batter);
            h = WorldNoise::lerp(h, cutY, alongFade);
        }
    }
    return h;
}

void BridgeSpan::finalize() {
    const double dx = endX - startX, dz = endZ - startZ;
    lengthM = std::sqrt(dx * dx + dz * dz);
    dirX = dx / lengthM; dirZ = dz / lengthM;
    rightX = -dirZ; rightZ = dirX;
}

bool BridgeSpan::sampleDeckY(double x, double z, double& outY) const {
    const double rx = x - startX, rz = z - startZ;
    const double along = rx * dirX + rz * dirZ;
    if (along < -1.0 || along > lengthM + 1.0) return false;
    const double lateral = std::abs(rx * rightX + rz * rightZ);
    if (lateral > halfWidthM) return false;
    const double t = std::clamp(along / lengthM, 0.0, 1.0);
    outY = startY + (endY - startY) * t;
    return true;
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
    t.halfWidthM = 13.5; t.archHeightM = 9.4;
    t.finalize();
    tunnels.push_back(t);

    auto addBridge = [&](const char* id, double sx, double sy, double sz, double ex, double ey, double ez,
                         double hw, double spacing, bool cableStayed) {
        BridgeSpan b{id, sx, sy, sz, ex, ey, ez, hw, spacing, cableStayed};
        b.finalize();
        bridges.push_back(b);
    };
    addBridge("metro_river_viaduct", 0.0, 48.0, 1980.0, 0.0, 48.0, 2260.0, 14.0, 70.0, true);
    addBridge("e50_metro_overpass", -100.0, 21.8, 0.0, 300.0, 21.8, 0.0, 14.0, 80.0, false);
    addBridge("coastal_estuary_causeway", -5960.0, 26.0, 1380.0, -5960.0, 26.0, 1620.0, 11.2, 80.0, false);
    addBridge("e50_east_river_bridge", 1200.0, 70.0, 2240.0, 1200.0, 70.0, 2520.0, 14.0, 70.0, true);
    addBridge("orbital_west_estuary_bridge", -5600.0, 28.0, 1360.0, -5600.0, 28.0, 1680.0, 14.0, 100.0, false);
    addBridge("orbital_east_river_bridge", 2350.0, 112.0, 2680.0, 2350.0, 112.0, 3020.0, 14.0, 68.0, false);
}

bool TunnelAndBridgeManager::shouldCutTerrainAt(double x, double z, double quadHalfSizeM) const {
    for (const auto& t : tunnels) if (t.shouldCutTerrainMouth(x, z, quadHalfSizeM)) return true;
    return false;
}

bool TunnelAndBridgeManager::sampleTunnelDeck(double x, double z, double refY, double& outY) const {
    float dummyNorm[3];
    return sampleTunnelDeckInfo(x, z, refY, outY, dummyNorm);
}

bool TunnelAndBridgeManager::sampleBridgeDeck(double x, double z, double refY, double& outY) const {
    float dummyNorm[3];
    return sampleBridgeDeckInfo(x, z, refY, outY, dummyNorm);
}

bool TunnelAndBridgeManager::sampleTunnelDeckInfo(double x, double z, double refY, double& outY, float outNorm[3]) const {
    for (const auto& t : tunnels) {
        const double rx = x - t.startX, rz = z - t.startZ;
        const double along = rx * t.dirX + rz * t.dirZ;
        if (along < -2.0 || along > t.lengthM + 2.0) continue;
        const double lateral = std::abs(rx * (-t.dirZ) + rz * t.dirX);
        if (lateral > t.halfWidthM + 1.5) continue;
        const double frac = std::clamp(along / t.lengthM, 0.0, 1.0);
        const double deckY = t.startY + (t.endY - t.startY) * frac;
        if (refY <= deckY + t.archHeightM + 4.0) {
            outY = deckY;
            const double slope = (t.endY - t.startY) / std::max(1.0, t.lengthM);
            const double nx = -t.dirX * slope;
            const double ny = 1.0;
            const double nz = -t.dirZ * slope;
            const double len = std::max(1e-5, std::sqrt(nx * nx + ny * ny + nz * nz));
            outNorm[0] = static_cast<float>(nx / len);
            outNorm[1] = static_cast<float>(ny / len);
            outNorm[2] = static_cast<float>(nz / len);
            return true;
        }
    }
    return false;
}

bool TunnelAndBridgeManager::sampleBridgeDeckInfo(double x, double z, double refY, double& outY, float outNorm[3],
                                                  double* outAbsLat, double* outHalfWidthM,
                                                  double* outRightX, double* outRightZ,
                                                  double* outSignedLat) const {
    for (const auto& b : bridges) {
        double deckY = 0.0;
        if (b.sampleDeckY(x, z, deckY) && refY >= deckY - 4.0) {
            outY = deckY;
            const double slope = (b.endY - b.startY) / std::max(1.0, b.lengthM);
            const double nx = -b.dirX * slope;
            const double ny = 1.0;
            const double nz = -b.dirZ * slope;
            const double len = std::max(1e-5, std::sqrt(nx * nx + ny * ny + nz * nz));
            outNorm[0] = static_cast<float>(nx / len);
            outNorm[1] = static_cast<float>(ny / len);
            outNorm[2] = static_cast<float>(nz / len);
            const double signedLat = (x - b.startX) * b.rightX + (z - b.startZ) * b.rightZ;
            if (outAbsLat) *outAbsLat = std::abs(signedLat);
            if (outHalfWidthM) *outHalfWidthM = b.halfWidthM;
            if (outRightX) *outRightX = b.rightX;
            if (outRightZ) *outRightZ = b.rightZ;
            if (outSignedLat) *outSignedLat = signedLat;
            return true;
        }
    }
    return false;
}

bool TunnelAndBridgeManager::buildStructuralMeshes(double cellOriginX, double cellOriginZ, double cellSizeM,
                                                   const ContinentalTerrainWorld& world, RichMeshData& outMesh) const {
    std::vector<float> verts;
    std::vector<int32_t> inds;
    std::vector<std::pair<double, double>> piers;

    for (const auto& b : bridges) {
        const int segs = std::max(12, static_cast<int>(b.lengthM / 18.0));
        const double dx = (b.endX - b.startX) / segs;
        const double dy = (b.endY - b.startY) / segs;
        const double dz = (b.endZ - b.startZ) / segs;
        for (int s = 0; s < segs; ++s) {
            const double wx0 = b.startX + dx * s, wz0 = b.startZ + dz * s;
            const double wx1 = wx0 + dx, wz1 = wz0 + dz;
            if (!isSegmentOwnedByCell(wx0, wz0, wx1, wz1, cellOriginX, cellOriginZ, cellSizeM)) continue;
            const float x0 = static_cast<float>(wx0 - cellOriginX), y0 = static_cast<float>(b.startY + dy * s), z0 = static_cast<float>(wz0 - cellOriginZ);
            const float x1 = static_cast<float>(wx1 - cellOriginX), y1 = static_cast<float>(b.startY + dy * (s + 1)), z1 = static_cast<float>(wz1 - cellOriginZ);
            const float rx = static_cast<float>(b.rightX), rz = static_cast<float>(b.rightZ);
            const float hw = static_cast<float>(b.halfWidthM);
            const float bw = hw * 0.72f;
            const float soffY0 = y0 - 1.35f, soffY1 = y1 - 1.35f;

            // Concrete box-girder underside soffit (RoadNetwork renders the top deck so zero Z-fighting)
            appendQuadFixedNormal(
                verts, inds,
                x0 + rx * bw, soffY0, z0 + rz * bw,
                x0 - rx * bw, soffY0, z0 - rz * bw,
                x1 - rx * bw, soffY1, z1 - rz * bw,
                x1 + rx * bw, soffY1, z1 + rz * bw,
                0.0f, -1.0f, 0.0f, 0.44f, 0.44f, 0.43f
            );
            // Sloped concrete box-girder haunch webs (+right and -right)
            appendQuadComputedNormal(
                verts, inds,
                x0 + rx * bw, soffY0, z0 + rz * bw,
                x1 + rx * bw, soffY1, z1 + rz * bw,
                x1 + rx * hw, y1 - 0.02f, z1 + rz * hw,
                x0 + rx * hw, y0 - 0.02f, z0 + rz * hw,
                0.50f, 0.50f, 0.49f
            );
            appendQuadComputedNormal(
                verts, inds,
                x0 - rx * hw, y0 - 0.02f, z0 - rz * hw,
                x1 - rx * hw, y1 - 0.02f, z1 - rz * hw,
                x1 - rx * bw, soffY1, z1 - rz * bw,
                x0 - rx * bw, soffY0, z0 - rz * bw,
                0.50f, 0.50f, 0.49f
            );

            // Solid double-sided 3D concrete Jersey parapets + galvanized top steel handrail
            for (int side = -1; side <= 1; side += 2) {
                const float fSide = static_cast<float>(side);
                const float pLatA = fSide * (hw - 0.36f), pLatB = fSide * (hw + 0.04f);
                const float pL = std::min(pLatA, pLatB), pH = std::max(pLatA, pLatB);
                // Top concrete coping
                appendQuadFixedNormal(
                    verts, inds,
                    x0 + rx * pL, y0 + 1.02f, z0 + rz * pL,
                    x0 + rx * pH, y0 + 1.02f, z0 + rz * pH,
                    x1 + rx * pH, y1 + 1.02f, z1 + rz * pH,
                    x1 + rx * pL, y1 + 1.02f, z1 + rz * pL,
                    0.0f, 1.0f, 0.0f, 0.68f, 0.69f, 0.70f
                );
                // +right wall
                appendQuadComputedNormal(
                    verts, inds,
                    x0 + rx * pH, y0 - 0.02f, z0 + rz * pH,
                    x1 + rx * pH, y1 - 0.02f, z1 + rz * pH,
                    x1 + rx * pH, y1 + 1.02f, z1 + rz * pH,
                    x0 + rx * pH, y0 + 1.02f, z0 + rz * pH,
                    0.60f, 0.61f, 0.63f
                );
                // -right wall
                appendQuadComputedNormal(
                    verts, inds,
                    x1 + rx * pL, y1 - 0.02f, z1 + rz * pL,
                    x0 + rx * pL, y0 - 0.02f, z0 + rz * pL,
                    x0 + rx * pL, y0 + 1.02f, z0 + rz * pL,
                    x1 + rx * pL, y1 + 1.02f, z1 + rz * pL,
                    0.60f, 0.61f, 0.63f
                );
                // Galvanized steel safety handrail above parapet
                const float rMid = 0.5f * (pL + pH);
                const float rL = rMid - 0.08f, rH = rMid + 0.08f;
                appendQuadFixedNormal(
                    verts, inds,
                    x0 + rx * rL, y0 + 1.24f, z0 + rz * rL,
                    x0 + rx * rH, y0 + 1.24f, z0 + rz * rH,
                    x1 + rx * rH, y1 + 1.24f, z1 + rz * rH,
                    x1 + rx * rL, y1 + 1.24f, z1 + rz * rL,
                    0.0f, 1.0f, 0.0f, 0.74f, 0.77f, 0.80f
                );
                appendQuadComputedNormal(
                    verts, inds,
                    x0 + rx * rH, y0 + 1.12f, z0 + rz * rH,
                    x1 + rx * rH, y1 + 1.12f, z1 + rz * rH,
                    x1 + rx * rH, y1 + 1.24f, z1 + rz * rH,
                    x0 + rx * rH, y0 + 1.24f, z0 + rz * rH,
                    0.70f, 0.73f, 0.76f
                );
                appendQuadComputedNormal(
                    verts, inds,
                    x1 + rx * rL, y1 + 1.12f, z1 + rz * rL,
                    x0 + rx * rL, y0 + 1.12f, z0 + rz * rL,
                    x0 + rx * rL, y0 + 1.24f, z0 + rz * rL,
                    x1 + rx * rL, y1 + 1.24f, z1 + rz * rL,
                    0.70f, 0.73f, 0.76f
                );
                appendBoxColumn(verts, inds, x0 + rx * rMid, y0 + 1.0f, z0 + rz * rMid, 0.10f, 0.24f, 0.10f, 0.66f, 0.68f, 0.72f);
            }
        }
        b.computePierPositions(piers);
        for (const auto& [px, pz] : piers) {
            if (!isInsideCell(px, pz, cellOriginX, cellOriginZ, cellSizeM)) continue;
            const double groundY = world.sampleTerrainHeight(px, pz);
            const double t = std::clamp(((px - b.startX) * b.dirX + (pz - b.startZ) * b.dirZ) / b.lengthM, 0.0, 1.0);
            const double deckY = b.startY + (b.endY - b.startY) * t;
            const double pierBottom = groundY - 2.5;
            const float lx = static_cast<float>(px - cellOriginX), lz = static_cast<float>(pz - cellOriginZ);
            appendBoxColumn(verts, inds, lx, static_cast<float>(pierBottom), lz, 3.0f, static_cast<float>(deckY - pierBottom), 3.0f, 0.56f, 0.55f, 0.52f);
            if (b.isCableStayed) {
                appendBoxColumn(verts, inds, lx, static_cast<float>(deckY), lz, 2.2f, 42.0f, 2.2f, 0.82f, 0.84f, 0.86f);
            }
        }
    }

    for (const auto& t : tunnels) {
        const int segs = std::max(24, static_cast<int>(t.lengthM / 20.0));
        const double dx = (t.endX - t.startX) / segs, dy = (t.endY - t.startY) / segs, dz = (t.endZ - t.startZ) / segs;
        const double rx = t.rightX, rz = t.rightZ;
        const int archSteps = 8;
        for (int s = 0; s < segs; ++s) {
            const double wx0 = t.startX + dx * s, wz0 = t.startZ + dz * s;
            const double wx1 = wx0 + dx, wz1 = wz0 + dz;
            if (!isSegmentOwnedByCell(wx0, wz0, wx1, wz1, cellOriginX, cellOriginZ, cellSizeM)) continue;
            const double cx0 = wx0 - cellOriginX, cy0 = t.startY + dy * s, cz0 = wz0 - cellOriginZ;
            const double cx1 = wx1 - cellOriginX, cy1 = t.startY + dy * (s + 1), cz1 = wz1 - cellOriginZ;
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
                const double midA = (a0 + a1) * 0.5;
                const float radCos = static_cast<float>(std::cos(midA));
                const float radSin = static_cast<float>(std::sin(midA));
                // True 3D inner normal oriented perpendicular to tunnel tangent
                const float inx = -radCos * static_cast<float>(rx);
                const float iny = -radSin;
                const float inz = -radCos * static_cast<float>(rz);
                // Inner concrete arch lining
                appendQuadFixedNormal(
                    verts, inds,
                    static_cast<float>(cx0 + rx * ox0), static_cast<float>(cy0 + oy0), static_cast<float>(cz0 + rz * ox0),
                    static_cast<float>(cx0 + rx * ox1), static_cast<float>(cy0 + oy1), static_cast<float>(cz0 + rz * ox1),
                    static_cast<float>(cx1 + rx * ox1), static_cast<float>(cy1 + oy1), static_cast<float>(cz1 + rz * ox1),
                    static_cast<float>(cx1 + rx * ox0), static_cast<float>(cy1 + oy0), static_cast<float>(cz1 + rz * ox0),
                    inx, iny, inz, 0.52f, 0.51f, 0.49f
                );
                // Outer waterproof concrete shell jacket (eliminates backface leaks around mouths)
                const double ex0 = std::cos(a0) * (t.halfWidthM + 1.6), ey0 = std::sin(a0) * (t.archHeightM + 1.6);
                const double ex1 = std::cos(a1) * (t.halfWidthM + 1.6), ey1 = std::sin(a1) * (t.archHeightM + 1.6);
                appendQuadFixedNormal(
                    verts, inds,
                    static_cast<float>(cx0 + rx * ex1), static_cast<float>(cy0 + ey1), static_cast<float>(cz0 + rz * ex1),
                    static_cast<float>(cx0 + rx * ex0), static_cast<float>(cy0 + ey0), static_cast<float>(cz0 + rz * ex0),
                    static_cast<float>(cx1 + rx * ex0), static_cast<float>(cy1 + ey0), static_cast<float>(cz1 + rz * ex0),
                    static_cast<float>(cx1 + rx * ex1), static_cast<float>(cy1 + ey1), static_cast<float>(cz1 + rz * ex1),
                    -inx, -iny, -inz, 0.42f, 0.43f, 0.44f
                );
            }
            // Tunnel sidewalk safety curbs on both sides of roadway
            for (int side = -1; side <= 1; side += 2) {
                const float sInner = side * static_cast<float>(t.halfWidthM - 1.2);
                const float sOuter = side * static_cast<float>(t.halfWidthM);
                appendQuadComputedNormal(
                    verts, inds,
                    static_cast<float>(cx0 + rx * sInner), static_cast<float>(cy0), static_cast<float>(cz0 + rz * sInner),
                    static_cast<float>(cx0 + rx * sInner), static_cast<float>(cy0 + 0.35), static_cast<float>(cz0 + rz * sInner),
                    static_cast<float>(cx1 + rx * sInner), static_cast<float>(cy1 + 0.35), static_cast<float>(cz1 + rz * sInner),
                    static_cast<float>(cx1 + rx * sInner), static_cast<float>(cy1), static_cast<float>(cz1 + rz * sInner),
                    0.72f, 0.72f, 0.70f
                );
                appendQuadFixedNormal(
                    verts, inds,
                    static_cast<float>(cx0 + rx * sInner), static_cast<float>(cy0 + 0.35), static_cast<float>(cz0 + rz * sInner),
                    static_cast<float>(cx0 + rx * sOuter), static_cast<float>(cy0 + 0.35), static_cast<float>(cz0 + rz * sOuter),
                    static_cast<float>(cx1 + rx * sOuter), static_cast<float>(cy1 + 0.35), static_cast<float>(cz1 + rz * sOuter),
                    static_cast<float>(cx1 + rx * sInner), static_cast<float>(cy1 + 0.35), static_cast<float>(cz1 + rz * sInner),
                    0.0f, 1.0f, 0.0f, 0.68f, 0.68f, 0.66f
                );
            }
        }

        // Complete watertight oriented 3D concrete portal headwalls, spandrel collars & solid double-sided wingwalls
        auto appendOrientedBox = [&](float cx, float bottomY, float cz,
                                     float axX, float axZ, float rtX, float rtZ,
                                     float halfAlong, float height, float halfLat,
                                     float r, float g, float b) {
            const float topY = bottomY + height;
            auto pt = [&](float aSgn, float rSgn, float y) -> std::array<float, 3> {
                return {
                    cx + axX * (aSgn * halfAlong) + rtX * (rSgn * halfLat),
                    y,
                    cz + axZ * (aSgn * halfAlong) + rtZ * (rSgn * halfLat)
                };
            };
            const auto f0 = pt( 1, -1, bottomY), f1 = pt( 1,  1, bottomY), f2 = pt( 1,  1, topY), f3 = pt( 1, -1, topY);
            const auto b0 = pt(-1,  1, bottomY), b1 = pt(-1, -1, bottomY), b2 = pt(-1, -1, topY), b3 = pt(-1,  1, topY);
            // Front (+along), Back (-along), +Right, -Right, Top (+Y)
            appendQuadFixedNormal(verts, inds, f0[0],f0[1],f0[2], f1[0],f1[1],f1[2], f2[0],f2[1],f2[2], f3[0],f3[1],f3[2],  axX, 0.0f,  axZ, r, g, b);
            appendQuadFixedNormal(verts, inds, b0[0],b0[1],b0[2], b1[0],b1[1],b1[2], b2[0],b2[1],b2[2], b3[0],b3[1],b3[2], -axX, 0.0f, -axZ, r * 0.92f, g * 0.92f, b * 0.92f);
            appendQuadFixedNormal(verts, inds, f1[0],f1[1],f1[2], b0[0],b0[1],b0[2], b3[0],b3[1],b3[2], f2[0],f2[1],f2[2],  rtX, 0.0f,  rtZ, r * 0.95f, g * 0.95f, b * 0.95f);
            appendQuadFixedNormal(verts, inds, b1[0],b1[1],b1[2], f0[0],f0[1],f0[2], f3[0],f3[1],f3[2], b2[0],b2[1],b2[2], -rtX, 0.0f, -rtZ, r * 0.95f, g * 0.95f, b * 0.95f);
            appendQuadFixedNormal(verts, inds, f3[0],f3[1],f3[2], f2[0],f2[1],f2[2], b3[0],b3[1],b3[2], b2[0],b2[1],b2[2], 0.0f, 1.0f, 0.0f, r * 1.04f, g * 1.04f, b * 1.04f);
        };

        auto emitPortalStructure = [&](double pxWorld, double pyWorld, double pzWorld, double outDirX, double outDirZ) {
            if (!isInsideCell(pxWorld, pzWorld, cellOriginX, cellOriginZ, cellSizeM)) return;
            const float px = static_cast<float>(pxWorld - cellOriginX);
            const float pz = static_cast<float>(pzWorld - cellOriginZ);
            const float axX = static_cast<float>(outDirX), axZ = static_cast<float>(outDirZ);
            const float rtX = static_cast<float>(rx), rtZ = static_cast<float>(rz);
            const float hw = static_cast<float>(t.halfWidthM);
            const float ah = static_cast<float>(t.archHeightM);
            const float baseFloor = static_cast<float>(pyWorld - 3.0);
            const float wallTop = static_cast<float>(pyWorld + ah + 8.0);
            const float halfThick = 3.2f;

            // Portal approach concrete collar apron seamlessly joining highway to bore
            appendQuadFixedNormal(
                verts, inds,
                px - rtX * (hw + 1.0f), static_cast<float>(pyWorld - 0.02), pz - rtZ * (hw + 1.0f),
                px + rtX * (hw + 1.0f), static_cast<float>(pyWorld - 0.02), pz + rtZ * (hw + 1.0f),
                px + axX * 14.0f + rtX * (hw + 1.0f), static_cast<float>(pyWorld - 0.02), pz + axZ * 14.0f + rtZ * (hw + 1.0f),
                px + axX * 14.0f - rtX * (hw + 1.0f), static_cast<float>(pyWorld - 0.02), pz + axZ * 14.0f - rtZ * (hw + 1.0f),
                0.0f, 1.0f, 0.0f, 0.34f, 0.35f, 0.36f
            );

            // Left & Right oriented heavy portal piers sealing terrain cut margins + solid 1.2m retaining wingwalls
            for (int side = -1; side <= 1; side += 2) {
                const float latCenter = side * (hw + 5.0f);
                appendOrientedBox(
                    px + rtX * latCenter, baseFloor, pz + rtZ * latCenter,
                    axX, axZ, rtX, rtZ,
                    halfThick, wallTop - baseFloor, 5.2f,
                    0.50f, 0.51f, 0.52f
                );
                // Solid double-sided retaining wingwall flaring 36 m along approach cut
                const float wSx = px + rtX * (side * (hw + 1.4f));
                const float wSz = pz + rtZ * (side * (hw + 1.4f));
                const float wEx = wSx + axX * 36.0f + rtX * (side * 6.0f);
                const float wEz = wSz + axZ * 36.0f + rtZ * (side * 6.0f);
                const float thickLat = side * 1.1f;
                const float yEndLo = static_cast<float>(pyWorld - 0.8);
                const float yEndHi = static_cast<float>(pyWorld + 4.8);
                const float yStHi = wallTop - 1.2f;
                // Inner face
                appendQuadComputedNormal(verts, inds, wSx, baseFloor, wSz, wEx, yEndLo, wEz, wEx, yEndHi, wEz, wSx, yStHi, wSz, 0.47f, 0.48f, 0.49f);
                // Outer rock-facing wall
                appendQuadComputedNormal(verts, inds, wEx + rtX * thickLat, yEndLo, wEz + rtZ * thickLat, wSx + rtX * thickLat, baseFloor, wSz + rtZ * thickLat, wSx + rtX * thickLat, yStHi, wSz + rtZ * thickLat, wEx + rtX * thickLat, yEndHi, wEz + rtZ * thickLat, 0.42f, 0.43f, 0.44f);
                // Top coping cap
                appendQuadComputedNormal(verts, inds, wSx, yStHi, wSz, wEx, yEndHi, wEz, wEx + rtX * thickLat, yEndHi, wEz + rtZ * thickLat, wSx + rtX * thickLat, yStHi, wSz + rtZ * thickLat, 0.55f, 0.56f, 0.57f);
            }
            // Oriented overhead reinforced concrete lintel / headwall spanning above portal arch
            const float lintelBottom = static_cast<float>(pyWorld + ah - 0.4);
            appendOrientedBox(
                px, lintelBottom, pz,
                axX, axZ, rtX, rtZ,
                halfThick, wallTop - lintelBottom, hw + 10.2f,
                0.53f, 0.54f, 0.55f
            );
            // Oriented bright reflective tunnel entrance sign & safety gantry beam
            appendOrientedBox(
                px + axX * (halfThick + 0.5f), static_cast<float>(pyWorld + ah + 1.2), pz + axZ * (halfThick + 0.5f),
                axX, axZ, rtX, rtZ,
                0.45f, 2.2f, 5.2f,
                0.15f, 0.52f, 0.85f
            );
        };

        emitPortalStructure(t.startX, t.startY, t.startZ, -t.dirX, -t.dirZ);
        emitPortalStructure(t.endX,   t.endY,   t.endZ,    t.dirX,  t.dirZ);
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
    junctions.clear();
    rampGores.clear();
    solverStats = {};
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
    hubNodes["StrasbourgGorge"] = {3920.0, 3920.0};
    hubNodes["ZurichPiedmont"] = {14200.0, 12800.0};
    hubNodes["LillePlains"] = {-5200.0, -14200.0};
    hubNodes["BrusselsRuhr"] = {11500.0, -12500.0};
    hubNodes["MilanSouth"] = {17500.0, 22500.0};

    auto sampleGroundY = [&](double px, double pz) -> double {
        const double raw = world.sampleBasePlusHydrology(px, pz);
        return (px < -5850.0) ? std::max(raw, 2.4) : std::max(raw, 3.2);
    };
    auto addSegmentsToBuckets = [&](size_t startIdx) {
        for (size_t i = startIdx; i < segments.size(); ++i) {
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
    };

    // 1. Primary Motorways & Arterials (E50 aligned E-W along Z=0 inside Metro, grade-separated over M1 & Rail)
    const double yWestRing  = sampleGroundY(-1350.0, 0.0);
    const double yEastRing  = sampleGroundY( 1350.0, 0.0);
    const double yRampWest  = sampleGroundY(-300.0,  0.0);
    const double yRampEast  = sampleGroundY( 430.0,  0.0);

    addSplineRoute("E50_TransEurope_West", RoadTier::MOTORWAY, {
        {-5960.0,-100.0},{-4800.0,-900.0},{-3500.0,-2200.0},{-2400.0,-3000.0},
        {-1600.0,-1500.0},{-1350.0,0.0}
    }, world, false, 0.0, true, yWestRing, 24.0);
    addSplineRoute("E50_Metro_WestGround", RoadTier::MOTORWAY, {
        {-1350.0,0.0},{-840.0,0.0},{-630.0,0.0},{-300.0,0.0}
    }, world, true, yWestRing, true, yRampWest, 22.0);
    addExplicitElevRoute("E50_Metro_WestRamp", RoadTier::MOTORWAY, {
        {-300.0, yRampWest, 0.0}, {-100.0, 21.8, 0.0}
    }, false, false, 20.0);
    addExplicitElevRoute("E50_Metro_Overpass", RoadTier::MOTORWAY, {
        {-100.0, 21.8, 0.0}, {300.0, 21.8, 0.0}
    }, true, false, 20.0);
    addExplicitElevRoute("E50_Metro_EastRamp", RoadTier::MOTORWAY, {
        {300.0, 21.8, 0.0}, {430.0, yRampEast, 0.0}
    }, false, false, 20.0);
    addSplineRoute("E50_Metro_EastGround", RoadTier::MOTORWAY, {
        {430.0,0.0},{630.0,0.0},{840.0,0.0},{1350.0,0.0}
    }, world, true, yRampEast, true, yEastRing, 22.0);
    addSplineRoute("E50_Logistics_Approach", RoadTier::MOTORWAY, {
        {1350.0,0.0},{1200.0,1200.0},{1200.0,1750.0},{1200.0,2240.0}
    }, world, true, yEastRing, true, 70.0, 22.0);
    addExplicitElevRoute("E50_EastRiverBridge", RoadTier::MOTORWAY, {{1200.0,70.0,2240.0},{1200.0,70.0,2520.0}}, true, false, 20.0);
    addSplineRoute("E50_TransEurope", RoadTier::MOTORWAY, {
        {1200.0,2520.0},{1600.0,3050.0},{2400.0,3950.0},{3300.0,4900.0},{4050.0,5850.0},{4420.0,6200.0},{4600.0,6200.0}
    }, world, true, 70.0, true, 420.0, 22.0);
    addExplicitElevRoute("E50_AlpineTunnel", RoadTier::MOTORWAY, {{4600.0,420.0,6200.0},{5800.0,468.0,6200.0}}, false, true, 22.0);
    addSplineRoute("E50_EastPass", RoadTier::ALPINE_PASS, {
        {5800.0,6200.0},{6150.0,6220.0},{6700.0,6400.0},{7700.0,7200.0},{8800.0,8400.0},
        {11200.0,10400.0},{14200.0,12800.0}
    }, world, true, 468.0, false, 0.0, 26.0);

    addSplineRoute("M1_North", RoadTier::MOTORWAY, {
        {0.0,-24000.0},{0.0,-16000.0},{0.0,-8200.0},{0.0,-4500.0},{0.0,-1350.0},{0.0,-420.0},{0.0,0.0},{0.0,420.0},{0.0,1350.0},{0.0,1980.0}
    }, world, false, 0.0, true, 48.0, 26.0);
    addExplicitElevRoute("M1_RiverViaduct", RoadTier::MOTORWAY, {{0.0,48.0,1980.0},{0.0,48.0,2260.0}}, true, false, 20.0);
    addSplineRoute("M1_South", RoadTier::MOTORWAY, {
        {0.0,2260.0},{0.0,4500.0},{0.0,8200.0},{0.0,15500.0},{4800.0,21200.0},{12000.0,23400.0},{17500.0,22500.0}
    }, world, true, 48.0, false, 0.0, 28.0);

    addSplineRoute("Coastal_South", RoadTier::ARTERIAL, {
        {-5960.0,-22000.0},{-5960.0,-14000.0},{-5960.0,-7200.0},{-5960.0,-3800.0},{-5960.0,-100.0},{-5960.0,1380.0}
    }, world, false, 0.0, true, 26.0, 26.0);
    addExplicitElevRoute("Coastal_CausewayBridge", RoadTier::ARTERIAL, {{-5960.0,26.0,1380.0},{-5960.0,26.0,1620.0}}, true, false, 20.0);
    addSplineRoute("Coastal_North", RoadTier::ARTERIAL, {
        {-5960.0,1620.0},{-5960.0,4600.0},{-5960.0,10400.0},{-5960.0,16500.0},{-5960.0,22000.0}
    }, world, true, 26.0, false, 0.0, 26.0);

    addSplineRoute("Continental_Orbital_South", RoadTier::MOTORWAY, {
        {-5600.0,1360.0},{-5600.0,-2200.0},{-4200.0,-5200.0},{-1800.0,-6600.0},
        {1400.0,-6600.0},{4200.0,-4800.0},{5600.0,-1800.0},{5600.0,1600.0},{4000.0,2200.0},{2350.0,2500.0},{2350.0,2680.0}
    }, world, true, 28.0, true, 112.0, 28.0);
    addExplicitElevRoute("Orbital_EastBridge", RoadTier::MOTORWAY, {{2350.0,112.0,2680.0},{2350.0,112.0,3020.0}}, true, false, 20.0);
    addSplineRoute("Continental_Orbital_North", RoadTier::MOTORWAY, {
        {2350.0,3020.0},{2600.0,4800.0},{1800.0,6200.0},{0.0,6800.0},
        {-2400.0,6500.0},{-4400.0,5200.0},{-5600.0,3400.0},{-5600.0,1680.0}
    }, world, true, 112.0, true, 28.0, 28.0);
    addExplicitElevRoute("Orbital_WestBridge", RoadTier::MOTORWAY, {{-5600.0,28.0,1680.0},{-5600.0,28.0,1360.0}}, true, false, 20.0);

    // Index primary motorways so we can query exact highway elevation at every Metro ring/street junction
    addSegmentsToBuckets(0);
    auto sampleSpineY = [&](double px, double pz) -> double {
        RoadSample rs;
        if (sampleRoadAt(px, pz, rs, true)) return rs.roadDeckY;
        return sampleGroundY(px, pz);
    };

    const double ringWestY  = sampleSpineY(-1350.0, 0.0);
    const double ringEastY  = sampleSpineY( 1350.0, 0.0);
    const double ringNorthY = sampleSpineY(0.0, -1350.0);
    const double ringSouthY = sampleSpineY(0.0,  1350.0);

    // Metro Orbital Ring (4 quadrants pinned seamlessly to the 4 cardinal motorway roundabouts!)
    const size_t ringStartIdx = segments.size();
    auto buildRingQuarter = [&](double a0, double a1, double yStart, double yEnd) {
        std::vector<std::pair<double, double>> qPts;
        qPts.reserve(9);
        for (int i = 0; i <= 8; ++i) {
            const double ang = a0 + (a1 - a0) * (static_cast<double>(i) / 8.0);
            qPts.emplace_back(std::cos(ang) * 1350.0, std::sin(ang) * 1350.0);
        }
        addSplineRoute("Metro_Ring", RoadTier::ARTERIAL, qPts, world, true, yStart, true, yEnd, 22.0);
    };
    buildRingQuarter(0.0,        kPi * 0.5, ringEastY,  ringSouthY);
    buildRingQuarter(kPi * 0.5,  kPi,       ringSouthY, ringWestY);
    buildRingQuarter(kPi,        kPi * 1.5, ringWestY,  ringNorthY);
    buildRingQuarter(kPi * 1.5,  kPi * 2.0, ringNorthY, ringEastY);
    addSegmentsToBuckets(ringStartIdx);

    // 2. Authoritative Road Junction Registry (Flat intersection aprons matching connected roads)
    // Metro 210m Urban Grid: ix, iz in {-4..4}
    std::array<std::array<int32_t, 9>, 9> gridJuncIdx{};
    for (auto& row : gridJuncIdx) row.fill(-1);

    for (int iz = -4; iz <= 4; ++iz) {
        for (int ix = -4; ix <= 4; ++ix) {
            const double gx = ix * 210.0;
            const double gz = iz * 210.0;
            // (0,0) is grade-separated M1 under E50 viaduct; (±210,0) & (±420,0) lie in E50 interchange ramp corridor
            if (iz == 0 && std::abs(ix) <= 2) continue;

            RoadJunction j{};
            j.id = static_cast<int32_t>(junctions.size());
            j.x = gx;
            j.z = gz;
            if (ix == 0) {
                j.name = "M1_Metro_Junc";
                j.y = sampleSpineY(gx, gz);
                j.radiusM = 17.5;
                j.primaryTier = RoadTier::MOTORWAY;
                j.kind = RoadJunctionKind::FOUR_WAY;
                j.isSignalized = true;
                j.approachAnglesRad = {0.0, kPi * 0.5, kPi, kPi * 1.5};
            } else if (iz == 0) {
                j.name = "E50_Metro_Junc";
                j.y = sampleSpineY(gx, gz);
                j.radiusM = 17.5;
                j.primaryTier = RoadTier::MOTORWAY;
                j.kind = RoadJunctionKind::FOUR_WAY;
                j.isSignalized = true;
                j.approachAnglesRad = {0.0, kPi * 0.5, kPi, kPi * 1.5};
            } else {
                j.name = "Metro_Street_Junc";
                j.y = sampleGroundY(gx, gz);
                j.radiusM = 13.5;
                j.primaryTier = RoadTier::CITY_STREET;
                const bool isTJunc = (std::abs(ix) == 2 && std::abs(iz) == 1);
                j.kind = isTJunc ? RoadJunctionKind::T_JUNCTION : RoadJunctionKind::FOUR_WAY;
                j.isSignalized = (std::abs(ix) <= 3 && std::abs(iz) <= 3);
                if (ix == -2 || ix == 2) {
                    if (iz == -1) j.approachAnglesRad = {0.0, kPi, kPi * 1.5};
                    else if (iz == 1) j.approachAnglesRad = {0.0, kPi * 0.5, kPi};
                    else j.approachAnglesRad = {0.0, kPi * 0.5, kPi, kPi * 1.5};
                } else {
                    j.approachAnglesRad = {0.0, kPi * 0.5, kPi, kPi * 1.5};
                }
            }
            gridJuncIdx[iz + 4][ix + 4] = static_cast<int32_t>(junctions.size());
            junctions.push_back(j);
        }
    }

    auto registerHubJunction = [&](const std::string& name, double x, double z, double y, double rad,
                                   RoadTier tier, RoadJunctionKind kind, bool sig, bool rbt, std::vector<double> angles) {
        RoadJunction j{};
        j.id = static_cast<int32_t>(junctions.size());
        j.name = name;
        j.x = x; j.y = y; j.z = z;
        j.radiusM = rad;
        j.primaryTier = tier;
        j.kind = kind;
        j.isSignalized = sig;
        j.isRoundabout = rbt;
        j.approachAnglesRad = std::move(angles);
        junctions.push_back(j);
    };
    registerHubJunction("Metro_Ring_East_Rbt",  1350.0,     0.0, ringEastY,  24.0, RoadTier::MOTORWAY, RoadJunctionKind::ROUNDABOUT, false, true, {0.0, kPi * 0.5, kPi, kPi * 1.5});
    registerHubJunction("Metro_Ring_West_Rbt", -1350.0,     0.0, ringWestY,  24.0, RoadTier::MOTORWAY, RoadJunctionKind::ROUNDABOUT, false, true, {0.0, kPi * 0.5, kPi, kPi * 1.5});
    registerHubJunction("Metro_Ring_South_Rbt",    0.0,  1350.0, ringSouthY, 24.0, RoadTier::MOTORWAY, RoadJunctionKind::ROUNDABOUT, false, true, {0.0, kPi * 0.5, kPi, kPi * 1.5});
    registerHubJunction("Metro_Ring_North_Rbt",    0.0, -1350.0, ringNorthY, 24.0, RoadTier::MOTORWAY, RoadJunctionKind::ROUNDABOUT, false, true, {0.0, kPi * 0.5, kPi, kPi * 1.5});
    registerHubJunction("Seaport_Hub_Rbt",     -5960.0,  -100.0, sampleSpineY(-5960.0, -100.0), 24.0, RoadTier::ARTERIAL, RoadJunctionKind::ROUNDABOUT, false, true, {0.0, kPi * 0.5, kPi * 1.5});
    registerHubJunction("Airport_Exit_Junc",   -2400.0, -3000.0, sampleSpineY(-2400.0, -3000.0), 20.0, RoadTier::ARTERIAL, RoadJunctionKind::T_JUNCTION, true, false, {0.0, kPi, kPi * 1.5});
    registerHubJunction("Logistics_Park_Junc",  1200.0,  1200.0, sampleSpineY( 1200.0,  1200.0), 22.0, RoadTier::ARTERIAL, RoadJunctionKind::T_JUNCTION, true, false, {0.0, kPi * 0.5, kPi * 1.5});
    registerHubJunction("Farmland_M1_Rbt",         0.0,  3600.0, sampleSpineY(0.0, 3600.0), 24.0, RoadTier::ARTERIAL, RoadJunctionKind::ROUNDABOUT, false, true, {0.0, kPi * 0.5, kPi, kPi * 1.5});
    registerHubJunction("Farmland_Village_Junc", -2600.0, 2900.0, sampleGroundY(-2600.0, 2900.0), 16.0, RoadTier::ARTERIAL, RoadJunctionKind::FOUR_WAY, false, false, {0.0, kPi * 0.5, kPi, kPi * 1.5});
    registerHubJunction("Orbital_EastBridge_Junc", 2350.0, 3020.0, 112.0, 20.0, RoadTier::MOTORWAY, RoadJunctionKind::T_JUNCTION, false, false, {0.0, kPi * 0.5, kPi});
    registerHubJunction("M1_Lille_Fork",             0.0, -4500.0, sampleSpineY(0.0, -4500.0), 22.0, RoadTier::MOTORWAY, RoadJunctionKind::T_JUNCTION, false, false, {0.0, kPi * 0.5, kPi * 1.5});
    registerHubJunction("Orbital_Ruhr_Fork",      5600.0, -1800.0, sampleSpineY(5600.0, -1800.0), 22.0, RoadTier::MOTORWAY, RoadJunctionKind::T_JUNCTION, false, false, {0.0, kPi * 0.5, kPi * 1.5});
    registerHubJunction("Alpine_Gateway_Junc",    4000.0,  3000.0, sampleSpineY(4000.0, 3000.0), 20.0, RoadTier::ARTERIAL, RoadJunctionKind::FOUR_WAY, false, false, {0.0, kPi * 0.5, kPi, kPi * 1.5});
    registerHubJunction("Strasbourg_Gorge_Junc",  3920.0,  3920.0, sampleGroundY(3920.0, 3920.0), 18.0, RoadTier::ALPINE_PASS, RoadJunctionKind::T_JUNCTION, false, false, {0.0, kPi * 0.5, kPi * 1.5});

    // 3. Emit Metro Street Grid Block-by-Block (solver trims cleanly to junction buffers!)
    auto emitStreetLink = [&](const std::string& rname, RoadTier tier,
                              double ax, double ay, double az,
                              double bx, double by, double bz) {
        addExplicitElevRoute(rname, tier, {{ax, ay, az}, {bx, by, bz}}, false, false, 24.0);
    };

    for (int iz = -4; iz <= 4; ++iz) {
        if (iz == 0) continue; // E50 carries Z=0 corridor
        for (int ix = -4; ix < 4; ++ix) {
            const int idxA = gridJuncIdx[iz + 4][ix + 4];
            const int idxB = gridJuncIdx[iz + 4][ix + 5];
            if (idxA >= 0 && idxB >= 0) {
                const auto& ja = junctions[idxA];
                const auto& jb = junctions[idxB];
                emitStreetLink("Metro_EW", RoadTier::CITY_STREET,
                               ja.x, ja.y, ja.z, jb.x, jb.y, jb.z);
            }
        }
    }
    for (int ix = -4; ix <= 4; ++ix) {
        if (ix == 0) continue; // M1 carries X=0 corridor
        for (int iz = -4; iz < 4; ++iz) {
            // Leave x = ±210 & x = ±420 open across E50 ramp/overpass corridor (forming clean T-junctions at z = ±210)
            if (std::abs(ix) <= 2 && (iz == -1 || iz == 0)) continue;
            const int idxA = gridJuncIdx[iz + 4][ix + 4];
            const int idxB = gridJuncIdx[iz + 5][ix + 4];
            if (idxA >= 0 && idxB >= 0) {
                const auto& ja = junctions[idxA];
                const auto& jb = junctions[idxB];
                emitStreetLink("Metro_NS", RoadTier::CITY_STREET,
                               ja.x, ja.y, ja.z, jb.x, jb.y, jb.z);
            }
        }
    }

    // 4. Grade-Separated Motorway Interchange Ramps with >= 100m Gore Separation from Metro Cross-Streets
    const double yM1North = junctions[gridJuncIdx[3][4]].y;
    const double yM1South = junctions[gridJuncIdx[5][4]].y;
    const double yE50West = sampleSpineY(-515.0, 0.0);
    const double yE50East = sampleSpineY( 530.0, 0.0);
    addSplineRoute("Interchange_NW", RoadTier::ARTERIAL, {{0.0, -210.0}, {-220.0, -165.0}, {-400.0, -75.0}, {-515.0, 0.0}}, world, true, yM1North, true, yE50West, 20.0);
    addSplineRoute("Interchange_SW", RoadTier::ARTERIAL, {{0.0,  210.0}, {-220.0,  165.0}, {-400.0,  75.0}, {-515.0, 0.0}}, world, true, yM1South, true, yE50West, 20.0);
    addSplineRoute("Interchange_NE", RoadTier::ARTERIAL, {{0.0, -210.0}, { 250.0, -165.0}, { 440.0, -75.0}, { 530.0, 0.0}}, world, true, yM1North, true, yE50East, 20.0);
    addSplineRoute("Interchange_SE", RoadTier::ARTERIAL, {{0.0,  210.0}, { 250.0,  165.0}, { 440.0,  75.0}, { 530.0, 0.0}}, world, true, yM1South, true, yE50East, 20.0);

    // 5. Regional Hub Connectors, Continental Motorways, Farmland Arterials, Rural Dirt Lanes & Alpine Switchbacks
    addSplineRoute("Airport_Connector", RoadTier::ARTERIAL, {{-2400.0,-3000.0},{-2400.0,-3300.0}}, world, true, sampleSpineY(-2400.0,-3000.0), true, HubAirport::kElevationY, 22.0);
    addSplineRoute("South_Foothill_Link", RoadTier::ARTERIAL, {{1200.0,1200.0},{2600.0,2000.0},{4000.0,3000.0}}, world, true, sampleSpineY(1200.0,1200.0), false, 0.0, 28.0);
    addSplineRoute("Strasbourg_Gorge_Spur", RoadTier::ALPINE_PASS, {{4000.0,3000.0},{3940.0,3480.0},{3920.0,3920.0}}, world, true, sampleSpineY(4000.0,3000.0), false, 0.0, 22.0);
    addSplineRoute("North_Farmland_Loop", RoadTier::ARTERIAL, {{-5600.0,3200.0},{-2600.0,2900.0},{0.0,3600.0},{1600.0,3700.0},{2350.0,3020.0}}, world, false, 0.0, true, 112.0, 28.0);

    const size_t panStartIdx = segments.size();
    addSplineRoute("M1_Lille_North", RoadTier::MOTORWAY, {
        {0.0,-4500.0},{-2100.0,-8900.0},{-5200.0,-14200.0},{-5200.0,-19500.0},{-5200.0,-22500.0}
    }, world, true, sampleSpineY(0.0,-4500.0), false, 0.0, 30.0);
    addSplineRoute("M2_Ruhr_NE", RoadTier::MOTORWAY, {
        {5600.0,-1800.0},{7900.0,-6400.0},{11500.0,-12500.0},{18500.0,-21000.0}
    }, world, true, sampleSpineY(5600.0,-1800.0), false, 0.0, 30.0);
    addSplineRoute("E50_Milan_Corridor", RoadTier::MOTORWAY, {
        {14200.0,12800.0},{15800.0,17400.0},{17500.0,22500.0},{21000.0,27500.0}
    }, world, true, sampleSpineY(14200.0,12800.0), false, 0.0, 30.0);
    addSplineRoute("Iberia_Corridor", RoadTier::MOTORWAY, {
        {0.0,15500.0},{-1300.0,15650.0},{-2600.0,15800.0},{-4300.0,16150.0},{-5960.0,16500.0}
    }, world, true, sampleSpineY(0.0,15500.0), true, sampleSpineY(-5960.0,16500.0), 30.0);
    addSplineRoute("East_Poland_Motorway", RoadTier::MOTORWAY, {
        {5600.0,-1800.0},{10800.0,-3600.0},{15400.0,-5200.0},{19500.0,-6800.0}
    }, world, true, sampleSpineY(5600.0,-1800.0), false, 0.0, 32.0);
    addSegmentsToBuckets(panStartIdx);

    const double warsawY = sampleSpineY(19500.0, -6800.0);
    const double ruhrY   = sampleSpineY(11500.0, -12500.0);
    const double milanY  = sampleSpineY(17500.0,  22500.0);
    const size_t panLinkIdx = segments.size();
    addSplineRoute("M2_Warsaw_Link", RoadTier::MOTORWAY, {
        {11500.0,-12500.0},{15500.0,-9600.0},{19500.0,-6800.0}
    }, world, true, ruhrY, true, warsawY, 32.0);
    addSplineRoute("Balkan_Corridor_E80", RoadTier::MOTORWAY, {
        {19500.0,-6800.0},{21200.0,1200.0},{22600.0,8200.0},{23500.0,14500.0}
    }, world, true, warsawY, false, 0.0, 32.0);
    addSegmentsToBuckets(panLinkIdx);
    const double istanbulY = sampleSpineY(23500.0, 14500.0);
    addSplineRoute("Milan_Istanbul_South", RoadTier::MOTORWAY, {
        {17500.0,22500.0},{20600.0,18600.0},{23500.0,14500.0}
    }, world, true, milanY, true, istanbulY, 32.0);

    addSegmentsToBuckets(panStartIdx);
    registerHubJunction("Lille_Plains_Rbt",       -5200.0,-14200.0, sampleSpineY(-5200.0,-14200.0), 24.0, RoadTier::MOTORWAY, RoadJunctionKind::ROUNDABOUT, false, true, {0.0, kPi * 0.5, kPi, kPi * 1.5});
    registerHubJunction("London_Thames_Rbt",      -5200.0,-19500.0, sampleSpineY(-5200.0,-19500.0), 24.0, RoadTier::MOTORWAY, RoadJunctionKind::ROUNDABOUT, false, true, {0.0, kPi * 0.5, kPi, kPi * 1.5});
    registerHubJunction("Brussels_Ruhr_Rbt",      11500.0,-12500.0, sampleSpineY(11500.0,-12500.0), 24.0, RoadTier::MOTORWAY, RoadJunctionKind::ROUNDABOUT, false, true, {0.0, kPi * 0.5, kPi, kPi * 1.5});
    registerHubJunction("Zurich_Piedmont_Rbt",    14200.0, 12800.0, sampleSpineY(14200.0, 12800.0), 24.0, RoadTier::MOTORWAY, RoadJunctionKind::ROUNDABOUT, false, true, {0.0, kPi * 0.5, kPi, kPi * 1.5});
    registerHubJunction("Milan_South_Rbt",        17500.0, 22500.0, sampleSpineY(17500.0, 22500.0), 24.0, RoadTier::MOTORWAY, RoadJunctionKind::ROUNDABOUT, false, true, {0.0, kPi * 0.5, kPi, kPi * 1.5});
    registerHubJunction("Madrid_Iberia_Rbt",      -2600.0, 15800.0, sampleSpineY(-2600.0, 15800.0), 24.0, RoadTier::MOTORWAY, RoadJunctionKind::ROUNDABOUT, false, true, {0.0, kPi * 0.5, kPi, kPi * 1.5});
    registerHubJunction("Lisbon_Port_Rbt",        -5960.0, 16500.0, sampleSpineY(-5960.0, 16500.0), 24.0, RoadTier::ARTERIAL, RoadJunctionKind::ROUNDABOUT, false, true, {0.0, kPi * 0.5, kPi * 1.5});
    registerHubJunction("Warsaw_East_Rbt",        19500.0, -6800.0, sampleSpineY(19500.0, -6800.0), 24.0, RoadTier::MOTORWAY, RoadJunctionKind::ROUNDABOUT, false, true, {0.0, kPi * 0.5, kPi, kPi * 1.5});
    registerHubJunction("Istanbul_Bosphorus_Rbt", 23500.0, 14500.0, sampleSpineY(23500.0, 14500.0), 24.0, RoadTier::MOTORWAY, RoadJunctionKind::ROUNDABOUT, false, true, {0.0, kPi * 0.5, kPi, kPi * 1.5});

    const std::vector<std::vector<std::pair<double, double>>> dirtLanes = {
        {{-4800.0,-2200.0},{-3200.0,-2000.0},{-1800.0,-2200.0}},
        {{-4600.0,2600.0},{-3400.0,3400.0},{-2200.0,4400.0},{-800.0,4600.0}},
        {{-3800.0,4800.0},{-2600.0,2900.0},{-1800.0,2600.0}},
        {{-3200.0,800.0},{-2400.0,-1200.0},{-1600.0,-2400.0}},
        {{1200.0,-4200.0},{2600.0,-3400.0},{3800.0,-2600.0},{5100.0,-1800.0}},
        {{1800.0,4200.0},{3200.0,4400.0},{3720.0,4080.0}}
    };
    for (size_t i = 0; i < dirtLanes.size(); ++i) {
        addSplineRoute("Rural_Dirt", RoadTier::RURAL_DIRT, dirtLanes[i], world, false, 0.0, false, 0.0, 28.0);
    }

    addSplineRoute("Alpine_Switchbacks", RoadTier::ALPINE_PASS, {
        {4000.0,3000.0},{5000.0,3400.0},{5750.0,3950.0},{5550.0,4650.0},
        {6250.0,5100.0},{5950.0,5700.0},{6250.0,6200.0},{7200.0,6700.0},{7000.0,7400.0}
    }, world, false, 0.0, false, 0.0, 22.0);

    // 6. Authoritative C++ Road Intersection Solver:
    // Calculates geometric buffers, enforces minimum junction spacing, resolves T-junctions & highway off-ramp gores,
    // trims crossing segments cleanly back to junction aprons, and verifies zero surface overlaps.
    RoadIntersectionSolver::solve(segments, junctions, rampGores, solverStats);

    // Re-index all solved road segments & recompute exact route totals
    buckets_.assign(kGridCells * kGridCells, {});
    totalCenterlineKm = 0.0;
    totalLaneKm = 0.0;
    maxGradePercent = 0.0;
    for (const auto& s : segments) {
        const auto& spec = roadTierSpec(s.tier);
        totalCenterlineKm += s.lengthM / 1000.0;
        totalLaneKm += (s.lengthM / 1000.0) * (spec.lanesPerDir * 2);
        if (s.lengthM >= 1.0) {
            maxGradePercent = std::max(maxGradePercent, (std::abs(s.y1 - s.y0) / s.lengthM) * 100.0);
        }
    }
    addSegmentsToBuckets(0);
    buildRoutingGraph();
}

void RoadNetwork::buildRoutingGraph() {
    graphNodes.clear();
    if (segments.empty()) return;

    constexpr double kCellM = 28.0;
    std::unordered_map<int64_t, std::vector<int32_t>> grid;
    auto cellKey = [&](double x, double z) -> int64_t {
        const int32_t ix = static_cast<int32_t>(std::floor((x + 32000.0) / kCellM));
        const int32_t iz = static_cast<int32_t>(std::floor((z + 32000.0) / kCellM));
        return (static_cast<int64_t>(iz) << 24) | (static_cast<int64_t>(ix) & 0xFFFFFFLL);
    };

    auto insertPointNode = [&](double x, double y, double z, double mergeDistM) -> int32_t {
        const int32_t cx = static_cast<int32_t>(std::floor((x + 32000.0) / kCellM));
        const int32_t cz = static_cast<int32_t>(std::floor((z + 32000.0) / kCellM));
        const double mergeD2 = mergeDistM * mergeDistM;
        int32_t bestIdx = -1;
        double bestD2 = mergeD2;
        for (int32_t dz = -1; dz <= 1; ++dz) {
            for (int32_t dx = -1; dx <= 1; ++dx) {
                const int64_t key = (static_cast<int64_t>(cz + dz) << 24) | (static_cast<int64_t>(cx + dx) & 0xFFFFFFLL);
                auto it = grid.find(key);
                if (it == grid.end()) continue;
                for (int32_t idx : it->second) {
                    const auto& n = graphNodes[idx];
                    if (std::abs(n.y - y) > 4.5) continue;
                    const double d2 = (n.x - x) * (n.x - x) + (n.z - z) * (n.z - z);
                    if (d2 <= bestD2) {
                        bestD2 = d2;
                        bestIdx = idx;
                    }
                }
            }
        }
        if (bestIdx >= 0) return bestIdx;
        const int32_t newIdx = static_cast<int32_t>(graphNodes.size());
        graphNodes.push_back({x, y, z, {}});
        grid[cellKey(x, z)].push_back(newIdx);
        return newIdx;
    };

    auto addEdge = [&](int32_t a, int32_t b, float cost) {
        if (a < 0 || b < 0 || a == b) return;
        for (const auto& e : graphNodes[a].edges) {
            if (e.first == b) return;
        }
        graphNodes[a].edges.emplace_back(b, cost);
        graphNodes[b].edges.emplace_back(a, cost);
    };

    graphNodes.reserve(junctions.size() + segments.size());
    for (const auto& j : junctions) {
        const int32_t idx = static_cast<int32_t>(graphNodes.size());
        graphNodes.push_back({j.x, j.y, j.z, {}});
        grid[cellKey(j.x, j.z)].push_back(idx);
    }

    for (const auto& s : segments) {
        const int32_t n0 = insertPointNode(s.x0, s.y0, s.z0, 11.0);
        const int32_t n1 = insertPointNode(s.x1, s.y1, s.z1, 11.0);
        float tierW = 1.0f;
        switch (s.tier) {
            case RoadTier::MOTORWAY:    tierW = 0.80f; break;
            case RoadTier::ARTERIAL:    tierW = 1.00f; break;
            case RoadTier::CITY_STREET: tierW = 1.18f; break;
            case RoadTier::ALPINE_PASS: tierW = 1.25f; break;
            case RoadTier::RURAL_DIRT:  tierW = 1.75f; break;
        }
        addEdge(n0, n1, static_cast<float>(std::max(1.0, s.lengthM)) * tierW);
    }

    // Link every trimmed approach segment endpoint cleanly into its junction node at matching elevation
    for (size_t jIdx = 0; jIdx < junctions.size(); ++jIdx) {
        const auto& j = junctions[jIdx];
        const double linkR = j.radiusM + 26.0;
        const double linkR2 = linkR * linkR;
        const int32_t cx = static_cast<int32_t>(std::floor((j.x + 32000.0) / kCellM));
        const int32_t cz = static_cast<int32_t>(std::floor((j.z + 32000.0) / kCellM));
        const int radCells = static_cast<int>(std::ceil(linkR / kCellM));
        for (int dz = -radCells; dz <= radCells; ++dz) {
            for (int dx = -radCells; dx <= radCells; ++dx) {
                const int64_t key = (static_cast<int64_t>(cz + dz) << 24) | (static_cast<int64_t>(cx + dx) & 0xFFFFFFLL);
                auto it = grid.find(key);
                if (it == grid.end()) continue;
                for (int32_t nIdx : it->second) {
                    if (nIdx == static_cast<int32_t>(jIdx)) continue;
                    const auto& n = graphNodes[nIdx];
                    if (std::abs(n.y - j.y) > 4.5) continue;
                    const double d2 = (n.x - j.x) * (n.x - j.x) + (n.z - j.z) * (n.z - j.z);
                    if (d2 <= linkR2) {
                        addEdge(static_cast<int32_t>(jIdx), nIdx, static_cast<float>(std::max(1.0, std::sqrt(d2))));
                    }
                }
            }
        }
    }
}

bool RoadNetwork::computeRoutePath(double startX, double startY, double startZ,
                                   double destX, double destY, double destZ,
                                   std::vector<std::array<double, 2>>& outWaypoints,
                                   double& outTotalDistanceM) const {
    outWaypoints.clear();
    outTotalDistanceM = std::hypot(destX - startX, destZ - startZ);
    if (graphNodes.empty()) return false;

    const bool hasStartY = std::isfinite(startY) && startY > -1e6;
    const bool hasDestY  = std::isfinite(destY)  && destY > -1e6;

    int32_t startIdx = -1, goalIdx = -1;
    double bestStartScore = 1e18, bestGoalScore = 1e18;
    for (int32_t i = 0; i < static_cast<int32_t>(graphNodes.size()); ++i) {
        const auto& n = graphNodes[i];
        if (n.edges.empty()) continue;
        const double dStart = std::hypot(n.x - startX, n.z - startZ);
        const double sScore = dStart + (hasStartY ? std::abs(n.y - startY) * 8.0 : 0.0);
        if (sScore < bestStartScore) { bestStartScore = sScore; startIdx = i; }

        const double dGoal = std::hypot(n.x - destX, n.z - destZ);
        const double gScore = dGoal + (hasDestY ? std::abs(n.y - destY) * 6.0 : 0.0);
        if (gScore < bestGoalScore) { bestGoalScore = gScore; goalIdx = i; }
    }

    if (startIdx < 0 || goalIdx < 0) return false;
    if (std::hypot(graphNodes[startIdx].x - startX, graphNodes[startIdx].z - startZ) > 2000.0 ||
        std::hypot(graphNodes[goalIdx].x - destX, graphNodes[goalIdx].z - destZ) > 2000.0) {
        return false;
    }

    const int32_t N = static_cast<int32_t>(graphNodes.size());
    std::vector<float> gCost(N, 1e30f);
    std::vector<int32_t> parent(N, -1);
    std::vector<uint8_t> closed(N, 0);

    using QItem = std::pair<float, int32_t>;
    std::priority_queue<QItem, std::vector<QItem>, std::greater<QItem>> pq;
    const double gx = graphNodes[goalIdx].x, gz = graphNodes[goalIdx].z;
    auto hEst = [&](int32_t idx) -> float {
        return static_cast<float>(std::hypot(graphNodes[idx].x - gx, graphNodes[idx].z - gz) * 0.78);
    };

    gCost[startIdx] = 0.0f;
    pq.emplace(hEst(startIdx), startIdx);

    bool found = false;
    while (!pq.empty()) {
        const auto [f, u] = pq.top();
        pq.pop();
        if (closed[u]) continue;
        closed[u] = 1;
        if (u == goalIdx) {
            found = true;
            break;
        }
        const float gu = gCost[u];
        for (const auto& [v, w] : graphNodes[u].edges) {
            if (closed[v]) continue;
            const float cand = gu + w;
            if (cand < gCost[v]) {
                gCost[v] = cand;
                parent[v] = u;
                pq.emplace(cand + hEst(v), v);
            }
        }
    }
    if (!found) return false;

    std::vector<int32_t> rev;
    for (int32_t cur = goalIdx; cur >= 0; cur = parent[cur]) {
        rev.push_back(cur);
        if (cur == startIdx) break;
    }
    std::reverse(rev.begin(), rev.end());

    outWaypoints.reserve(rev.size() + 2);
    outWaypoints.push_back({startX, startZ});
    for (int32_t idx : rev) {
        const double px = graphNodes[idx].x, pz = graphNodes[idx].z;
        if (std::hypot(px - outWaypoints.back()[0], pz - outWaypoints.back()[1]) > 4.0) {
            outWaypoints.push_back({px, pz});
        }
    }
    if (std::hypot(destX - outWaypoints.back()[0], destZ - outWaypoints.back()[1]) > 4.0) {
        outWaypoints.push_back({destX, destZ});
    }

    double sumDist = 0.0;
    for (size_t i = 1; i < outWaypoints.size(); ++i) {
        sumDist += std::hypot(outWaypoints[i][0] - outWaypoints[i - 1][0],
                              outWaypoints[i][1] - outWaypoints[i - 1][1]);
    }
    outTotalDistanceM = sumDist;
    return outWaypoints.size() >= 2;
}

void RoadNetwork::addSplineRoute(const std::string& name, RoadTier tier,
                                 const std::vector<std::pair<double, double>>& waypoints,
                                 const ContinentalTerrainWorld& world,
                                 bool hasForcedStart, double forcedStartY,
                                 bool hasForcedEnd, double forcedEndY,
                                 double stepLenM) {
    if (waypoints.size() < 2) return;
    std::vector<std::array<double, 3>> sampled;
    auto sampleGround = [&](double px, double pz) {
        const double raw = world.sampleBasePlusHydrology(px, pz);
        return (px < -5850.0) ? std::max(raw, 2.4) : std::max(raw, 3.2);
    };

    const size_t n = waypoints.size();
    for (size_t i = 0; i + 1 < n; ++i) {
        const auto& p1 = waypoints[i];
        const auto& p2 = waypoints[i + 1];
        const auto p0 = (i > 0) ? waypoints[i - 1]
                                : std::make_pair(2.0 * p1.first - p2.first, 2.0 * p1.second - p2.second);
        const auto p3 = (i + 2 < n) ? waypoints[i + 2]
                                    : std::make_pair(2.0 * p2.first - p1.first, 2.0 * p2.second - p1.second);

        const double len = dist2D(p1.first, p1.second, p2.first, p2.second);
        const int steps = std::max(2, static_cast<int>(std::ceil(len / stepLenM)));
        for (int s = 0; s < steps; ++s) {
            const double t = static_cast<double>(s) / static_cast<double>(steps);
            const auto pt = (n >= 3) ? catmullRom2D(p0, p1, p2, p3, t)
                                     : std::make_pair(p1.first + (p2.first - p1.first) * t,
                                                      p1.second + (p2.second - p1.second) * t);
            sampled.push_back({pt.first, sampleGround(pt.first, pt.second), pt.second});
        }
    }
    const auto& last = waypoints.back();
    sampled.push_back({last.first, sampleGround(last.first, last.second), last.second});
    if (sampled.empty()) return;

    if (hasForcedStart) sampled.front()[1] = forcedStartY;
    if (hasForcedEnd)   sampled.back()[1]  = forcedEndY;

    // Max allowable grade per road tier (real-world European motorway <= 7.8%, Alpine pass <= 8.5%)
    const double maxSlope = (tier == RoadTier::ALPINE_PASS) ? 0.085 : 0.078;

    // Bidirectional longitudinal grade clamp + interior vertical smoothing preserving pinned endpoints
    for (int iter = 0; iter < 36; ++iter) {
        if (hasForcedStart) sampled.front()[1] = forcedStartY;
        if (hasForcedEnd)   sampled.back()[1]  = forcedEndY;

        for (size_t i = 1; i + 1 < sampled.size(); ++i) {
            sampled[i][1] = sampled[i][1] * 0.65 + (sampled[i - 1][1] + sampled[i + 1][1]) * 0.175;
        }
        for (size_t i = 1; i < sampled.size(); ++i) {
            const double hDist = std::max(1.0, dist2D(sampled[i][0], sampled[i][2], sampled[i - 1][0], sampled[i - 1][2]));
            const double maxDy = hDist * maxSlope;
            sampled[i][1] = std::clamp(sampled[i][1], sampled[i - 1][1] - maxDy, sampled[i - 1][1] + maxDy);
        }
        if (hasForcedEnd) sampled.back()[1] = forcedEndY;
        for (int i = static_cast<int>(sampled.size()) - 2; i >= 0; --i) {
            const double hDist = std::max(1.0, dist2D(sampled[i][0], sampled[i][2], sampled[i + 1][0], sampled[i + 1][2]));
            const double maxDy = hDist * maxSlope;
            sampled[i][1] = std::clamp(sampled[i][1], sampled[i + 1][1] - maxDy, sampled[i + 1][1] + maxDy);
        }
        if (hasForcedStart) sampled.front()[1] = forcedStartY;
        if (hasForcedEnd)   sampled.back()[1]  = forcedEndY;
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
    const size_t n = pts.size();
    if (n < 2) return;

    // RoadBuilder curvature-driven curve superelevation (Euler roll transition along s)
    std::vector<float> nodeBank(n, 0.0f);
    if (!isBridge && !isTunnel && (tier == RoadTier::MOTORWAY || tier == RoadTier::ARTERIAL || tier == RoadTier::ALPINE_PASS) && n >= 3) {
        const float maxBank = (tier == RoadTier::MOTORWAY) ? 0.065f : ((tier == RoadTier::ALPINE_PASS) ? 0.055f : 0.042f);
        const double curvGain = (tier == RoadTier::MOTORWAY) ? 16.0 : 9.0;
        for (size_t i = 1; i + 1 < n; ++i) {
            const double dx0 = pts[i][0] - pts[i - 1][0], dz0 = pts[i][2] - pts[i - 1][2];
            const double dx1 = pts[i + 1][0] - pts[i][0], dz1 = pts[i + 1][2] - pts[i][2];
            const double l0 = std::hypot(dx0, dz0), l1 = std::hypot(dx1, dz1);
            if (l0 < 1.0 || l1 < 1.0) continue;
            const double dot = std::clamp((dx0 * dx1 + dz0 * dz1) / (l0 * l1), -1.0, 1.0);
            const double crossY = (dx0 * dz1 - dz0 * dx1) / (l0 * l1);
            const double dAng = std::atan2(crossY, dot);
            const double kappa = dAng / (0.5 * (l0 + l1));
            nodeBank[i] = std::clamp(static_cast<float>(kappa * curvGain), -maxBank, maxBank);
        }
        // Smooth clothoid roll transitions keeping endpoints pinned level (0.0 rad)
        for (int pass = 0; pass < 4; ++pass) {
            std::vector<float> next = nodeBank;
            for (size_t i = 1; i + 1 < n; ++i) {
                next[i] = nodeBank[i] * 0.5f + (nodeBank[i - 1] + nodeBank[i + 1]) * 0.25f;
            }
            next.front() = 0.0f;
            next.back() = 0.0f;
            nodeBank.swap(next);
        }
    }

    for (size_t i = 0; i + 1 < n; ++i) {
        const double x0 = pts[i][0], y0 = pts[i][1], z0 = pts[i][2];
        const double x1 = pts[i + 1][0], y1 = pts[i + 1][1], z1 = pts[i + 1][2];
        const double dx = x1 - x0, dz = z1 - z0;
        const double len = std::sqrt(dx * dx + dz * dz);
        if (len < 0.5) continue;
        const double gradePct = (std::abs(y1 - y0) / len) * 100.0;
        maxGradePercent = std::max(maxGradePercent, gradePct);

        const double dirX = dx / len, dirZ = dz / len;
        const float b0 = nodeBank[i], b1 = nodeBank[i + 1];
        segments.push_back({static_cast<int32_t>(segments.size()), name, tier, x0, y0, z0, x1, y1, z1, len, dirX, dirZ, -dirZ, dirX, 0.5f * (b0 + b1), isBridge, isTunnel, b0, b1});
        totalCenterlineKm += len / 1000.0;
        totalLaneKm += (len / 1000.0) * (spec.lanesPerDir * 2);
    }
}

const RoadJunction* RoadNetwork::findNearestJunction(double x, double z, double maxDistM) const {
    const RoadJunction* best = nullptr;
    double bestD2 = maxDistM * maxDistM;
    for (const auto& j : junctions) {
        const double dx = x - j.x;
        const double dz = z - j.z;
        const double d2 = dx * dx + dz * dz;
        if (d2 <= bestD2) {
            bestD2 = d2;
            best = &j;
        }
    }
    return best;
}

bool RoadNetwork::sampleJunctionAt(double x, double z, double& outY, double& outRadius) const {
    const RoadJunction* best = findNearestJunction(x, z, 36.0);
    if (!best) return false;
    const double dx = x - best->x;
    const double dz = z - best->z;
    if (dx * dx + dz * dz <= best->radiusM * best->radiusM) {
        outY = best->y;
        outRadius = best->radiusM;
        return true;
    }
    return false;
}

bool RoadNetwork::sampleRoadAt(double x, double z, RoadSample& out, bool surfaceRoadsOnly) const {
    out.onRoadSurface = false;
    out.inCarveZone = false;
    out.distanceM = 1e18;

    const RoadJunction* junc = findNearestJunction(x, z, 36.0);
    double juncDist = 1e18;
    if (junc) {
        juncDist = std::sqrt((x - junc->x) * (x - junc->x) + (z - junc->z) * (z - junc->z));
    }

    const int cx = static_cast<int>((x - kGridMin) / kBucketCellM);
    const int cz = static_cast<int>((z - kGridMin) / kBucketCellM);
    const RoadPolySegment* bestSeg = nullptr;
    double bestT = 0.0, bestDist = 1e18, bestSignedLat = 0.0;
    if (cx >= 0 && cx < kGridCells && cz >= 0 && cz < kGridCells) {
        const auto& ids = buckets_[cz * kGridCells + cx];
        for (int32_t segId : ids) {
            const auto& s = segments[segId];
            if (surfaceRoadsOnly && (s.isBridge || s.isTunnel)) continue;
            const auto& spec = roadTierSpec(s.tier);
            const double abx = s.x1 - s.x0, abz = s.z1 - s.z0;
            const double lenSq = abx * abx + abz * abz;
            const double t = lenSq > 1e-6 ? std::clamp(((x - s.x0) * abx + (z - s.z0) * abz) / lenSq, 0.0, 1.0) : 0.0;
            const double px = s.x0 + abx * t, pz = s.z0 + abz * t;
            const double dist = std::sqrt((x - px) * (x - px) + (z - pz) * (z - pz));
            const double env = spec.halfWidthM + spec.shoulderM + kEmbankmentSkirtM;
            if (dist <= env && dist < bestDist) {
                bestDist = dist; bestT = t; bestSeg = &s;
                bestSignedLat = (x - px) * s.rightX + (z - pz) * s.rightZ;
            }
        }
    }

    if (junc && juncDist <= junc->radiusM + kEmbankmentSkirtM &&
        junc->kind != RoadJunctionKind::OFF_RAMP_DIVERGE &&
        junc->kind != RoadJunctionKind::ON_RAMP_MERGE) {
        const auto& jSpec = roadTierSpec(junc->primaryTier);
        const bool inPlaza = (juncDist <= junc->radiusM + 1.5);
        // Only override elevation smoothly if no overhead bridge took precedence
        if (!bestSeg || !bestSeg->isBridge || surfaceRoadsOnly) {
            out.roadDeckY = junc->y;
            out.distanceM = std::min(bestDist, juncDist);
            out.halfWidthM = junc->radiusM;
            out.surfaceType = jSpec.surface;
            out.isBridge = false;
            out.isTunnel = false;
            out.bankAngleRad = 0.0f;
            out.normalX = 0.0f;
            out.normalY = 1.0f;
            out.normalZ = 0.0f;
            out.dirX = 1.0; out.dirZ = 0.0;
            out.rightX = 0.0; out.rightZ = 1.0;
            out.signedLateralM = 0.0;
            out.onRoadSurface = inPlaza;
            out.inCarveZone = true;
            out.embankmentBlend = inPlaza ? 1.0 : (1.0 - WorldNoise::smoothstep(0.0, 1.0, std::clamp((juncDist - (junc->radiusM + 1.5)) / kEmbankmentSkirtM, 0.0, 1.0)));
            return true;
        }
    }

    if (!bestSeg) return false;
    const auto& spec = roadTierSpec(bestSeg->tier);
    const double surfaceW = spec.halfWidthM + spec.shoulderM;
    const float bankRad = bestSeg->bankAngle0 + (bestSeg->bankAngle1 - bestSeg->bankAngle0) * static_cast<float>(bestT);
    const double clampedLat = std::clamp(bestSignedLat, -static_cast<double>(surfaceW), static_cast<double>(surfaceW));
    const double tanB = std::tan(static_cast<double>(bankRad));
    const double slopeLong = (bestSeg->y1 - bestSeg->y0) / std::max(0.5, bestSeg->lengthM);
    const double nx = tanB * bestSeg->dirZ - bestSeg->dirX * slopeLong;
    const double ny = 1.0;
    const double nz = -bestSeg->dirZ * slopeLong - tanB * bestSeg->dirX;
    const double nLen = std::max(1e-5, std::sqrt(nx * nx + ny * ny + nz * nz));

    out.roadDeckY = WorldNoise::lerp(bestSeg->y0, bestSeg->y1, bestT) + clampedLat * tanB;
    out.distanceM = bestDist;
    out.halfWidthM = spec.halfWidthM;
    out.surfaceType = spec.surface;
    out.isBridge = bestSeg->isBridge;
    out.isTunnel = bestSeg->isTunnel;
    out.bankAngleRad = bankRad;
    out.normalX = static_cast<float>(nx / nLen);
    out.normalY = static_cast<float>(ny / nLen);
    out.normalZ = static_cast<float>(nz / nLen);
    out.dirX = bestSeg->dirX;
    out.dirZ = bestSeg->dirZ;
    out.rightX = bestSeg->rightX;
    out.rightZ = bestSeg->rightZ;
    out.signedLateralM = bestSignedLat;
    out.onRoadSurface = bestDist <= surfaceW;
    out.inCarveZone = !bestSeg->isBridge && !bestSeg->isTunnel;
    out.embankmentBlend = (bestDist <= surfaceW) ? 1.0 : (1.0 - WorldNoise::smoothstep(0.0, 1.0, std::clamp((bestDist - surfaceW) / kEmbankmentSkirtM, 0.0, 1.0)));
    return true;
}

bool RoadNetwork::findNearestRoadInfo(double x, double z, RoadContextInfo& out, double maxRadiusM) const {
    out = {};
    const int cx = static_cast<int>((x - kGridMin) / kBucketCellM);
    const int cz = static_cast<int>((z - kGridMin) / kBucketCellM);
    if (cx < 0 || cx >= kGridCells || cz < 0 || cz >= kGridCells) return false;

    const RoadPolySegment* bestSeg = nullptr;
    double bestDist = maxRadiusM;
    const auto& ids = buckets_[cz * kGridCells + cx];
    for (int32_t segId : ids) {
        const auto& s = segments[segId];
        const double abx = s.x1 - s.x0, abz = s.z1 - s.z0;
        const double lenSq = abx * abx + abz * abz;
        const double t = lenSq > 1e-6 ? std::clamp(((x - s.x0) * abx + (z - s.z0) * abz) / lenSq, 0.0, 1.0) : 0.0;
        const double px = s.x0 + abx * t, pz = s.z0 + abz * t;
        const double dist = std::hypot(x - px, z - pz);
        if (dist < bestDist) {
            bestDist = dist;
            bestSeg = &s;
        }
    }
    if (!bestSeg) return false;

    out.found = true;
    out.tier = bestSeg->tier;
    out.speedLimitKmh = roadTierSpec(bestSeg->tier).speedLimitKmh;
    out.distanceM = bestDist;
    const std::string& rn = bestSeg->routeName;
    if (rn.rfind("E50", 0) == 0) out.routeShort = "E50";
    else if (rn.rfind("M1", 0) == 0) out.routeShort = "M1";
    else if (rn.rfind("Metro_Ring", 0) == 0) out.routeShort = "RING";
    else if (rn.rfind("Continental_Orbital", 0) == 0 || rn.rfind("Orbital", 0) == 0) out.routeShort = "A1";
    else if (rn.rfind("Coastal", 0) == 0) out.routeShort = "N1";
    else if (rn.rfind("Alpine", 0) == 0) out.routeShort = "ALP";
    else if (rn.rfind("Airport", 0) == 0) out.routeShort = "AIR";
    else if (rn.rfind("Interchange", 0) == 0) out.routeShort = "RAMP";
    else if (rn.rfind("Rural", 0) == 0) out.routeShort = "RUR";
    else out.routeShort = "CITY";
    return true;
}

void RoadNetwork::querySegmentsInRadius(double x, double z, double radiusM, std::vector<int32_t>& outIndices) const {
    outIndices.clear();
    if (segments.empty() || buckets_.empty()) return;
    const double r = std::max(10.0, radiusM);
    const int minCx = std::clamp(static_cast<int>(((x - r) - kGridMin) / kBucketCellM), 0, kGridCells - 1);
    const int maxCx = std::clamp(static_cast<int>(((x + r) - kGridMin) / kBucketCellM), 0, kGridCells - 1);
    const int minCz = std::clamp(static_cast<int>(((z - r) - kGridMin) / kBucketCellM), 0, kGridCells - 1);
    const int maxCz = std::clamp(static_cast<int>(((z + r) - kGridMin) / kBucketCellM), 0, kGridCells - 1);
    for (int cz = minCz; cz <= maxCz; ++cz) {
        for (int cx = minCx; cx <= maxCx; ++cx) {
            const auto& ids = buckets_[cz * kGridCells + cx];
            outIndices.insert(outIndices.end(), ids.begin(), ids.end());
        }
    }
    if (outIndices.size() > 1) {
        std::sort(outIndices.begin(), outIndices.end());
        outIndices.erase(std::unique(outIndices.begin(), outIndices.end()), outIndices.end());
    }
}

double RoadNetwork::applyRoadbedCarving(double x, double z, double terrainY, RoadSample& scratch) const {
    if (!sampleRoadAt(x, z, scratch, true)) return terrainY;
    if (!scratch.inCarveZone) return terrainY;
    const double maxAllowedY = scratch.roadDeckY - 0.36;
    if (scratch.onRoadSurface) return std::min(terrainY, maxAllowedY);
    const double skirtAllowedY = scratch.roadDeckY - 0.24;
    return WorldNoise::lerp(terrainY, std::min(terrainY, skirtAllowedY), scratch.embankmentBlend);
}

bool RoadNetwork::buildCellRoadMesh(double cellOriginX, double cellOriginZ, double cellSizeM, RichMeshData& outMesh) const {
    std::vector<float> verts;
    std::vector<int32_t> inds;
    verts.reserve(6144);
    inds.reserve(6144);
    std::unordered_set<int32_t> emitted;

    // 1. Emit connected intersection hubs (arm-matched polygons for 4-way/T junctions; circular rings for roundabouts)
    for (const auto& j : junctions) {
        if (j.kind == RoadJunctionKind::OFF_RAMP_DIVERGE || j.kind == RoadJunctionKind::ON_RAMP_MERGE) continue;
        if (!isInsideCell(j.x, j.z, cellOriginX, cellOriginZ, cellSizeM)) continue;
        const float cx = static_cast<float>(j.x - cellOriginX);
        const float cz = static_cast<float>(j.z - cellOriginZ);
        const float cy = static_cast<float>(j.y + 0.055);
        const auto& jSpec = roadTierSpec(j.primaryTier);

        if (!j.isRoundabout && j.approachAnglesRad.size() >= 3) {
            // RoadBuilder connected intersection polygon with Bezier corner-return curb fillets between arms
            std::vector<double> sortedAngs = j.approachAnglesRad;
            std::sort(sortedAngs.begin(), sortedAngs.end());
            const float armReach = static_cast<float>(j.radiusM + 1.4);
            const float armHW = std::min(jSpec.halfWidthM, armReach * 0.72f);

            std::vector<std::pair<float, float>> polyPts;
            polyPts.reserve(sortedAngs.size() * 6);
            const size_t nArms = sortedAngs.size();
            for (size_t aIdx = 0; aIdx < nArms; ++aIdx) {
                const float fa = static_cast<float>(sortedAngs[aIdx]);
                const float dx = std::cos(fa), dz = std::sin(fa);
                const float rx = -dz, rz = dx;
                const float mx = cx + dx * armReach;
                const float mz = cz + dz * armReach;
                const float pLeftX  = mx - rx * armHW, pLeftZ  = mz - rz * armHW;
                const float pRightX = mx + rx * armHW, pRightZ = mz + rz * armHW;
                polyPts.emplace_back(pLeftX, pLeftZ);
                polyPts.emplace_back(pRightX, pRightZ);

                // Bezier inward corner-return fillet to the next arm's left corner
                const float nextA = static_cast<float>(sortedAngs[(aIdx + 1) % nArms]);
                const float ndx = std::cos(nextA), ndz = std::sin(nextA);
                const float nrx = -ndz, nrz = ndx;
                const float nmx = cx + ndx * armReach, nmz = cz + ndz * armReach;
                const float qLeftX = nmx - nrx * armHW, qLeftZ = nmz - nrz * armHW;

                // Control point pulled inward toward junction center to form smooth corner-return curb arc
                const float midX = 0.5f * (pRightX + qLeftX);
                const float midZ = 0.5f * (pRightZ + qLeftZ);
                const float ctrlX = cx + (midX - cx) * 0.68f;
                const float ctrlZ = cz + (midZ - cz) * 0.68f;
                for (int s = 1; s <= 3; ++s) {
                    const float u = static_cast<float>(s) / 4.0f;
                    const float iu = 1.0f - u;
                    const float bx = iu * iu * pRightX + 2.0f * iu * u * ctrlX + u * u * qLeftX;
                    const float bz = iu * iu * pRightZ + 2.0f * iu * u * ctrlZ + u * u * qLeftZ;
                    polyPts.emplace_back(bx, bz);
                }
            }
            const int32_t centerIdx = static_cast<int32_t>(verts.size() / 10);
            const float cVert[10] = {cx, cy, cz, 0.0f, 1.0f, 0.0f, 0.125f, 0.13f, 0.145f, 1.0f};
            verts.insert(verts.end(), cVert, cVert + 10);
            for (const auto& pt : polyPts) {
                const float v[10] = {pt.first, cy, pt.second, 0.0f, 1.0f, 0.0f, 0.125f, 0.13f, 0.145f, 1.0f};
                verts.insert(verts.end(), v, v + 10);
            }
            const int32_t pCount = static_cast<int32_t>(polyPts.size());
            for (int32_t k = 0; k < pCount; ++k) {
                const int32_t next = (k + 1) % pCount;
                inds.push_back(centerIdx);
                inds.push_back(centerIdx + 1 + next);
                inds.push_back(centerIdx + 1 + k);
            }
            // Corner-return granite curb or gravel shoulder apron along curved fillets between arms
            for (size_t aIdx = 0; aIdx < nArms; ++aIdx) {
                const size_t baseCorner = aIdx * 5 + 1; // points baseCorner..baseCorner+4 span Bezier corner-return
                for (int s = 0; s < 4; ++s) {
                    const auto& p0 = polyPts[(baseCorner + s) % pCount];
                    const auto& p1 = polyPts[(baseCorner + s + 1) % pCount];
                    const float len0 = std::max(1.0f, std::hypot(p0.first - cx, p0.second - cz));
                    const float len1 = std::max(1.0f, std::hypot(p1.first - cx, p1.second - cz));
                    const float n0x = (p0.first - cx) / len0, n0z = (p0.second - cz) / len0;
                    const float n1x = (p1.first - cx) / len1, n1z = (p1.second - cz) / len1;
                    if (j.primaryTier == RoadTier::CITY_STREET) {
                        const float curbW = 0.28f, walkW = 2.4f;
                        appendQuadComputedNormal(verts, inds, p0.first, cy, p0.second, p0.first, cy + 0.16f, p0.second, p1.first, cy + 0.16f, p1.second, p1.first, cy, p1.second, 0.46f, 0.45f, 0.44f);
                        appendQuadComputedNormal(verts, inds, p0.first, cy + 0.16f, p0.second, p0.first + n0x * curbW, cy + 0.16f, p0.second + n0z * curbW, p1.first + n1x * curbW, cy + 0.16f, p1.second + n1z * curbW, p1.first, cy + 0.16f, p1.second, 0.58f, 0.57f, 0.55f);
                        appendQuadComputedNormal(verts, inds, p0.first + n0x * curbW, cy + 0.155f, p0.second + n0z * curbW, p0.first + n0x * (curbW + walkW), cy + 0.155f, p0.second + n0z * (curbW + walkW), p1.first + n1x * (curbW + walkW), cy + 0.155f, p1.second + n1z * (curbW + walkW), p1.first + n1x * curbW, cy + 0.155f, p1.second + n1z * curbW, 0.54f, 0.52f, 0.49f);
                    } else {
                        appendQuadFixedNormal(verts, inds, p0.first, cy - 0.025f, p0.second, p0.first + n0x * 1.9f, cy - 0.045f, p0.second + n0z * 1.9f, p1.first + n1x * 1.9f, cy - 0.045f, p1.second + n1z * 1.9f, p1.first, cy - 0.025f, p1.second, 0.0f, 1.0f, 0.0f, 0.44f, 0.44f, 0.42f);
                    }
                }
            }
        } else {
            const float rad = static_cast<float>(j.radiusM + 1.2);
            const float shRad = rad + 1.8f;
            const int32_t centerIdx = static_cast<int32_t>(verts.size() / 10);
            constexpr int kSides = 16;

            // Roundabout paved circulatory roadway disc
            const float cVert[10] = {cx, cy, cz, 0.0f, 1.0f, 0.0f, 0.125f, 0.13f, 0.145f, 1.0f};
            verts.insert(verts.end(), cVert, cVert + 10);
            for (int s = 0; s <= kSides; ++s) {
                const float ang = (static_cast<float>(s) / kSides) * 6.2831853f;
                const float px = cx + std::cos(ang) * rad;
                const float pz = cz + std::sin(ang) * rad;
                const float v[10] = {px, cy, pz, 0.0f, 1.0f, 0.0f, 0.125f, 0.13f, 0.145f, 1.0f};
                verts.insert(verts.end(), v, v + 10);
                if (s > 0) {
                    inds.push_back(centerIdx);
                    inds.push_back(centerIdx + s + 1);
                    inds.push_back(centerIdx + s);
                }
            }
            for (int s = 0; s < kSides; ++s) {
                const float a0 = (static_cast<float>(s) / kSides) * 6.2831853f;
                const float a1 = (static_cast<float>(s + 1) / kSides) * 6.2831853f;
                appendQuadFixedNormal(
                    verts, inds,
                    cx + std::cos(a0) * rad, cy - 0.03f, cz + std::sin(a0) * rad,
                    cx + std::cos(a0) * shRad, cy - 0.04f, cz + std::sin(a0) * shRad,
                    cx + std::cos(a1) * shRad, cy - 0.04f, cz + std::sin(a1) * shRad,
                    cx + std::cos(a1) * rad, cy - 0.03f, cz + std::sin(a1) * rad,
                    0.0f, 1.0f, 0.0f, 0.44f, 0.44f, 0.42f
                );
            }
            if (j.isRoundabout) {
                const float islR = static_cast<float>(j.radiusM * 0.42);
                const float topY = cy + 0.24f;
                const int32_t ic = static_cast<int32_t>(verts.size() / 10);
                const float iv[10] = {cx, topY, cz, 0.0f, 1.0f, 0.0f, 0.20f, 0.42f, 0.18f, 1.0f};
                verts.insert(verts.end(), iv, iv + 10);
                for (int s = 0; s <= kSides; ++s) {
                    const float ang = (static_cast<float>(s) / kSides) * 6.2831853f;
                    const float px = cx + std::cos(ang) * islR;
                    const float pz = cz + std::sin(ang) * islR;
                    const float v[10] = {px, topY, pz, 0.0f, 1.0f, 0.0f, 0.22f, 0.45f, 0.20f, 1.0f};
                    verts.insert(verts.end(), v, v + 10);
                    if (s > 0) {
                        inds.push_back(ic);
                        inds.push_back(ic + s + 1);
                        inds.push_back(ic + s);
                    }
                }
                for (int s = 0; s < kSides; ++s) {
                    const float a0 = (static_cast<float>(s) / kSides) * 6.2831853f;
                    const float a1 = (static_cast<float>(s + 1) / kSides) * 6.2831853f;
                    appendQuadComputedNormal(
                        verts, inds,
                        cx + std::cos(a0) * islR, cy, cz + std::sin(a0) * islR,
                        cx + std::cos(a1) * islR, cy, cz + std::sin(a1) * islR,
                        cx + std::cos(a1) * islR, topY, cz + std::sin(a1) * islR,
                        cx + std::cos(a0) * islR, topY, cz + std::sin(a0) * islR,
                        0.58f, 0.58f, 0.56f
                    );
                }
            }
        }
    }

    // 1b. Emit realistic highway off-ramp / on-ramp auxiliary taper & gore chevron wedges (non-overlapping!)
    for (const auto& g : rampGores) {
        if (!isInsideCell(g.apexX, g.apexZ, cellOriginX, cellOriginZ, cellSizeM)) continue;
        const float ax = static_cast<float>(g.apexX - cellOriginX);
        const float ay = static_cast<float>(g.apexY + 0.022);
        const float az = static_cast<float>(g.apexZ - cellOriginZ);
        const float dx = static_cast<float>(g.mainDirX);
        const float dz = static_cast<float>(g.mainDirZ);
        const float rx = static_cast<float>(g.mainRightX);
        const float rz = static_cast<float>(g.mainRightZ);
        const float edgeIn = g.mainHalfWidthM;
        const float edgeOut = g.mainHalfWidthM + g.rampHalfWidthM * 1.35f;
        const float tLen = g.taperLengthM;

        // Auxiliary paved deceleration/acceleration taper outside mainline shoulder
        appendQuadFixedNormal(
            verts, inds,
            ax + rx * edgeIn, ay, az + rz * edgeIn,
            ax + rx * (edgeIn + 1.2f), ay, az + rz * (edgeIn + 1.2f),
            ax + dx * tLen + rx * edgeOut, ay, az + dz * tLen + rz * edgeOut,
            ax + dx * tLen + rx * edgeIn, ay, az + dz * tLen + rz * edgeIn,
            0.0f, 1.0f, 0.0f, 0.12f, 0.125f, 0.14f
        );

        // White hatched gore chevron stripes separating ramp from mainline shoulder
        for (int c = 0; c < 4; ++c) {
            const float f0 = 0.25f + c * 0.17f;
            const float f1 = f0 + 0.08f;
            const float cIn0 = edgeIn + 0.4f + f0 * 0.8f;
            const float cOut0 = edgeIn + f0 * (edgeOut - edgeIn) * 0.72f;
            const float cIn1 = edgeIn + 0.4f + f1 * 0.8f;
            const float cOut1 = edgeIn + f1 * (edgeOut - edgeIn) * 0.72f;
            appendQuadFixedNormal(
                verts, inds,
                ax + dx * (tLen * f0) + rx * cIn0, ay + 0.012f, az + dz * (tLen * f0) + rz * cIn0,
                ax + dx * (tLen * f0) + rx * cOut0, ay + 0.012f, az + dz * (tLen * f0) + rz * cOut0,
                ax + dx * (tLen * f1) + rx * cOut1, ay + 0.012f, az + dz * (tLen * f1) + rz * cOut1,
                ax + dx * (tLen * f1) + rx * cIn1, ay + 0.012f, az + dz * (tLen * f1) + rz * cIn1,
                0.0f, 1.0f, 0.0f, 0.90f, 0.90f, 0.86f
            );
        }
    }

    const int minCx = std::clamp(static_cast<int>((cellOriginX - kGridMin) / kBucketCellM), 0, kGridCells - 1);
    const int maxCx = std::clamp(static_cast<int>(((cellOriginX + cellSizeM) - kGridMin) / kBucketCellM), 0, kGridCells - 1);
    const int minCz = std::clamp(static_cast<int>((cellOriginZ - kGridMin) / kBucketCellM), 0, kGridCells - 1);
    const int maxCz = std::clamp(static_cast<int>(((cellOriginZ + cellSizeM) - kGridMin) / kBucketCellM), 0, kGridCells - 1);

    for (int cz = minCz; cz <= maxCz; ++cz) {
        for (int cx = minCx; cx <= maxCx; ++cx) {
            for (int32_t segId : buckets_[cz * kGridCells + cx]) {
                if (!emitted.insert(segId).second) continue;
                const auto& s = segments[segId];
                if (!isSegmentOwnedByCell(s.x0, s.z0, s.x1, s.z1, cellOriginX, cellOriginZ, cellSizeM)) continue;
                const auto& spec = roadTierSpec(s.tier);
                const float hw = spec.halfWidthM, sh = hw + spec.shoulderM, skirtOut = sh + 3.4f;
                const float lx0 = static_cast<float>(s.x0 - cellOriginX), ly0 = static_cast<float>(s.y0 + 0.05), lz0 = static_cast<float>(s.z0 - cellOriginZ);
                const float lx1 = static_cast<float>(s.x1 - cellOriginX), ly1 = static_cast<float>(s.y1 + 0.05), lz1 = static_cast<float>(s.z1 - cellOriginZ);
                const float rx = static_cast<float>(s.rightX), rz = static_cast<float>(s.rightZ);
                const float dx = static_cast<float>(s.dirX), dz = static_cast<float>(s.dirZ);
                const float segLen = static_cast<float>(s.lengthM);
                const bool isDirt = (s.tier == RoadTier::RURAL_DIRT);
                const float ar = isDirt ? 0.34f : 0.12f, ag = isDirt ? 0.25f : 0.125f, ab = isDirt ? 0.16f : 0.14f;

                // Suppress curbs, jersey medians & guardrails whenever a segment crosses inside a junction plaza!
                const double midX = (s.x0 + s.x1) * 0.5;
                const double midZ = (s.z0 + s.z1) * 0.5;
                const RoadJunction* jMid = s.isBridge ? nullptr : findNearestJunction(midX, midZ, 36.0);
                const bool inJunctionZone = (jMid != nullptr) &&
                    (((midX - jMid->x) * (midX - jMid->x) + (midZ - jMid->z) * (midZ - jMid->z)) <= (jMid->radiusM + 10.0) * (jMid->radiusM + 10.0));

                // Cross-section superelevation tilt synchronized 1:1 with RoadNetwork::sampleRoadAt()
                const float tanB0 = inJunctionZone ? 0.0f : std::tan(s.bankAngle0);
                const float tanB1 = inJunctionZone ? 0.0f : std::tan(s.bankAngle1);
                auto bank0Y = [&](float lat, float offY = 0.0f) -> float {
                    return ly0 + offY + std::clamp(lat, -sh, sh) * tanB0;
                };
                auto bank1Y = [&](float lat, float offY = 0.0f) -> float {
                    return ly1 + offY + std::clamp(lat, -sh, sh) * tanB1;
                };

                if (!s.isBridge && !s.isTunnel) {
                    const bool isOverpassApproach =
                        (s.routeName == "E50_Metro_WestRamp" || s.routeName == "E50_Metro_EastRamp" ||
                         s.routeName.rfind("Interchange", 0) == 0);
                    const float skirtDepth = isOverpassApproach ? -9.5f : -1.6f;
                    const float skirtR = isOverpassApproach ? 0.44f : 0.30f;
                    const float skirtG = isOverpassApproach ? 0.44f : 0.28f;
                    const float skirtB = isOverpassApproach ? 0.42f : 0.22f;
                    appendQuadComputedNormal(verts, inds, lx0 - rx * skirtOut, bank0Y(-sh, skirtDepth), lz0 - rz * skirtOut, lx0 - rx * sh, bank0Y(-sh, -0.03f), lz0 - rz * sh, lx1 - rx * sh, bank1Y(-sh, -0.03f), lz1 - rz * sh, lx1 - rx * skirtOut, bank1Y(-sh, skirtDepth), lz1 - rz * skirtOut, skirtR, skirtG, skirtB);
                    appendQuadComputedNormal(verts, inds, lx0 + rx * sh, bank0Y(sh, -0.03f), lz0 + rz * sh, lx0 + rx * skirtOut, bank0Y(sh, skirtDepth), lz0 + rz * skirtOut, lx1 + rx * skirtOut, bank1Y(sh, skirtDepth), lz1 + rz * skirtOut, lx1 + rx * sh, bank1Y(sh, -0.03f), lz1 + rz * sh, skirtR, skirtG, skirtB);
                }
                appendQuadComputedNormal(verts, inds, lx0 - rx * sh, bank0Y(-sh, -0.025f), lz0 - rz * sh, lx0 + rx * sh, bank0Y(sh, -0.025f), lz0 + rz * sh, lx1 + rx * sh, bank1Y(sh, -0.025f), lz1 + rz * sh, lx1 - rx * sh, bank1Y(-sh, -0.025f), lz1 - rz * sh, 0.36f, 0.35f, 0.32f);
                appendQuadComputedNormal(verts, inds, lx0 - rx * hw, bank0Y(-hw), lz0 - rz * hw, lx0 + rx * hw, bank0Y(hw), lz0 + rz * hw, lx1 + rx * hw, bank1Y(hw), lz1 + rz * hw, lx1 - rx * hw, bank1Y(-hw), lz1 - rz * hw, ar, ag, ab);

                if (!isDirt && !inJunctionZone) {
                    const float edgeInset = hw - 0.35f, lw = 0.14f;
                    for (int side = -1; side <= 1; side += 2) {
                        const float off = side * edgeInset;
                        appendQuadComputedNormal(verts, inds, lx0 + rx * (off - lw), bank0Y(off - lw, 0.012f), lz0 + rz * (off - lw), lx0 + rx * (off + lw), bank0Y(off + lw, 0.012f), lz0 + rz * (off + lw), lx1 + rx * (off + lw), bank1Y(off + lw, 0.012f), lz1 + rz * (off + lw), lx1 + rx * (off - lw), bank1Y(off - lw, 0.012f), lz1 + rz * (off - lw), 0.88f, 0.88f, 0.86f);
                    }
                    if (s.tier == RoadTier::MOTORWAY) {
                        const float medW = 0.45f;
                        appendQuadComputedNormal(verts, inds, lx0 - rx * medW, ly0 + 0.55f, lz0 - rz * medW, lx0 + rx * medW, ly0 + 0.55f, lz0 + rz * medW, lx1 + rx * medW, ly1 + 0.55f, lz1 + rz * medW, lx1 - rx * medW, ly1 + 0.55f, lz1 - rz * medW, 0.64f, 0.65f, 0.66f);
                        appendQuadComputedNormal(verts, inds, lx0 - rx * medW, ly0 + 0.55f, lz0 - rz * medW, lx0 - rx * medW, ly0, lz0 - rz * medW, lx1 - rx * medW, ly1, lz1 - rz * medW, lx1 - rx * medW, ly1 + 0.55f, lz1 - rz * medW, 0.52f, 0.53f, 0.54f);
                        appendQuadComputedNormal(verts, inds, lx0 + rx * medW, ly0, lz0 + rz * medW, lx0 + rx * medW, ly0 + 0.55f, lz0 + rz * medW, lx1 + rx * medW, ly1 + 0.55f, lz1 + rz * medW, lx1 + rx * medW, ly1, lz1 + rz * medW, 0.52f, 0.53f, 0.54f);
                        emitDashedLine(verts, inds, lx0, bank0Y(-hw * 0.5f, 0.014f), lz0, bank1Y(-hw * 0.5f, 0.014f), dx, dz, rx, rz, segLen, -hw * 0.5f, 0.12f, 0.90f, 0.90f, 0.86f);
                        emitDashedLine(verts, inds, lx0, bank0Y( hw * 0.5f, 0.014f), lz0, bank1Y( hw * 0.5f, 0.014f), dx, dz, rx, rz, segLen,  hw * 0.5f, 0.12f, 0.90f, 0.90f, 0.86f);
                    } else {
                        emitDashedLine(verts, inds, lx0, ly0 + 0.014f, lz0, ly1 + 0.014f, dx, dz, rx, rz, segLen, 0.0f, 0.13f, 0.92f, 0.88f, 0.78f);
                    }
                    if (s.tier == RoadTier::CITY_STREET) {
                        // Multi-part vertical granite curb (0.16m riser + 0.28m cap) + 2.4m paved European sidewalk
                        for (int side = -1; side <= 1; side += 2) {
                            const float fSide = static_cast<float>(side);
                            const float curbIn  = fSide * hw;
                            const float curbOut = fSide * (hw + 0.28f);
                            const float walkOut = fSide * (hw + 2.68f);
                            if (side > 0) {
                                appendQuadComputedNormal(verts, inds, lx0 + rx * curbIn, ly0, lz0 + rz * curbIn, lx0 + rx * curbIn, ly0 + 0.16f, lz0 + rz * curbIn, lx1 + rx * curbIn, ly1 + 0.16f, lz1 + rz * curbIn, lx1 + rx * curbIn, ly1, lz1 + rz * curbIn, 0.46f, 0.45f, 0.44f);
                            } else {
                                appendQuadComputedNormal(verts, inds, lx0 + rx * curbIn, ly0 + 0.16f, lz0 + rz * curbIn, lx0 + rx * curbIn, ly0, lz0 + rz * curbIn, lx1 + rx * curbIn, ly1, lz1 + rz * curbIn, lx1 + rx * curbIn, ly1 + 0.16f, lz1 + rz * curbIn, 0.46f, 0.45f, 0.44f);
                            }
                            const float cL = std::min(curbIn, curbOut), cR = std::max(curbIn, curbOut);
                            appendQuadComputedNormal(verts, inds, lx0 + rx * cL, ly0 + 0.16f, lz0 + rz * cL, lx0 + rx * cR, ly0 + 0.16f, lz0 + rz * cR, lx1 + rx * cR, ly1 + 0.16f, lz1 + rz * cR, lx1 + rx * cL, ly1 + 0.16f, lz1 + rz * cL, 0.58f, 0.57f, 0.55f);
                            const float wL = std::min(curbOut, walkOut), wR = std::max(curbOut, walkOut);
                            appendQuadComputedNormal(verts, inds, lx0 + rx * wL, ly0 + 0.155f, lz0 + rz * wL, lx0 + rx * wR, ly0 + 0.155f, lz0 + rz * wR, lx1 + rx * wR, ly1 + 0.155f, lz1 + rz * wR, lx1 + rx * wL, ly1 + 0.155f, lz1 + rz * wL, 0.54f, 0.52f, 0.49f);
                        }
                    } else if (!s.isBridge && !s.isTunnel &&
                               (s.tier == RoadTier::MOTORWAY ||
                                s.tier == RoadTier::ALPINE_PASS ||
                                s.routeName == "E50_Metro_WestRamp" ||
                                s.routeName == "E50_Metro_EastRamp" ||
                                s.routeName.rfind("Interchange", 0) == 0)) {
                        // Continuous 3D galvanized steel W-beam guardrail + vertical I-posts every ~6m
                        for (int side = -1; side <= 1; side += 2) {
                            const float gOff = static_cast<float>(side) * (hw + spec.shoulderM - 0.30f);
                            const float gL = gOff - 0.07f, gH = gOff + 0.07f;
                            // Top cap (+Y)
                            appendQuadComputedNormal(
                                verts, inds,
                                lx0 + rx * gL, bank0Y(gOff, 0.78f), lz0 + rz * gL,
                                lx0 + rx * gH, bank0Y(gOff, 0.78f), lz0 + rz * gH,
                                lx1 + rx * gH, bank1Y(gOff, 0.78f), lz1 + rz * gH,
                                lx1 + rx * gL, bank1Y(gOff, 0.78f), lz1 + rz * gL,
                                0.76f, 0.78f, 0.81f
                            );
                            // +right beam face
                            appendQuadComputedNormal(
                                verts, inds,
                                lx0 + rx * gH, bank0Y(gOff, 0.50f), lz0 + rz * gH,
                                lx1 + rx * gH, bank1Y(gOff, 0.50f), lz1 + rz * gH,
                                lx1 + rx * gH, bank1Y(gOff, 0.78f), lz1 + rz * gH,
                                lx0 + rx * gH, bank0Y(gOff, 0.78f), lz0 + rz * gH,
                                0.68f, 0.70f, 0.74f
                            );
                            // -right beam face
                            appendQuadComputedNormal(
                                verts, inds,
                                lx1 + rx * gL, bank1Y(gOff, 0.50f), lz1 + rz * gL,
                                lx0 + rx * gL, bank0Y(gOff, 0.50f), lz0 + rz * gL,
                                lx0 + rx * gL, bank0Y(gOff, 0.78f), lz0 + rz * gL,
                                lx1 + rx * gL, bank1Y(gOff, 0.78f), lz1 + rz * gL,
                                0.68f, 0.70f, 0.74f
                            );
                            for (float pd = 1.5f; pd < segLen - 0.5f; pd += 6.0f) {
                                const float frac = pd / std::max(1.0f, segLen);
                                const float px = lx0 + dx * pd + rx * gOff;
                                const float pz = lz0 + dz * pd + rz * gOff;
                                const float py = bank0Y(gOff, -0.05f) * (1.0f - frac) + bank1Y(gOff, -0.05f) * frac;
                                appendBoxColumn(verts, inds, px, py, pz, 0.12f, 0.80f, 0.12f, 0.52f, 0.55f, 0.58f);
                            }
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
        {1200.0, 3100.0}, {1800.0, 4200.0}, {2200.0, 7600.0}, {13800.0, 12400.0},
        {11200.0, -12100.0}, {-4800.0, -13800.0}, {-5650.0, 2400.0}
    };
    std::vector<std::array<double, 3>> sampled;
    const size_t rn = waypoints.size();
    for (size_t i = 0; i + 1 < rn; ++i) {
        const auto& p1 = waypoints[i];
        const auto& p2 = waypoints[i + 1];
        const auto p0 = (i > 0) ? waypoints[i - 1]
                                : std::make_pair(2.0 * p1.first - p2.first, 2.0 * p1.second - p2.second);
        const auto p3 = (i + 2 < rn) ? waypoints[i + 2]
                                     : std::make_pair(2.0 * p2.first - p1.first, 2.0 * p2.second - p1.second);
        const double dist = dist2D(p1.first, p1.second, p2.first, p2.second);
        const int steps = std::max(2, static_cast<int>(std::ceil(dist / 35.0)));
        for (int s = 0; s < steps; ++s) {
            const double t = static_cast<double>(s) / static_cast<double>(steps);
            const auto pt = catmullRom2D(p0, p1, p2, p3, t);
            sampled.push_back({pt.first, std::max(3.0, world.sampleTerrainBeforeRail(pt.first, pt.second)), pt.second});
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
                if (!isSegmentOwnedByCell(s.x0, s.z0, s.x1, s.z1, cellOriginX, cellOriginZ, cellSizeM)) continue;
                const float lx0 = static_cast<float>(s.x0 - cellOriginX), ly0 = static_cast<float>(s.y0 + kBallastHeightM), lz0 = static_cast<float>(s.z0 - cellOriginZ);
                const float lx1 = static_cast<float>(s.x1 - cellOriginX), ly1 = static_cast<float>(s.y1 + kBallastHeightM), lz1 = static_cast<float>(s.z1 - cellOriginZ);
                const float dx = static_cast<float>(s.dirX), dz = static_cast<float>(s.dirZ);
                const float rx = static_cast<float>(s.rightX), rz = static_cast<float>(s.rightZ);
                const float segLen = static_cast<float>(s.lengthM);
                const float bw = 1.95f, bhw = static_cast<float>(kBallastHalfWidthM);

                // Crushed-stone ballast crown + sloped embankment shoulders
                appendQuadFixedNormal(verts, inds, lx0 - rx * bw, ly0, lz0 - rz * bw, lx0 + rx * bw, ly0, lz0 + rz * bw, lx1 + rx * bw, ly1, lz1 + rz * bw, lx1 - rx * bw, ly1, lz1 - rz * bw, 0,1,0, 0.36f,0.34f,0.32f);
                appendQuadComputedNormal(verts, inds, lx0 - rx * bhw, static_cast<float>(s.y0) - 0.35f, lz0 - rz * bhw, lx0 - rx * bw, ly0, lz0 - rz * bw, lx1 - rx * bw, ly1, lz1 - rz * bw, lx1 - rx * bhw, static_cast<float>(s.y1) - 0.35f, lz1 - rz * bhw, 0.30f,0.28f,0.26f);
                appendQuadComputedNormal(verts, inds, lx0 + rx * bw, ly0, lz0 + rz * bw, lx0 + rx * bhw, static_cast<float>(s.y0) - 0.35f, lz0 + rz * bhw, lx1 + rx * bhw, static_cast<float>(s.y1) - 0.35f, lz1 + rz * bhw, lx1 + rx * bw, ly1, lz1 + rz * bw, 0.30f,0.28f,0.26f);

                if (s.isBridge) {
                    const float groundY = static_cast<float>(world.sampleTerrainHeight(s.x0, s.z0));
                    const float pierBot = groundY - 2.5f, hwP = 1.2f;
                    appendBoxColumn(verts, inds, lx0, pierBot, lz0, hwP * 2.0f, static_cast<float>(s.y0) - pierBot, hwP * 2.0f, 0.48f,0.47f,0.45f);
                }

                // Spaced 3D concrete/timber sleepers sitting atop the ballast bed (0.13m tall)
                const float sleeperH = 0.13f, sleeperHW = 1.28f, sleeperHL = 0.13f;
                for (float d = 1.1f; d < segLen - 0.25f; d += 2.4f) {
                    const float frac = d / std::max(1.0f, segLen);
                    const float sx = lx0 + dx * d;
                    const float sz = lz0 + dz * d;
                    const float sy0 = ly0 * (1.0f - frac) + ly1 * frac;
                    const float sy1 = sy0 + sleeperH;
                    auto sp = [&](float aS, float rS, float y) -> std::array<float, 3> {
                        return {sx + dx * (aS * sleeperHL) + rx * (rS * sleeperHW), y, sz + dz * (aS * sleeperHL) + rz * (rS * sleeperHW)};
                    };
                    const auto f0 = sp( 1,-1,sy0), f1 = sp( 1, 1,sy0), f2 = sp( 1, 1,sy1), f3 = sp( 1,-1,sy1);
                    const auto b0 = sp(-1, 1,sy0), b1 = sp(-1,-1,sy0), b2 = sp(-1,-1,sy1), b3 = sp(-1, 1,sy1);
                    appendQuadFixedNormal(verts, inds, f3[0],f3[1],f3[2], f2[0],f2[1],f2[2], b3[0],b3[1],b3[2], b2[0],b2[1],b2[2], 0,1,0, 0.44f,0.41f,0.37f);
                    appendQuadFixedNormal(verts, inds, f0[0],f0[1],f0[2], f1[0],f1[1],f1[2], f2[0],f2[1],f2[2], f3[0],f3[1],f3[2],  dx,0, dz, 0.38f,0.35f,0.31f);
                    appendQuadFixedNormal(verts, inds, b0[0],b0[1],b0[2], b1[0],b1[1],b1[2], b2[0],b2[1],b2[2], b3[0],b3[1],b3[2], -dx,0,-dz, 0.38f,0.35f,0.31f);
                    appendQuadFixedNormal(verts, inds, f1[0],f1[1],f1[2], b0[0],b0[1],b0[2], b3[0],b3[1],b3[2], f2[0],f2[1],f2[2],  rx,0, rz, 0.35f,0.33f,0.30f);
                    appendQuadFixedNormal(verts, inds, b1[0],b1[1],b1[2], f0[0],f0[1],f0[2], f3[0],f3[1],f3[2], b2[0],b2[1],b2[2], -rx,0,-rz, 0.35f,0.33f,0.30f);
                }

                // Extruded 3D steel I-rails (sleepers at +0.13m up to rail crown +0.28m)
                const float rBase0 = ly0 + 0.13f, rBase1 = ly1 + 0.13f;
                const float ry0 = ly0 + static_cast<float>(kRailCrownOffsetM), ry1 = ly1 + static_cast<float>(kRailCrownOffsetM);
                const float railW = 0.065f;
                for (int side = -1; side <= 1; side += 2) {
                    const float off = side * halfGauge;
                    const float rL = off - railW, rH = off + railW;
                    appendQuadFixedNormal(verts, inds, lx0 + rx * rL, ry0, lz0 + rz * rL, lx0 + rx * rH, ry0, lz0 + rz * rH, lx1 + rx * rH, ry1, lz1 + rz * rH, lx1 + rx * rL, ry1, lz1 + rz * rL, 0,1,0, 0.78f,0.80f,0.84f);
                    appendQuadComputedNormal(verts, inds, lx0 + rx * rH, rBase0, lz0 + rz * rH, lx1 + rx * rH, rBase1, lz1 + rz * rH, lx1 + rx * rH, ry1, lz1 + rz * rH, lx0 + rx * rH, ry0, lz0 + rz * rH, 0.54f,0.52f,0.50f);
                    appendQuadComputedNormal(verts, inds, lx1 + rx * rL, rBase1, lz1 + rz * rL, lx0 + rx * rL, rBase0, lz0 + rz * rL, lx0 + rx * rL, ry0, lz0 + rz * rL, lx1 + rx * rL, ry1, lz1 + rz * rL, 0.54f,0.52f,0.50f);
                }

                // 25 kV Catenary masts & cantilever arms + continuous overhead contact wire
                if (segId % 2 == 0) {
                    const float mx = lx0 + rx * 2.45f, mz = lz0 + rz * 2.45f;
                    appendBoxColumn(verts, inds, mx, ly0 - 0.25f, mz, 0.26f, 6.45f, 0.26f, 0.58f, 0.62f, 0.66f);
                    const float armY = ly0 + 5.65f;
                    appendQuadFixedNormal(verts, inds,
                                          lx0 - rx * 0.20f, armY, lz0 - rz * 0.20f,
                                          lx0 + rx * 2.45f, armY, lz0 + rz * 2.45f,
                                          lx0 + rx * 2.45f + dx * 0.16f, armY + 0.12f, lz0 + rz * 2.45f + dz * 0.16f,
                                          lx0 - rx * 0.20f + dx * 0.16f, armY + 0.12f, lz0 - rz * 0.20f + dz * 0.16f,
                                          0,1,0, 0.62f,0.66f,0.70f);
                }
                const float wireY0 = ly0 + 5.45f, wireY1 = ly1 + 5.45f;
                appendQuadFixedNormal(verts, inds,
                                      lx0 - rx * 0.035f, wireY0, lz0 - rz * 0.035f,
                                      lx0 + rx * 0.035f, wireY0, lz0 + rz * 0.035f,
                                      lx1 + rx * 0.035f, wireY1, lz1 + rz * 0.035f,
                                      lx1 - rx * 0.035f, wireY1, lz1 - rz * 0.035f,
                                      0,1,0, 0.72f,0.68f,0.54f);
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
bool sampleRampY(double x, double z, double& outY) {
    if (x >= kRampMinX && x <= kQuayMinX && z >= -60.0 && z <= 40.0) {
        const double t = std::clamp((x - kRampMinX) / (kQuayMinX - kRampMinX), 0.0, 1.0);
        outY = WorldNoise::lerp(1.2, kQuayY, t);
        return true;
    }
    return false;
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
    buildNetworks();
}

ContinentalTerrainWorld::ContinentalTerrainWorld(bool buildImmediately) {
    if (buildImmediately) {
        buildNetworks();
    }
}

void ContinentalTerrainWorld::buildNetworks() {
    roadNetwork.build(*this);
    railNetwork.build(*this);
}

bool ContinentalTerrainWorld::loadDemFromMemory(const uint8_t* data, size_t len) {
    if (!europeDem.loadFromMemory(data, len)) return false;
    buildNetworks();
    return true;
}

bool ContinentalTerrainWorld::loadDemFromFile(const char* path) {
    if (!europeDem.loadFromFile(path)) return false;
    buildNetworks();
    return true;
}

double ContinentalTerrainWorld::sampleBaseRelief(double x, double z) const {
    double h = 0.0;
    if (europeDem.isLoaded()) {
        // Real Copernicus GLO-30-scale European DEM base elevation + fine rock micro-relief
        h = europeDem.sampleBicubic(x, z);
        const double micro = (WorldNoise::fbm(x * 0.0022, z * 0.0022, 2) - 0.5) * 4.5;
        const double alpineBoost = WorldNoise::smoothstep(200.0, 1200.0, h);
        h += micro * (0.35 + alpineBoost * 1.4);
    } else {
        const double macroHills = (WorldNoise::fbm(x * 0.00028 + 11.3, z * 0.00028 - 4.7, 4) - 0.45) * 75.0;
        const double rolling = (WorldNoise::fbm(x * 0.0014, z * 0.0014, 3) - 0.5) * 18.0;
        h = 16.0 + macroHills + rolling;

        const double metroDist = std::sqrt(x * x + z * z);
        if (metroDist < 1450.0) {
            h = WorldNoise::lerp(h, 14.0, 1.0 - WorldNoise::smoothstep(750.0, 1450.0, metroDist));
        }

        const double alpineMaskX = WorldNoise::smoothstep(2200.0, 4800.0, x);
        const double alpineMaskZ = WorldNoise::smoothstep(2600.0, 5400.0, z);
        double alpineRegion = std::max(alpineMaskX * 0.65, alpineMaskX * alpineMaskZ);
        // Zurich Piedmont glacial valley & Milan Po Valley depression in outer SE Europe
        const double poValleyFade = WorldNoise::smoothstep(14500.0, 21500.0, z);
        const double zurichBasin = std::exp(-((x - 14200.0) * (x - 14200.0) + (z - 12800.0) * (z - 12800.0)) / (2600.0 * 2600.0));
        alpineRegion *= (1.0 - 0.78 * poValleyFade) * (1.0 - 0.65 * zurichBasin);
        if (alpineRegion > 0.001) {
            const double ridged = WorldNoise::ridgedFbm(x * 0.00055 + 3.1, z * 0.00055 + 7.9, 5);
            const double cliffNoise = WorldNoise::ridgedFbm(x * 0.0019, z * 0.0019, 3) * 180.0;
            h += alpineRegion * (420.0 + ridged * 1380.0 + cliffNoise);
        }

        h += peakGauss(x, z, 6800.0, 7800.0, 1450.0, 2800.0 - std::max(h, 500.0));
        h += peakGauss(x, z, 8400.0, 5400.0, 1300.0, 2720.0 - std::max(h, 500.0));
        h += peakGauss(x, z, 5400.0, 8800.0, 1200.0, 2660.0 - std::max(h, 500.0));
        h += peakGauss(x, z, 19500.0, 8800.0, 1800.0, 2680.0 - std::max(h, 500.0));
        h += peakGauss(x, z, 23500.0, 14200.0, 1750.0, 2600.0 - std::max(h, 500.0));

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
    }

    // Apply clean oriented tunnel mountain overhead & narrow approach trenches (ZERO giant craters)
    for (const auto& t : tunnelBridgeManager.tunnels) {
        h = t.applyPortalAndMassifProfile(x, z, h);
    }

    const double coastX = hydrology.coastlineXAtZ(z);
    if (x < coastX) h = 1.5;
    else if (x < coastX + 500.0) h = WorldNoise::lerp(1.5, std::max(h, 2.0), WorldNoise::smoothstep(coastX, coastX + 500.0, x));

    h = HubAirport::applyFlatGrading(x, z, h);
    h = HubSeaport::applyQuayGrading(x, z, h);
    return std::clamp(h, -250.0, 2800.0);
}

double ContinentalTerrainWorld::sampleBasePlusHydrology(double x, double z) const {
    HydroSample hs;
    double h = hydrology.applyTerrainCarving(x, z, sampleBaseRelief(x, z), hs);
    if (hydrology.sampleInlandHydrology(x, z, hs) && !hs.hasInlandWater && hs.bankBlendWeight > 0.5) {
        h = std::max(h, hs.minBankY);
    }
    return h;
}

double ContinentalTerrainWorld::sampleTerrainBeforeRail(double x, double z) const {
    RoadSample rs;
    return roadNetwork.applyRoadbedCarving(x, z, sampleBasePlusHydrology(x, z), rs);
}

double ContinentalTerrainWorld::sampleTerrainHeight(double x, double z) const {
    RailSample railS;
    const double h = railNetwork.applyRailbedGrounding(x, z, sampleTerrainBeforeRail(x, z), railS);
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
    const bool hasValidRefY = std::isfinite(refY) && refY > -1e6;
    const double effectiveRefY = hasValidRefY ? refY : std::max(terrainY + 2.0, 100.0);

    if ((layerMask & GroundLayerMask::TUNNEL) != 0) {
        double td = 0.0;
        float tNorm[3] = {0.0f, 1.0f, 0.0f};
        if (tunnelBridgeManager.sampleTunnelDeckInfo(x, z, effectiveRefY, td, tNorm)) {
            outHit.hit = true; outHit.hitY = td; outHit.surfaceType = SurfaceType::CONCRETE;
            outHit.normalX = tNorm[0]; outHit.normalY = tNorm[1]; outHit.normalZ = tNorm[2];
            outHit.frictionMu = surfaceTypeFriction(SurfaceType::CONCRETE); outHit.inTunnel = true;
            return true;
        }
    }
    if ((layerMask & GroundLayerMask::BRIDGE) != 0) {
        double bd = 0.0;
        float bNorm[3] = {0.0f, 1.0f, 0.0f};
        if (tunnelBridgeManager.sampleBridgeDeckInfo(x, z, effectiveRefY, bd, bNorm)) {
            outHit.hit = true; outHit.hitY = bd; outHit.surfaceType = SurfaceType::ASPHALT_DRY;
            outHit.normalX = bNorm[0]; outHit.normalY = bNorm[1]; outHit.normalZ = bNorm[2];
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
        double rampY = 0.0;
        if (HubSeaport::sampleRampY(x, z, rampY)) {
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
        if (roadNetwork.sampleRoadAt(x, z, rs, true) && rs.onRoadSurface) {
            outHit.hit = true; outHit.hitY = rs.roadDeckY; outHit.surfaceType = rs.surfaceType;
            outHit.normalX = rs.normalX; outHit.normalY = rs.normalY; outHit.normalZ = rs.normalZ;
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
    const int stride = cols + 1;
    const float twoStep = static_cast<float>(2.0 * stepM);
    RoadSample vergeSample;
    HydroSample hydroSample;
    for (int iz = 0; iz <= cols; ++iz) {
        const double wz = cellOriginZ + iz * stepM;
        for (int ix = 0; ix <= cols; ++ix) {
            const double wx = cellOriginX + ix * stepM;
            const int idx = iz * stride + ix;
            const double hL = (ix > 0) ? rawHeights[idx - 1] : sampleTerrainHeight(wx - stepM, wz);
            const double hR = (ix < cols) ? rawHeights[idx + 1] : sampleTerrainHeight(wx + stepM, wz);
            const double hD = (iz > 0) ? rawHeights[idx - stride] : sampleTerrainHeight(wx, wz - stepM);
            const double hU = (iz < cols) ? rawHeights[idx + stride] : sampleTerrainHeight(wx, wz + stepM);
            const float nx = static_cast<float>(hL - hR);
            const float ny = twoStep;
            const float nz = static_cast<float>(hD - hU);
            const float invLen = 1.0f / std::max(1e-5f, std::sqrt(nx * nx + ny * ny + nz * nz));

            const auto crop = FarmlandGenerator::sampleCropParcel(wx, wz);
            float colR = crop.r, colG = crop.g, colB = crop.b;
            float moistureWeight = 0.0f;

            // Blend OSM road-corridor compacted gravel embankments so crops don't slice into road verges
            if (roadNetwork.sampleRoadAt(wx, wz, vergeSample, true) && vergeSample.embankmentBlend > 0.02) {
                const float vw = static_cast<float>(std::clamp(vergeSample.embankmentBlend, 0.0, 1.0));
                colR = colR * (1.0f - vw * 0.72f) + 0.42f * (vw * 0.72f);
                colG = colG * (1.0f - vw * 0.72f) + 0.40f * (vw * 0.72f);
                colB = colB * (1.0f - vw * 0.72f) + 0.36f * (vw * 0.72f);
            }
            // Blend hydrology riparian cobble & damp floodplain banks + wetness hint in vColor.a
            if (hydrology.sampleInlandHydrology(wx, wz, hydroSample) &&
                (hydroSample.hasInlandWater || hydroSample.bankBlendWeight > 0.02)) {
                const float rw = hydroSample.hasInlandWater
                    ? 1.0f
                    : static_cast<float>(std::clamp(hydroSample.bankBlendWeight, 0.0, 1.0));
                const float wetZone = static_cast<float>(std::clamp(1.0 - std::max(0.0, rawHeights[idx] - hydroSample.waterY) / 3.2, 0.0, 1.0));
                colR = colR * (1.0f - rw * 0.78f) + 0.34f * (rw * 0.78f);
                colG = colG * (1.0f - rw * 0.78f) + 0.33f * (rw * 0.78f);
                colB = colB * (1.0f - rw * 0.78f) + 0.28f * (rw * 0.78f);
                moistureWeight = std::max(moistureWeight, rw * (0.35f + 0.65f * wetZone));
            }

            const int base = idx * 10;
            verts[base + 0] = static_cast<float>(wx - cellOriginX);
            verts[base + 1] = static_cast<float>(rawHeights[idx]);
            verts[base + 2] = static_cast<float>(wz - cellOriginZ);
            verts[base + 3] = nx * invLen; verts[base + 4] = ny * invLen; verts[base + 5] = nz * invLen;
            verts[base + 6] = colR; verts[base + 7] = colG; verts[base + 8] = colB; verts[base + 9] = moistureWeight;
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
    const double stepM = 800.0;
    const int cols = 80;
    const int stride = cols + 1;
    const int vCount = stride * stride;
    std::vector<double> rawHeights(vCount);
    for (int iz = 0; iz <= cols; ++iz) {
        const double wz = -32000.0 + iz * stepM;
        for (int ix = 0; ix <= cols; ++ix) {
            const double wx = -32000.0 + ix * stepM;
            rawHeights[iz * stride + ix] = sampleTerrainHeight(wx, wz);
        }
    }
    std::vector<float> verts(vCount * 10);
    const float twoStep = static_cast<float>(2.0 * stepM);
    for (int iz = 0; iz <= cols; ++iz) {
        const double wz = -32000.0 + iz * stepM;
        for (int ix = 0; ix <= cols; ++ix) {
            const double wx = -32000.0 + ix * stepM;
            const int idx = iz * stride + ix;
            const double h = rawHeights[idx];
            const double hL = rawHeights[iz * stride + std::max(0, ix - 1)];
            const double hR = rawHeights[iz * stride + std::min(cols, ix + 1)];
            const double hD = rawHeights[std::max(0, iz - 1) * stride + ix];
            const double hU = rawHeights[std::min(cols, iz + 1) * stride + ix];
            const float nx = static_cast<float>(hL - hR);
            const float ny = twoStep;
            const float nz = static_cast<float>(hD - hU);
            const float invLen = 1.0f / std::max(1e-5f, std::sqrt(nx * nx + ny * ny + nz * nz));
            const auto crop = FarmlandGenerator::sampleCropParcel(wx, wz);
            const int base = idx * 10;
            verts[base + 0] = static_cast<float>(wx);
            verts[base + 1] = static_cast<float>(h);
            verts[base + 2] = static_cast<float>(wz);
            verts[base + 3] = nx * invLen; verts[base + 4] = ny * invLen; verts[base + 5] = nz * invLen;
            verts[base + 6] = crop.r; verts[base + 7] = crop.g; verts[base + 8] = crop.b; verts[base + 9] = 0.0f;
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
    const double radius = std::max(halfX, halfZ) + 3.5;
    RoadSample rs;
    if (roadNetwork.sampleRoadAt(wx, wz, rs)) {
        if (rs.onRoadSurface || rs.inCarveZone || rs.distanceM < (20.0 + radius)) return false;
    }
    RailSample rails;
    if (railNetwork.sampleRailAt(wx, wz, rails)) {
        if (rails.onRailCorridor || rails.distanceM < (10.0 + radius)) return false;
    }
    if (HubAirport::isInsideRunwayPad(wx, wz) || HubAirport::isInsideApronOrTaxiway(wx, wz)) return false;
    if (HubSeaport::isInsideQuay(wx, wz)) return false;

    GroundHit gh;
    if (!sampleGroundSurface(wx, wz, kNoRefY, GroundLayerMask::ALL_WITH_WATER, gh)) return false;
    if (gh.waterDepthM > 0.01f || gh.onBridge || gh.inTunnel || gh.onRunwayOrQuay) return false;

    if (radius > 12.0) {
        const double pad = radius * 0.707;
        const double cx[4] = {wx - pad, wx + pad, wx - pad, wx + pad};
        const double cz[4] = {wz - pad, wz - pad, wz + pad, wz + pad};
        for (int i = 0; i < 4; ++i) {
            if (!sampleGroundSurface(cx[i], cz[i], kNoRefY, GroundLayerMask::ALL_WITH_WATER, gh)) return false;
            if (gh.waterDepthM > 0.01f || gh.onBridge || gh.inTunnel || gh.onRunwayOrQuay) return false;
        }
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
