#include "gwts_spatial.hpp"
#include <algorithm>
#include <cmath>
#include <limits>

namespace gwts {

SpatialGrid::SpatialGrid(int maxColliders)
    : maxColliders_(maxColliders),
      minX_(maxColliders), minY_(maxColliders), minZ_(maxColliders),
      maxX_(maxColliders), maxY_(maxColliders), maxZ_(maxColliders),
      layers_(maxColliders), materials_(maxColliders), visitedStamp_(maxColliders, 0),
      buckets_(kHashBuckets) {}

void SpatialGrid::clear() {
    count_ = 0;
    queryStamp_ = 0;
    for (auto& b : buckets_) b.clear();
    std::fill(visitedStamp_.begin(), visitedStamp_.end(), 0);
}

int SpatialGrid::hashCell(int cx, int cz) {
    uint32_t h = static_cast<uint32_t>(cx) * 73856093u ^ static_cast<uint32_t>(cz) * 19349663u;
    return static_cast<int>(h & (kHashBuckets - 1));
}

int SpatialGrid::addCollider(double minX, double minY, double minZ,
                             double maxX, double maxY, double maxZ,
                             uint32_t layerMask, int32_t materialId) {
    if (count_ >= maxColliders_) return -1;
    const int id = count_++;
    minX_[id] = minX; minY_[id] = minY; minZ_[id] = minZ;
    maxX_[id] = maxX; maxY_[id] = maxY; maxZ_[id] = maxZ;
    layers_[id] = layerMask;
    materials_[id] = materialId;

    const int cMinX = static_cast<int>(std::floor((minX - kWorldMin) / kCoarseCellM));
    const int cMaxX = static_cast<int>(std::floor((maxX - kWorldMin) / kCoarseCellM));
    const int cMinZ = static_cast<int>(std::floor((minZ - kWorldMin) / kCoarseCellM));
    const int cMaxZ = static_cast<int>(std::floor((maxZ - kWorldMin) / kCoarseCellM));
    for (int cz = cMinZ; cz <= cMaxZ; ++cz) {
        for (int cx = cMinX; cx <= cMaxX; ++cx) {
            buckets_[hashCell(cx, cz)].push_back(id);
        }
    }
    return id;
}

void SpatialGrid::testCollider(int id, double ox, double oy, double oz,
                               double invDx, double invDy, double invDz,
                               double /*bestDist*/, RaycastHit& outHit, double& inoutBest) {
    const double x0 = minX_[id], y0 = minY_[id], z0 = minZ_[id];
    const double x1 = maxX_[id], y1 = maxY_[id], z1 = maxZ_[id];

    // Inside-AABB t=0 depenetration normal
    if (ox >= x0 && ox <= x1 && oy >= y0 && oy <= y1 && oz >= z0 && oz <= z1) {
        const double px0 = ox - x0, px1 = x1 - ox;
        const double py0 = oy - y0, py1 = y1 - oy;
        const double pz0 = oz - z0, pz1 = z1 - oz;
        double minPen = px0;
        float nx = -1.0f, ny = 0.0f, nz = 0.0f;
        if (px1 < minPen) { minPen = px1; nx = 1.0f; ny = 0.0f; nz = 0.0f; }
        if (py0 < minPen) { minPen = py0; nx = 0.0f; ny = -1.0f; nz = 0.0f; }
        if (py1 < minPen) { minPen = py1; nx = 0.0f; ny = 1.0f; nz = 0.0f; }
        if (pz0 < minPen) { minPen = pz0; nx = 0.0f; ny = 0.0f; nz = -1.0f; }
        if (pz1 < minPen) { nx = 0.0f; ny = 0.0f; nz = 1.0f; }

        inoutBest = 0.0;
        outHit.hit = true;
        outHit.startedInside = true;
        outHit.distance = 0.0;
        outHit.hitX = ox; outHit.hitY = oy; outHit.hitZ = oz;
        outHit.normalX = nx; outHit.normalY = ny; outHit.normalZ = nz;
        outHit.layerMask = layers_[id];
        outHit.materialId = materials_[id];
        outHit.colliderHandle = id;
        return;
    }

    double tmin = 0.0, tmax = inoutBest;
    float hitNx = 0.0f, hitNy = 0.0f, hitNz = 0.0f;

    auto slab = [&](double minV, double maxV, double oV, double invD, float nX, float nY, float nZ) -> bool {
        if (std::isinf(invD)) {
            return oV >= minV && oV <= maxV;
        }
        double t1 = (minV - oV) * invD;
        double t2 = (maxV - oV) * invD;
        float sign = -1.0f;
        if (t1 > t2) { std::swap(t1, t2); sign = 1.0f; }
        if (t1 > tmin) {
            tmin = t1;
            hitNx = nX * sign; hitNy = nY * sign; hitNz = nZ * sign;
        }
        if (t2 < tmax) tmax = t2;
        return tmin <= tmax;
    };

    if (!slab(x0, x1, ox, invDx, 1.0f, 0.0f, 0.0f)) return;
    if (!slab(y0, y1, oy, invDy, 0.0f, 1.0f, 0.0f)) return;
    if (!slab(z0, z1, oz, invDz, 0.0f, 0.0f, 1.0f)) return;

    if (tmin < inoutBest && tmin >= 0.0) {
        inoutBest = tmin;
        outHit.hit = true;
        outHit.startedInside = false;
        outHit.distance = tmin;
        outHit.hitX = ox; outHit.hitY = oy; outHit.hitZ = oz;
        outHit.normalX = hitNx; outHit.normalY = hitNy; outHit.normalZ = hitNz;
        outHit.layerMask = layers_[id];
        outHit.materialId = materials_[id];
        outHit.colliderHandle = id;
    }
}

bool SpatialGrid::raycast(double ox, double oy, double oz,
                          double dx, double dy, double dz,
                          double maxDist, uint32_t layerFilter,
                          RaycastHit& outHit) {
    outHit.reset();
    const double dirLen = std::sqrt(dx * dx + dy * dy + dz * dz);
    if (dirLen < 1e-8) return false;
    const double ndx = dx / dirLen;
    const double ndy = dy / dirLen;
    const double ndz = dz / dirLen;
    const double invDx = std::abs(ndx) > 1e-12 ? (1.0 / ndx) : std::numeric_limits<double>::infinity();
    const double invDy = std::abs(ndy) > 1e-12 ? (1.0 / ndy) : std::numeric_limits<double>::infinity();
    const double invDz = std::abs(ndz) > 1e-12 ? (1.0 / ndz) : std::numeric_limits<double>::infinity();

    queryStamp_++;
    double bestDist = maxDist;

    // 2D DDA step across 64m coarse buckets
    int cx = static_cast<int>(std::floor((ox - kWorldMin) / kCoarseCellM));
    int cz = static_cast<int>(std::floor((oz - kWorldMin) / kCoarseCellM));
    const double ex = ox + ndx * maxDist;
    const double ez = oz + ndz * maxDist;
    const int endCx = static_cast<int>(std::floor((ex - kWorldMin) / kCoarseCellM));
    const int endCz = static_cast<int>(std::floor((ez - kWorldMin) / kCoarseCellM));

    const int stepX = ndx >= 0.0 ? 1 : -1;
    const int stepZ = ndz >= 0.0 ? 1 : -1;
    const double tDeltaX = std::abs(ndx) > 1e-9 ? (kCoarseCellM / std::abs(ndx)) : 1e30;
    const double tDeltaZ = std::abs(ndz) > 1e-9 ? (kCoarseCellM / std::abs(ndz)) : 1e30;

    const double nextBoundaryX = kWorldMin + (cx + (stepX > 0 ? 1 : 0)) * kCoarseCellM;
    const double nextBoundaryZ = kWorldMin + (cz + (stepZ > 0 ? 1 : 0)) * kCoarseCellM;
    double tMaxX = std::abs(ndx) > 1e-9 ? ((nextBoundaryX - ox) / ndx) : 1e30;
    double tMaxZ = std::abs(ndz) > 1e-9 ? ((nextBoundaryZ - oz) / ndz) : 1e30;

    const int maxSteps = std::abs(endCx - cx) + std::abs(endCz - cz) + 4;
    for (int s = 0; s < maxSteps; ++s) {
        const auto& bucket = buckets_[hashCell(cx, cz)];
        for (int idx : bucket) {
            if (visitedStamp_[idx] == queryStamp_) continue;
            visitedStamp_[idx] = queryStamp_;
            if ((layers_[idx] & layerFilter) == 0) continue;
            testCollider(idx, ox, oy, oz, invDx, invDy, invDz, bestDist, outHit, bestDist);
        }
        if (cx == endCx && cz == endCz) break;
        const double nextT = std::min(tMaxX, tMaxZ);
        if (nextT > bestDist) break;
        if (tMaxX < tMaxZ) {
            tMaxX += tDeltaX;
            cx += stepX;
        } else {
            tMaxZ += tDeltaZ;
            cz += stepZ;
        }
    }

    if (outHit.hit && !outHit.startedInside) {
        outHit.hitX = ox + ndx * outHit.distance;
        outHit.hitY = oy + ndy * outHit.distance;
        outHit.hitZ = oz + ndz * outHit.distance;
    }
    return outHit.hit;
}

} // namespace gwts
