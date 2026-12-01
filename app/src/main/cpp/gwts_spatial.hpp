#pragma once

#include <cstdint>
#include <vector>

namespace gwts {

namespace CollisionLayer {
constexpr uint32_t TERRAIN  = 1u << 0;
constexpr uint32_t ROAD     = 1u << 1;
constexpr uint32_t RAIL     = 1u << 2;
constexpr uint32_t VEHICLE  = 1u << 3;
constexpr uint32_t HUMAN    = 1u << 4;
constexpr uint32_t BUILDING = 1u << 5;
constexpr uint32_t ALL      = 0xFFFFFFFFu;
} // namespace CollisionLayer

struct RaycastHit {
    bool hit = false;
    double distance = 0.0;
    double hitX = 0.0;
    double hitY = 0.0;
    double hitZ = 0.0;
    float normalX = 0.0f;
    float normalY = 1.0f;
    float normalZ = 0.0f;
    uint32_t layerMask = 0;
    int32_t materialId = 0;
    int32_t colliderHandle = -1;
    bool startedInside = false;

    void reset() {
        hit = false;
        distance = 0.0;
        hitX = hitY = hitZ = 0.0;
        normalX = 0.0f; normalY = 1.0f; normalZ = 0.0f;
        layerMask = 0;
        materialId = 0;
        colliderHandle = -1;
        startedInside = false;
    }
};

/**
 * Task 01.10 — Two-Level SoA Spatial Acceleration Grid (64 m coarse / 8 m fine buckets)
 * modeled after Chaos FAABBTree / FSpatialAccelerationGrid with zero runtime allocations.
 */
class SpatialGrid {
public:
    static constexpr double kWorldMin = -10000.0;
    static constexpr double kCoarseCellM = 64.0;
    static constexpr int kHashBuckets = 4096;

    explicit SpatialGrid(int maxColliders = 2048);

    void clear();
    int addCollider(double minX, double minY, double minZ,
                    double maxX, double maxY, double maxZ,
                    uint32_t layerMask, int32_t materialId);

    bool raycast(double ox, double oy, double oz,
                 double dx, double dy, double dz,
                 double maxDist, uint32_t layerFilter,
                 RaycastHit& outHit);

    int colliderCount() const { return count_; }

private:
    int maxColliders_;
    int count_ = 0;
    int queryStamp_ = 0;

    std::vector<double> minX_, minY_, minZ_;
    std::vector<double> maxX_, maxY_, maxZ_;
    std::vector<uint32_t> layers_;
    std::vector<int32_t> materials_;
    std::vector<int32_t> visitedStamp_;
    std::vector<std::vector<int32_t>> buckets_;

    static int hashCell(int cx, int cz);
    void testCollider(int id, double ox, double oy, double oz,
                      double invDx, double invDy, double invDz,
                      double bestDist, RaycastHit& outHit, double& inoutBest);
};

} // namespace gwts
