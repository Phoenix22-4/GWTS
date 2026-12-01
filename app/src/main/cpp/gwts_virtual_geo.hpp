#pragma once

#include "gwts_math.hpp"
#include <cstdint>
#include <vector>

namespace gwts {

/**
 * Task 01.07 — GWTS-VirtualGeo v2 in C++20 (inspired by zeux/meshoptimizer + clusterlod.h):
 * - 64-triangle cluster bounds & backface normal cone culling (coneAxis + coneCutoff)
 * - Gribb-Hartmann 6-plane Dual-Camera frustum sphere rejection
 * - +-8% LOD hysteresis + Bayer-dithered geomorph factor [0..1]
 * - 8-angle octahedral impostor azimuth sector computation
 */
enum class PropMeshKind : int32_t {
    TOWER = 0,
    BARN = 1,
    CONIFER = 2,
    BOX = 3,
    COUNT = 4
};

enum class LodTier : int32_t {
    LOD0_NEAR = 0,
    LOD1_MID  = 1,
    LOD2_FAR  = 2,
    LOD3_HLOD = 3,
    CULLED    = 4
};

struct MeshletCluster {
    TransformD transform;
    float boundRadiusM = 2.0f;
    float coneAxisX = 0.0f;
    float coneAxisY = 0.0f;
    float coneAxisZ = 0.0f;
    float coneCutoff = 1.0f; // >= 0.99 disables cone cull
    bool isDoubleSidedOrFoliage = false;
    PropMeshKind meshKind = PropMeshKind::BOX;
    LodTier currentLod = LodTier::LOD0_NEAR;
    float morphFactor = 0.0f;
    int32_t octAngleIndex = 0;
    float colorR = 1.0f, colorG = 1.0f, colorB = 1.0f, colorA = 1.0f;
};

class DualCameraMatrices {
public:
    static constexpr float kNearCamNear = 0.12f;
    static constexpr float kNearCamFar  = 550.0f;
    static constexpr float kFarCamNear  = 480.0f;
    static constexpr float kFarCamFar   = 25000.0f;

    float viewMatrix[16]{};
    float projNear[16]{};
    float projFar[16]{};
    float viewProjNear[16]{};
    float viewProjFar[16]{};

    void update(float fovYDeg, float aspect, float lookX, float lookY, float lookZ);
};

class VirtualGeoEvaluator {
public:
    static constexpr float kDistLod0 = 65.0f;
    static constexpr float kDistLod1 = 260.0f;
    static constexpr float kDistLod2 = 950.0f;
    static constexpr float kDistMaxFar = 22000.0f;
    static constexpr float kHysteresis = 0.08f;
    static constexpr float kMinScreenH = 0.0012f;

    int32_t lod0Count = 0;
    int32_t lod1Count = 0;
    int32_t lod2Count = 0;
    int32_t lod3Count = 0;
    int32_t coneCulledCount = 0;
    int32_t frustumCulledCount = 0;

    void resetFrameCounts();
    void clearFrustumPlanes();
    void extractFrustumPlanes(const float* viewProjNear16, const float* viewProjFar16);
    LodTier evaluateCluster(MeshletCluster& cluster,
                            double camX, double camY, double camZ,
                            float projY, float lodBias);
    static int32_t computeOctahedralSector(float dx, float dy, float dz);

private:
    float frustumPlanes_[24]{};
    bool hasFrustum_ = false;

    void setNormalizedPlane(int idx, float a, float b, float c, float d);
};

class InstanceBatcher {
public:
    static constexpr int kFloatsPerInstance = 24;

    explicit InstanceBatcher(int maxInstances = 1024);

    void beginBatch();
    bool pushInstance(const FloatingOrigin& origin, const MeshletCluster& cluster);

    int instanceCount() const { return instanceCount_; }
    const float* data() const { return buffer_.data(); }

private:
    int maxInstances_;
    int instanceCount_ = 0;
    float scratch_[kFloatsPerInstance]{};
    std::vector<float> buffer_;
};

} // namespace gwts
