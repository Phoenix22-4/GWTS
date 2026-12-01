#include "gwts_virtual_geo.hpp"
#include <algorithm>
#include <cmath>
#include <cstring>

namespace gwts {

void DualCameraMatrices::update(float fovYDeg, float aspect, float lookX, float lookY, float lookZ) {
    const float safeAspect = std::max(0.1f, aspect);
    Mat4f::setLookAtOrigin(viewMatrix, lookX, lookY, lookZ);
    Mat4f::setPerspective(projNear, fovYDeg, safeAspect, kNearCamNear, kNearCamFar);
    Mat4f::setPerspective(projFar, fovYDeg, safeAspect, kFarCamNear, kFarCamFar);
    Mat4f::multiply(viewProjNear, projNear, viewMatrix);
    Mat4f::multiply(viewProjFar, projFar, viewMatrix);
}

void VirtualGeoEvaluator::resetFrameCounts() {
    lod0Count = lod1Count = lod2Count = lod3Count = 0;
    coneCulledCount = frustumCulledCount = 0;
}

void VirtualGeoEvaluator::clearFrustumPlanes() {
    hasFrustum_ = false;
}

void VirtualGeoEvaluator::setNormalizedPlane(int idx, float a, float b, float c, float d) {
    const float len = std::max(1e-6f, std::sqrt(a * a + b * b + c * c));
    const float inv = 1.0f / len;
    const int base = idx * 4;
    frustumPlanes_[base + 0] = a * inv;
    frustumPlanes_[base + 1] = b * inv;
    frustumPlanes_[base + 2] = c * inv;
    frustumPlanes_[base + 3] = d * inv;
}

void VirtualGeoEvaluator::extractFrustumPlanes(const float* vpNear, const float* vpFar) {
    setNormalizedPlane(0, vpNear[3] + vpNear[0], vpNear[7] + vpNear[4], vpNear[11] + vpNear[8], vpNear[15] + vpNear[12]);
    setNormalizedPlane(1, vpNear[3] - vpNear[0], vpNear[7] - vpNear[4], vpNear[11] - vpNear[8], vpNear[15] - vpNear[12]);
    setNormalizedPlane(2, vpNear[3] + vpNear[1], vpNear[7] + vpNear[5], vpNear[11] + vpNear[9], vpNear[15] + vpNear[13]);
    setNormalizedPlane(3, vpNear[3] - vpNear[1], vpNear[7] - vpNear[5], vpNear[11] - vpNear[9], vpNear[15] - vpNear[13]);
    setNormalizedPlane(4, vpNear[3] + vpNear[2], vpNear[7] + vpNear[6], vpNear[11] + vpNear[10], vpNear[15] + vpNear[14]);
    setNormalizedPlane(5, vpFar[3]  - vpFar[2],  vpFar[7]  - vpFar[6],  vpFar[11]  - vpFar[10],  vpFar[15]  - vpFar[14]);
    hasFrustum_ = true;
}

int32_t VirtualGeoEvaluator::computeOctahedralSector(float dx, float dy, float dz) {
    const float norm = std::abs(dx) + std::abs(dy) + std::abs(dz);
    if (norm < 1e-5f) return 0;
    const float angle = std::atan2(dz, dx);
    const float normalized = (angle + static_cast<float>(kPi)) / (2.0f * static_cast<float>(kPi));
    return std::clamp(static_cast<int32_t>(normalized * 8.0f), 0, 7);
}

LodTier VirtualGeoEvaluator::evaluateCluster(MeshletCluster& cluster,
                                             double camX, double camY, double camZ,
                                             float projY, float lodBias) {
    const float dx = static_cast<float>(cluster.transform.position.x - camX);
    const float dy = static_cast<float>(cluster.transform.position.y - camY);
    const float dz = static_cast<float>(cluster.transform.position.z - camZ);
    const float dist = std::max(0.1f, std::sqrt(dx * dx + dy * dy + dz * dz));

    if (dist > kDistMaxFar) {
        cluster.currentLod = LodTier::CULLED;
        return LodTier::CULLED;
    }

    if (hasFrustum_) {
        const float r = cluster.boundRadiusM;
        for (int p = 0; p < 6; ++p) {
            const int base = p * 4;
            const float signedDist = frustumPlanes_[base + 0] * dx +
                                     frustumPlanes_[base + 1] * dy +
                                     frustumPlanes_[base + 2] * dz +
                                     frustumPlanes_[base + 3];
            if (signedDist < -r) {
                frustumCulledCount++;
                cluster.currentLod = LodTier::CULLED;
                return LodTier::CULLED;
            }
        }
    }

    if (!cluster.isDoubleSidedOrFoliage && cluster.coneCutoff < 0.99f && dist > cluster.boundRadiusM * 1.5f) {
        const float invD = 1.0f / dist;
        const float vDot = (dx * invD) * cluster.coneAxisX +
                           (dy * invD) * cluster.coneAxisY +
                           (dz * invD) * cluster.coneAxisZ;
        if (vDot >= cluster.coneCutoff) {
            coneCulledCount++;
            cluster.currentLod = LodTier::CULLED;
            return LodTier::CULLED;
        }
    }

    const float screenH = (cluster.boundRadiusM * projY) / dist;
    if (screenH < kMinScreenH && dist > kDistLod2) {
        cluster.currentLod = LodTier::CULLED;
        return LodTier::CULLED;
    }

    const float effectiveDist = dist / std::clamp(lodBias, 0.5f, 1.5f);
    const LodTier prev = cluster.currentLod;
    LodTier next = LodTier::LOD0_NEAR;

    switch (prev) {
        case LodTier::LOD0_NEAR:
            next = (effectiveDist > kDistLod0 * (1.0f + kHysteresis) && screenH < 0.08f) ? LodTier::LOD1_MID : LodTier::LOD0_NEAR;
            break;
        case LodTier::LOD1_MID:
            if (effectiveDist < kDistLod0 * (1.0f - kHysteresis) || screenH > 0.10f) next = LodTier::LOD0_NEAR;
            else if (effectiveDist > kDistLod1 * (1.0f + kHysteresis) && screenH < 0.025f) next = LodTier::LOD2_FAR;
            else next = LodTier::LOD1_MID;
            break;
        case LodTier::LOD2_FAR:
            if (effectiveDist < kDistLod1 * (1.0f - kHysteresis)) next = LodTier::LOD1_MID;
            else if (effectiveDist > kDistLod2 * (1.0f + kHysteresis)) next = LodTier::LOD3_HLOD;
            else next = LodTier::LOD2_FAR;
            break;
        case LodTier::LOD3_HLOD:
            next = (effectiveDist < kDistLod2 * (1.0f - kHysteresis)) ? LodTier::LOD2_FAR : LodTier::LOD3_HLOD;
            break;
        case LodTier::CULLED:
            if (effectiveDist <= kDistLod0 || screenH >= 0.08f) next = LodTier::LOD0_NEAR;
            else if (effectiveDist <= kDistLod1 || screenH >= 0.025f) next = LodTier::LOD1_MID;
            else if (effectiveDist <= kDistLod2) next = LodTier::LOD2_FAR;
            else next = LodTier::LOD3_HLOD;
            break;
    }

    switch (next) {
        case LodTier::LOD0_NEAR:
            cluster.morphFactor = std::clamp((effectiveDist - kDistLod0 * 0.85f) / (kDistLod0 * 0.25f), 0.0f, 1.0f);
            lod0Count++;
            break;
        case LodTier::LOD1_MID:
            cluster.morphFactor = std::clamp((effectiveDist - kDistLod1 * 0.85f) / (kDistLod1 * 0.25f), 0.0f, 1.0f);
            lod1Count++;
            break;
        case LodTier::LOD2_FAR:
            cluster.morphFactor = std::clamp((effectiveDist - kDistLod2 * 0.85f) / (kDistLod2 * 0.25f), 0.0f, 1.0f);
            lod2Count++;
            break;
        case LodTier::LOD3_HLOD:
            cluster.octAngleIndex = computeOctahedralSector(dx, dy, dz);
            cluster.morphFactor = 1.0f;
            lod3Count++;
            break;
        case LodTier::CULLED:
            cluster.morphFactor = 0.0f;
            break;
    }

    cluster.currentLod = next;
    return next;
}

InstanceBatcher::InstanceBatcher(int maxInstances)
    : maxInstances_(maxInstances), buffer_(maxInstances * kFloatsPerInstance, 0.0f) {}

void InstanceBatcher::beginBatch() { instanceCount_ = 0; }

bool InstanceBatcher::pushInstance(const FloatingOrigin& origin, const MeshletCluster& cluster) {
    if (instanceCount_ >= maxInstances_) return false;
    origin.buildRelativeModelMatrix(cluster.transform, scratch_);
    scratch_[16] = cluster.colorR;
    scratch_[17] = cluster.colorG;
    scratch_[18] = cluster.colorB;
    scratch_[19] = cluster.colorA;
    scratch_[20] = cluster.morphFactor;
    scratch_[21] = static_cast<float>(cluster.octAngleIndex) / 8.0f;
    scratch_[22] = static_cast<float>(static_cast<int32_t>(cluster.currentLod));
    scratch_[23] = cluster.isDoubleSidedOrFoliage ? 1.0f : 0.0f;

    std::memcpy(&buffer_[instanceCount_ * kFloatsPerInstance], scratch_, sizeof(scratch_));
    instanceCount_++;
    return true;
}

} // namespace gwts
