#include "gwts_rhi_gles3.hpp"
#include <android/log.h>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <thread>

#define GWTS_LOGE(...) __android_log_print(ANDROID_LOG_ERROR, "GwtsCppEngine", __VA_ARGS__)
#define GWTS_LOGI(...) __android_log_print(ANDROID_LOG_INFO, "GwtsCppEngine", __VA_ARGS__)

namespace gwts {

namespace {
int64_t nowNanos() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()
    ).count();
}

struct MeshBuilder {
    std::vector<float> verts;
    std::vector<uint16_t> inds;

    void addTri(float x0, float y0, float z0, float x1, float y1, float z1, float x2, float y2, float z2) {
        const float ax = x1 - x0, ay = y1 - y0, az = z1 - z0;
        const float bx = x2 - x0, by = y2 - y0, bz = z2 - z0;
        float nx = ay * bz - az * by, ny = az * bx - ax * bz, nz = ax * by - ay * bx;
        const float len = std::max(1e-6f, std::sqrt(nx * nx + ny * ny + nz * nz));
        nx /= len; ny /= len; nz /= len;
        const uint16_t base = static_cast<uint16_t>(verts.size() / 6);
        verts.insert(verts.end(), {x0,y0,z0,nx,ny,nz, x1,y1,z1,nx,ny,nz, x2,y2,z2,nx,ny,nz});
        inds.push_back(base); inds.push_back(base + 1); inds.push_back(base + 2);
    }

    void addQuad(float x0, float y0, float z0, float x1, float y1, float z1,
                 float x2, float y2, float z2, float x3, float y3, float z3) {
        addTri(x0,y0,z0, x1,y1,z1, x2,y2,z2);
        addTri(x0,y0,z0, x2,y2,z2, x3,y3,z3);
    }

    void addBox(float xMin, float yMin, float zMin, float xMax, float yMax, float zMax) {
        addQuad(xMin,yMin,zMax, xMax,yMin,zMax, xMax,yMax,zMax, xMin,yMax,zMax);
        addQuad(xMax,yMin,zMin, xMin,yMin,zMin, xMin,yMax,zMin, xMax,yMax,zMin);
        addQuad(xMin,yMax,zMax, xMax,yMax,zMax, xMax,yMax,zMin, xMin,yMax,zMin);
        addQuad(xMin,yMin,zMin, xMax,yMin,zMin, xMax,yMin,zMax, xMin,yMin,zMax);
        addQuad(xMax,yMin,zMax, xMax,yMin,zMin, xMax,yMax,zMin, xMax,yMax,zMax);
        addQuad(xMin,yMin,zMin, xMin,yMin,zMax, xMin,yMax,zMax, xMin,yMax,zMin);
    }

    void addCone(int sides, float baseY, float topY, float radius) {
        const double step = (2.0 * kPi) / sides;
        for (int i = 0; i < sides; ++i) {
            const double a0 = i * step, a1 = (i + 1) * step;
            const float x0 = static_cast<float>(std::cos(a0) * radius);
            const float z0 = static_cast<float>(std::sin(a0) * radius);
            const float x1 = static_cast<float>(std::cos(a1) * radius);
            const float z1 = static_cast<float>(std::sin(a1) * radius);
            addTri(x1, baseY, z1, x0, baseY, z0, 0.0f, topY, 0.0f);
        }
    }
};

struct RichMeshBuilder {
    RichMeshData data;

    void addTri(float x0, float y0, float z0, float x1, float y1, float z1, float x2, float y2, float z2,
                float r, float g, float b, float meta = 0.0f) {
        const float ax = x1 - x0, ay = y1 - y0, az = z1 - z0;
        const float bx = x2 - x0, by = y2 - y0, bz = z2 - z0;
        float nx = ay * bz - az * by, ny = az * bx - ax * bz, nz = ax * by - ay * bx;
        const float len = std::max(1e-6f, std::sqrt(nx * nx + ny * ny + nz * nz));
        nx /= len; ny /= len; nz /= len;
        const int32_t base = data.vertexCount;
        data.vertices10.insert(data.vertices10.end(), {
            x0, y0, z0, nx, ny, nz, r, g, b, meta,
            x1, y1, z1, nx, ny, nz, r, g, b, meta,
            x2, y2, z2, nx, ny, nz, r, g, b, meta
        });
        data.indices.push_back(base);
        data.indices.push_back(base + 1);
        data.indices.push_back(base + 2);
        data.vertexCount += 3;
        data.indexCount += 3;
    }

    void addQuad(float x0, float y0, float z0, float x1, float y1, float z1,
                 float x2, float y2, float z2, float x3, float y3, float z3,
                 float r, float g, float b, float meta = 0.0f) {
        addTri(x0, y0, z0, x1, y1, z1, x2, y2, z2, r, g, b, meta);
        addTri(x0, y0, z0, x2, y2, z2, x3, y3, z3, r, g, b, meta);
    }

    void addBox(float xMin, float yMin, float zMin, float xMax, float yMax, float zMax,
                float r, float g, float b, float meta = 0.0f) {
        addQuad(xMin,yMin,zMax, xMax,yMin,zMax, xMax,yMax,zMax, xMin,yMax,zMax, r, g, b, meta);
        addQuad(xMax,yMin,zMin, xMin,yMin,zMin, xMin,yMax,zMin, xMax,yMax,zMin, r, g, b, meta);
        addQuad(xMin,yMax,zMax, xMax,yMax,zMax, xMax,yMax,zMin, xMin,yMax,zMin, r, g, b, meta);
        addQuad(xMin,yMin,zMin, xMax,yMin,zMin, xMax,yMin,zMax, xMin,yMin,zMax, r, g, b, meta);
        addQuad(xMax,yMin,zMax, xMax,yMin,zMin, xMax,yMax,zMin, xMax,yMax,zMax, r, g, b, meta);
        addQuad(xMin,yMin,zMin, xMin,yMin,zMax, xMin,yMax,zMax, xMin,yMax,zMin, r, g, b, meta);
    }
};

const char* weatherShortName(WeatherPreset p) {
    switch (p) {
        case WeatherPreset::CLEAR: return "CLEAR";
        case WeatherPreset::OVERCAST: return "CLOUDY";
        case WeatherPreset::RAIN: return "RAIN";
        case WeatherPreset::DENSE_FOG: return "FOG";
        case WeatherPreset::ALPINE_SNOW: return "SNOW";
        case WeatherPreset::STORM: return "STORM";
    }
    return "CLEAR";
}

} // namespace

// =========================================================================
// NativeTbdrOffscreenTarget & NativeGpuMesh
// =========================================================================
void NativeTbdrOffscreenTarget::ensureSize(int32_t targetW, int32_t targetH) {
    const int32_t w = std::max(320, targetW);
    const int32_t h = std::max(240, targetH);
    if (fboId != 0 && width == w && height == h) return;
    release();
    width = w; height = h;
    glGenFramebuffers(1, &fboId);
    glGenTextures(1, &colorTexId);
    glGenRenderbuffers(1, &depthRboId);

    glBindTexture(GL_TEXTURE_2D, colorTexId);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, w, h, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);

    glBindRenderbuffer(GL_RENDERBUFFER, depthRboId);
    glRenderbufferStorage(GL_RENDERBUFFER, GL_DEPTH_COMPONENT24, w, h);

    glBindFramebuffer(GL_FRAMEBUFFER, fboId);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, colorTexId, 0);
    glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_RENDERBUFFER, depthRboId);
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    glBindTexture(GL_TEXTURE_2D, 0);
    glBindRenderbuffer(GL_RENDERBUFFER, 0);
}

void NativeTbdrOffscreenTarget::bindForScene() {
    glBindFramebuffer(GL_FRAMEBUFFER, fboId);
    glViewport(0, 0, width, height);
}

void NativeTbdrOffscreenTarget::invalidateDepthAndUnbind() {
    const GLenum att = GL_DEPTH_ATTACHMENT;
    glInvalidateFramebuffer(GL_FRAMEBUFFER, 1, &att);
    invalidateCount++;
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
}

void NativeTbdrOffscreenTarget::release() {
    if (fboId) { glDeleteFramebuffers(1, &fboId); fboId = 0; }
    if (colorTexId) { glDeleteTextures(1, &colorTexId); colorTexId = 0; }
    if (depthRboId) { glDeleteRenderbuffers(1, &depthRboId); depthRboId = 0; }
}

void NativeGpuMesh::uploadIndexedUnitMesh(const float* vertices6, int32_t vertexCount,
                                          const uint16_t* indices, int32_t idxCount, int32_t maxInstances) {
    release();
    indexCount = idxCount;
    triangleCount = idxCount / 3;
    useIntIndices = false;

    glGenVertexArrays(1, &vaoId);
    glGenBuffers(1, &vboId);
    glGenBuffers(1, &iboId);
    if (maxInstances > 0) glGenBuffers(1, &instanceVboId);

    glBindVertexArray(vaoId);
    glBindBuffer(GL_ARRAY_BUFFER, vboId);
    glBufferData(GL_ARRAY_BUFFER, vertexCount * 6 * sizeof(float), vertices6, GL_STATIC_DRAW);

    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, iboId);
    glBufferData(GL_ELEMENT_ARRAY_BUFFER, idxCount * sizeof(uint16_t), indices, GL_STATIC_DRAW);

    const GLsizei stride = 6 * sizeof(float);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, stride, reinterpret_cast<void*>(0));
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, stride, reinterpret_cast<void*>(3 * sizeof(float)));

    if (maxInstances > 0 && instanceVboId) {
        const GLsizei instStride = InstanceBatcher::kFloatsPerInstance * sizeof(float);
        glBindBuffer(GL_ARRAY_BUFFER, instanceVboId);
        glBufferData(GL_ARRAY_BUFFER, maxInstances * instStride, nullptr, GL_DYNAMIC_DRAW);
        for (int loc = 0; loc < 6; ++loc) {
            glEnableVertexAttribArray(2 + loc);
            glVertexAttribPointer(2 + loc, 4, GL_FLOAT, GL_FALSE, instStride, reinterpret_cast<void*>(loc * 16));
            glVertexAttribDivisor(2 + loc, 1);
        }
    }
    glBindVertexArray(0);
    glBindBuffer(GL_ARRAY_BUFFER, 0);
}

void NativeGpuMesh::uploadRichMesh(const RichMeshData& mesh) {
    release();
    if (mesh.empty()) return;
    indexCount = mesh.indexCount;
    triangleCount = mesh.indexCount / 3;
    useIntIndices = true;

    glGenVertexArrays(1, &vaoId);
    glGenBuffers(1, &vboId);
    glGenBuffers(1, &iboId);
    glBindVertexArray(vaoId);

    glBindBuffer(GL_ARRAY_BUFFER, vboId);
    glBufferData(GL_ARRAY_BUFFER, mesh.vertexCount * 10 * sizeof(float), mesh.vertices10.data(), GL_STATIC_DRAW);

    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, iboId);
    glBufferData(GL_ELEMENT_ARRAY_BUFFER, mesh.indexCount * sizeof(int32_t), mesh.indices.data(), GL_STATIC_DRAW);

    const GLsizei stride = 10 * sizeof(float);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, stride, reinterpret_cast<void*>(0));
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, stride, reinterpret_cast<void*>(3 * sizeof(float)));
    glEnableVertexAttribArray(2);
    glVertexAttribPointer(2, 4, GL_FLOAT, GL_FALSE, stride, reinterpret_cast<void*>(6 * sizeof(float)));

    glBindVertexArray(0);
    glBindBuffer(GL_ARRAY_BUFFER, 0);
}

void NativeGpuMesh::updateInstancesAndDraw(const InstanceBatcher& batcher) {
    if (!vaoId || !instanceVboId || batcher.instanceCount() <= 0) return;
    glBindBuffer(GL_ARRAY_BUFFER, instanceVboId);
    glBufferSubData(GL_ARRAY_BUFFER, 0, batcher.instanceCount() * InstanceBatcher::kFloatsPerInstance * sizeof(float), batcher.data());
    glBindVertexArray(vaoId);
    glDrawElementsInstanced(GL_TRIANGLES, indexCount, GL_UNSIGNED_SHORT, nullptr, batcher.instanceCount());
    glBindVertexArray(0);
}

void NativeGpuMesh::drawSingle() const {
    if (!vaoId || indexCount <= 0) return;
    glBindVertexArray(vaoId);
    glDrawElements(GL_TRIANGLES, indexCount, useIntIndices ? GL_UNSIGNED_INT : GL_UNSIGNED_SHORT, nullptr);
    glBindVertexArray(0);
}

void NativeGpuMesh::release() {
    if (vaoId) { glDeleteVertexArrays(1, &vaoId); vaoId = 0; }
    if (vboId) { glDeleteBuffers(1, &vboId); vboId = 0; }
    if (iboId) { glDeleteBuffers(1, &iboId); iboId = 0; }
    if (instanceVboId) { glDeleteBuffers(1, &instanceVboId); instanceVboId = 0; }
    indexCount = triangleCount = 0;
}

void GwtsNativeEngine::CellGpuBundle::release() {
    terrainMesh.release(); hasTerrain = false;
    waterMesh.release(); hasWater = false;
    roadMesh.release(); hasRoad = false;
    railMesh.release(); hasRail = false;
    structMesh.release(); hasStruct = false;
    airportMesh.release(); hasAirport = false;
    seaportMesh.release(); hasSeaport = false;
    buildingMesh.release(); hasBuilding = false;
    foliageMesh.release(); hasFoliage = false;
    powerGridMesh.release(); hasPowerGrid = false;
    furnitureMesh.release(); hasFurniture = false;
    interactiveMesh.release(); hasInteractive = false;
    decalMesh.release(); hasDecal = false;
    cellKey = -1;
}

// =========================================================================
// GwtsNativeEngine
// =========================================================================
GwtsNativeEngine::GwtsNativeEngine() {
    engineLoop_.configure(60, 4);
    playerYawRad_ = std::atan2(std::sin(orbitYawRad_), -std::cos(orbitYawRad_));
    initPlayerPhysicsAt(targetX_, targetY_, targetZ_, playerYawRad_);
    refreshHudLayout();
    worldPartition_.teleportAndBarrier(targetX_, targetZ_, 0);
    refreshCareerJsonCache();
}

GwtsNativeEngine::~GwtsNativeEngine() {
    if (worldInitThread_.joinable()) {
        worldInitThread_.join();
    }
    for (auto& c : cellBundles_) c.release();
    for (auto& m : propMeshes_) m.release();
    playerRigMesh_.release();
    driverRigMesh_.release();
    wheelMesh_.release();
    bayMarkerMesh_.release();
    showroomHouseMesh_.release();
    aiTrainLocoMesh_.release();
    aiTrainCarMesh_.release();
    aiSedanMesh_.release();
    aiTruckMesh_.release();
    aiBusMesh_.release();
    aiMotoMesh_.release();
    aiFerryShipMesh_.release();
    aiCargoShipMesh_.release();
    aiBargeMesh_.release();
    aiAirlinerMesh_.release();
    aiContainerBoxMesh_.release();
    aiCraneFrameMesh_.release();
    aiSpeedCamMesh_.release();
    aiSignalLampMesh_.release();
    fullscreenQuadMesh_.release();
    farContinentMesh_.release();
    tbdrTarget_.release();
    skyLut_.release();
    cloudLayer_.release();
    shadowCsm_.release();
    skyBounceGi_.release();
    weatherEngine_.release();
    wetnessFx_.release();
    sideMirrorRenderer_.release();
    waterfallFx_.release();
    shaderCache_.release();
    slateBatcher_.release();
}

void GwtsNativeEngine::beginAsyncWorldInit(int64_t totalRamMb, std::vector<uint8_t> demBytes) {
    if (worldInitStarted_.exchange(true, std::memory_order_acq_rel)) return;
    totalRamMb_ = totalRamMb;
    worldInitThread_ = std::thread([this, dem = std::move(demBytes)]() mutable {
        const bool demOk = (!dem.empty() && world_.loadDemFromMemory(dem.data(), dem.size()));
        if (!demOk && world_.roadNetwork.segments.empty()) {
            world_.buildNetworks();
        }
        if (worldProps_.empty()) {
            world_.populateGroundedWorldProps(worldProps_);
            urbanBuilder_.buildCityParcels(world_);
            foliageSystem_.populateWorldFoliage(world_);
            powerGrid_.buildGridCorridors(world_);
            streetFurniture_.populateFurniture(world_);
            interactiveProps_.populateWorldProps(world_);
            decalSystem_.populateStaticRoadDecals(world_);

            spatialGrid_.clear();
            for (const auto& p : worldProps_) {
                const double px = p.transform.position.x, py = p.transform.position.y, pz = p.transform.position.z;
                const double hx = p.transform.scaleX * 0.5, hy = p.transform.scaleY * 0.5, hz = p.transform.scaleZ * 0.5;
                spatialGrid_.addCollider(px - hx, py - hy, pz - hz, px + hx, py + hy, pz + hz, CollisionLayer::BUILDING, 1);
            }
            for (const auto& bld : urbanBuilder_.buildings) {
                const double hx = bld.widthX * 0.5, hz = bld.lengthZ * 0.5;
                spatialGrid_.addCollider(bld.originX - hx, bld.foundationY, bld.originZ - hz,
                                         bld.originX + hx, bld.foundationY + bld.heightY, bld.originZ + hz,
                                         CollisionLayer::BUILDING, 2);
            }

            lightCluster_.buildStaticWorldLights(world_);
            world_.buildFarContinentalTerrainMesh(farContinentCpuMesh_);
            GWTS_LOGI("Async European DEM (%dx%d), %.1f km roads, %.1f km rail | Phase 04: %zu bldgs, %zu foliage, %zu pylons, %zu furn, %zu props, %zu decals",
                      world_.europeDem.width(), world_.europeDem.height(),
                      world_.roadNetwork.totalLaneKm, world_.railNetwork.totalTrackKm,
                      urbanBuilder_.buildings.size(), foliageSystem_.instances.size(),
                      powerGrid_.pylons.size(), streetFurniture_.items.size(),
                      interactiveProps_.props.size(), decalSystem_.staticDecals.size());
        }
        worldInitDone_.store(true, std::memory_order_release);
    });
}

void GwtsNativeEngine::buildPropUnitMeshes() {
    MeshBuilder towerB;
    towerB.addBox(-0.50f,-0.50f,-0.50f, 0.50f,-0.22f,0.50f);
    towerB.addBox(-0.42f,-0.22f,-0.42f, 0.42f,0.36f,0.42f);
    towerB.addBox(-0.26f,0.36f,-0.26f, 0.26f,0.50f,0.26f);
    propMeshes_[0].uploadIndexedUnitMesh(towerB.verts.data(), static_cast<int32_t>(towerB.verts.size() / 6), towerB.inds.data(), static_cast<int32_t>(towerB.inds.size()), 1024);

    MeshBuilder barnB;
    barnB.addBox(-0.48f,-0.50f,-0.50f, 0.48f,0.14f,0.50f);
    barnB.addQuad(-0.54f,0.12f,0.52f, 0.0f,0.50f,0.52f, 0.0f,0.50f,-0.52f, -0.54f,0.12f,-0.52f);
    barnB.addQuad(0.0f,0.50f,0.52f, 0.54f,0.12f,0.52f, 0.54f,0.12f,-0.52f, 0.0f,0.50f,-0.52f);
    barnB.addTri(-0.48f,0.14f,0.50f, 0.48f,0.14f,0.50f, 0.0f,0.50f,0.50f);
    barnB.addTri(0.48f,0.14f,-0.50f, -0.48f,0.14f,-0.50f, 0.0f,0.50f,-0.50f);
    propMeshes_[1].uploadIndexedUnitMesh(barnB.verts.data(), static_cast<int32_t>(barnB.verts.size() / 6), barnB.inds.data(), static_cast<int32_t>(barnB.inds.size()), 1024);

    MeshBuilder treeB;
    treeB.addBox(-0.11f,-0.50f,-0.11f, 0.11f,-0.22f,0.11f);
    treeB.addCone(6, -0.26f, 0.12f, 0.50f);
    treeB.addCone(6, -0.02f, 0.34f, 0.39f);
    treeB.addCone(6,  0.20f, 0.50f, 0.26f);
    propMeshes_[2].uploadIndexedUnitMesh(treeB.verts.data(), static_cast<int32_t>(treeB.verts.size() / 6), treeB.inds.data(), static_cast<int32_t>(treeB.inds.size()), 1024);

    MeshBuilder boxB;
    boxB.addBox(-0.50f,-0.50f,-0.50f, 0.50f,0.50f,0.50f);
    propMeshes_[3].uploadIndexedUnitMesh(boxB.verts.data(), static_cast<int32_t>(boxB.verts.size() / 6), boxB.inds.data(), static_cast<int32_t>(boxB.inds.size()), 1024);

    // High-detail cylindrical Wheel + Alloy Rim unit mesh (radius=1.0, Z width=[-0.5, +0.5], spin around Z)
    {
        RichMeshBuilder wb;
        constexpr int kSegs = 20;
        constexpr float kHalfW = 0.50f;
        constexpr float kRimR = 0.56f;
        constexpr float kHubR = 0.22f;
        for (int i = 0; i < kSegs; ++i) {
            const float a0 = (2.0f * 3.14159265f * i) / kSegs;
            const float a1 = (2.0f * 3.14159265f * (i + 1)) / kSegs;
            const float c0 = std::cos(a0), s0 = std::sin(a0);
            const float c1 = std::cos(a1), s1 = std::sin(a1);
            const float trCol = (i % 2 == 0) ? 0.08f : 0.11f;
            // Outer rubber tread band (CCW facing outward)
            wb.addQuad(c0, s0,  kHalfW,  c1, s1,  kHalfW,
                       c1, s1, -kHalfW,  c0, s0, -kHalfW, trCol, trCol + 0.01f, trCol + 0.02f);
            // Left (-Z) and Right (+Z) tire sidewalls (kRimR -> 1.0)
            wb.addQuad(c0 * kRimR, s0 * kRimR, -kHalfW,  c1 * kRimR, s1 * kRimR, -kHalfW,
                       c1,         s1,         -kHalfW,  c0,         s0,         -kHalfW, 0.10f, 0.11f, 0.13f);
            wb.addQuad(c1 * kRimR, s1 * kRimR,  kHalfW,  c0 * kRimR, s0 * kRimR,  kHalfW,
                       c0,         s0,          kHalfW,  c1,         s1,          kHalfW, 0.10f, 0.11f, 0.13f);
            // Left and Right metallic alloy rim inner rings (kHubR -> kRimR)
            const float rimShade = (i % 4 == 0) ? 0.84f : 0.52f;
            wb.addQuad(c0 * kHubR, s0 * kHubR, -kHalfW * 0.94f, c1 * kHubR, s1 * kHubR, -kHalfW * 0.94f,
                       c1 * kRimR, s1 * kRimR, -kHalfW * 0.94f, c0 * kRimR, s0 * kRimR, -kHalfW * 0.94f,
                       rimShade, rimShade + 0.02f, rimShade + 0.05f);
            wb.addQuad(c1 * kHubR, s1 * kHubR,  kHalfW * 0.94f, c0 * kHubR, s0 * kHubR,  kHalfW * 0.94f,
                       c0 * kRimR, s0 * kRimR,  kHalfW * 0.94f, c1 * kRimR, s1 * kRimR,  kHalfW * 0.94f,
                       rimShade, rimShade + 0.02f, rimShade + 0.05f);
        }
        // Center axle lug cap protruding slightly past sidewalls
        wb.addBox(-0.20f, -0.20f, -kHalfW * 1.04f, 0.20f, 0.20f, kHalfW * 1.04f, 0.72f, 0.76f, 0.82f);
        wheelMesh_.uploadRichMesh(wb.data);
    }

    // Highlighted 3D HQ Pickup / Destination Bay Marker (chevron frame + corner light bollards)
    {
        RichMeshBuilder bm;
        // Glowing emerald/amber floor frame strips sitting just above road (0.04..0.11m)
        bm.addBox(-5.6f, 0.03f, -2.8f,  5.6f, 0.11f, -2.4f, 0.16f, 0.92f, 0.44f);
        bm.addBox(-5.6f, 0.03f,  2.4f,  5.6f, 0.11f,  2.8f, 0.16f, 0.92f, 0.44f);
        bm.addBox(-5.6f, 0.03f, -2.4f, -5.2f, 0.11f,  2.4f, 0.16f, 0.92f, 0.44f);
        bm.addBox( 5.2f, 0.03f, -2.4f,  5.6f, 0.11f,  2.4f, 0.98f, 0.68f, 0.16f);
        // Center loading bay pad stripes
        bm.addBox(-3.6f, 0.02f, -1.8f,  3.6f, 0.06f,  1.8f, 0.10f, 0.32f, 0.22f);
        // 4 Illuminated safety bollards at bay corners
        const float bx[2] = {-5.4f, 5.4f};
        const float bz[2] = {-2.6f, 2.6f};
        for (float x : bx) {
            for (float z : bz) {
                bm.addBox(x - 0.14f, 0.05f, z - 0.14f, x + 0.14f, 1.10f, z + 0.14f, 0.18f, 0.22f, 0.28f);
                bm.addBox(x - 0.17f, 1.10f, z - 0.17f, x + 0.17f, 1.48f, z + 0.17f, 0.24f, 0.96f, 0.52f);
            }
        }
        bayMarkerMesh_.uploadRichMesh(bm.data);
    }

    // Autonomous AI European Freight Locomotive + Container Wagon meshes (Y=0 sits on rail crown)
    {
        RichMeshBuilder lb;
        lb.addBox(-9.20f, 0.75f, -1.46f,  9.20f, 3.85f,  1.46f, 0.84f, 0.14f, 0.16f); // Vectron Red body
        lb.addBox(-9.10f, 2.25f, -1.48f,  9.10f, 2.62f,  1.48f, 0.95f, 0.96f, 0.98f); // White stripe
        lb.addBox( 9.00f, 2.38f, -1.24f,  9.26f, 3.30f,  1.24f, 0.10f, 0.18f, 0.28f); // Front cab glass
        lb.addBox(-9.26f, 2.38f, -1.24f, -9.00f, 3.30f,  1.24f, 0.10f, 0.18f, 0.28f); // Rear cab glass
        lb.addBox(-4.10f, 3.85f, -0.72f, -2.30f, 4.45f,  0.72f, 0.62f, 0.66f, 0.72f); // Pantograph
        lb.addBox(-7.40f, 0.00f, -1.08f, -4.00f, 0.85f,  1.08f, 0.12f, 0.14f, 0.16f); // Rear bogie
        lb.addBox( 4.00f, 0.00f, -1.08f,  7.40f, 0.85f,  1.08f, 0.12f, 0.14f, 0.16f); // Front bogie
        aiTrainLocoMesh_.uploadRichMesh(lb.data);

        RichMeshBuilder cb;
        cb.addBox(-8.00f, 0.72f, -1.40f,  8.00f, 1.05f,  1.40f, 0.20f, 0.22f, 0.26f); // Flatcar frame
        cb.addBox(-7.60f, 1.05f, -1.32f, -0.15f, 3.55f,  1.32f, 0.14f, 0.44f, 0.80f); // Blue ISO container
        cb.addBox( 0.15f, 1.05f, -1.32f,  7.60f, 3.55f,  1.32f, 0.92f, 0.46f, 0.12f); // Amber ISO container
        cb.addBox(-6.60f, 0.00f, -1.05f, -4.10f, 0.76f,  1.05f, 0.12f, 0.14f, 0.16f); // Bogie R
        cb.addBox( 4.10f, 0.00f, -1.05f,  6.60f, 0.76f,  1.05f, 0.12f, 0.14f, 0.16f); // Bogie F
        aiTrainCarMesh_.uploadRichMesh(cb.data);
    }

    // 3D Open-Bay European Garage / Workshop Hangar for Home Hub & Showroom
    {
        RichMeshBuilder gh;
        // Concrete workshop slab & raised service apron (sits flush below vehicle tires)
        gh.addBox(-17.5f, -0.30f, -17.5f,  17.5f, 0.01f,  15.5f, 0.20f, 0.22f, 0.25f);
        gh.addBox( -7.2f,  0.01f,  -3.4f,   7.2f, 0.03f,   3.4f, 0.15f, 0.17f, 0.20f);
        // Yellow/amber workshop hazard border strips around center service bay
        gh.addBox( -7.5f,  0.02f,  -3.6f,   7.5f, 0.045f, -3.3f, 0.94f, 0.68f, 0.14f);
        gh.addBox( -7.5f,  0.02f,   3.3f,   7.5f, 0.045f,  3.6f, 0.94f, 0.68f, 0.14f);
        gh.addBox( -7.5f,  0.02f,  -3.3f,  -7.2f, 0.045f,  3.3f, 0.94f, 0.68f, 0.14f);
        gh.addBox(  7.2f,  0.02f,  -3.3f,   7.5f, 0.045f,  3.3f, 0.94f, 0.68f, 0.14f);

        // Rear Garage Workshop Wall (placed at z=-16.8 so orbiting radius <=14.5m never clips)
        gh.addBox(-16.8f, 0.00f, -17.2f,  16.8f, 8.80f, -16.4f, 0.26f, 0.29f, 0.34f);
        // Orange corporate stripe & backlit upper workshop windows along rear wall
        gh.addBox(-16.6f, 1.40f, -16.4f,  16.6f, 1.85f, -16.28f, 0.92f, 0.56f, 0.14f);
        for (int w = -2; w <= 2; ++w) {
            const float wx = static_cast<float>(w) * 5.6f;
            gh.addBox(wx - 2.1f, 4.40f, -16.42f, wx + 2.1f, 7.20f, -16.25f, 0.62f, 0.84f, 0.98f);
        }
        // Rear tool cabinets, diagnostics bench & oil drums along rear wall
        gh.addBox(-12.0f, 0.02f, -16.3f, -5.2f, 1.35f, -15.3f, 0.78f, 0.16f, 0.16f);
        gh.addBox( -3.5f, 0.02f, -16.3f,  3.5f, 2.20f, -15.2f, 0.14f, 0.38f, 0.68f);
        gh.addBox(  5.4f, 0.02f, -16.3f, 11.8f, 1.35f, -15.3f, 0.78f, 0.16f, 0.16f);

        // Steel I-Beam columns along far perimeter corners (unobstructed camera sightlines)
        const float colX[3] = {-16.0f, 0.0f, 16.0f};
        for (float cx : colX) {
            gh.addBox(cx - 0.35f, 0.00f, -16.4f, cx + 0.35f, 9.20f, -15.7f, 0.16f, 0.20f, 0.26f);
            if (cx != 0.0f) {
                gh.addBox(cx - 0.35f, 0.00f,  13.8f, cx + 0.35f, 9.20f,  14.5f, 0.16f, 0.20f, 0.26f);
            }
        }
        // High overhead roof trusses & warm LED workshop light bars (at y = 9.0..10.6m)
        for (int t = -2; t <= 2; ++t) {
            const float tz = static_cast<float>(t) * 6.8f;
            gh.addBox(-16.2f, 9.00f, tz - 0.25f, 16.2f, 9.45f, tz + 0.25f, 0.18f, 0.22f, 0.28f);
            gh.addBox( -6.0f, 8.88f, tz - 0.18f,  6.0f, 9.02f, tz + 0.18f, 0.98f, 0.95f, 0.88f);
        }
        gh.addBox(-16.2f, 9.20f, -16.4f, -15.7f, 9.70f, 14.5f, 0.18f, 0.22f, 0.28f);
        gh.addBox( 15.7f, 9.20f, -16.4f,  16.2f, 9.70f, 14.5f, 0.18f, 0.22f, 0.28f);
        showroomHouseMesh_.uploadRichMesh(gh.data);
    }

    // Articulated On-Foot European Trucker Character Mesh (0..1.78m height, facing +X)
    {
        RichMeshBuilder db;
        // Boots (y = 0.00 .. 0.15)
        db.addBox(-0.10f, 0.00f, -0.18f,  0.17f, 0.14f, -0.04f, 0.12f, 0.11f, 0.10f);
        db.addBox(-0.10f, 0.00f,  0.04f,  0.17f, 0.14f,  0.18f, 0.12f, 0.11f, 0.10f);
        // Denim Trousers (y = 0.14 .. 0.86)
        db.addBox(-0.08f, 0.14f, -0.17f,  0.08f, 0.86f, -0.03f, 0.15f, 0.26f, 0.46f);
        db.addBox(-0.08f, 0.14f,  0.03f,  0.08f, 0.86f,  0.17f, 0.15f, 0.26f, 0.46f);
        // High-Vis Safety Vest & Work Jacket Torso (y = 0.86 .. 1.44)
        db.addBox(-0.13f, 0.86f, -0.22f,  0.13f, 1.44f,  0.22f, 0.12f, 0.18f, 0.28f);
        db.addBox(-0.14f, 0.90f, -0.21f,  0.14f, 1.38f,  0.21f, 0.96f, 0.56f, 0.10f);
        db.addBox(-0.145f, 1.04f, -0.215f, 0.145f, 1.11f, 0.215f, 0.90f, 0.94f, 0.96f);
        // Sleeved Arms + Hands (y = 0.88 .. 1.42)
        db.addBox(-0.06f, 0.92f, -0.32f,  0.07f, 1.41f, -0.22f, 0.14f, 0.22f, 0.34f);
        db.addBox(-0.06f, 0.92f,  0.22f,  0.07f, 1.41f,  0.32f, 0.14f, 0.22f, 0.34f);
        db.addBox(-0.05f, 0.84f, -0.31f,  0.06f, 0.92f, -0.23f, 0.86f, 0.68f, 0.54f);
        db.addBox(-0.05f, 0.84f,  0.23f,  0.06f, 0.92f,  0.31f, 0.86f, 0.68f, 0.54f);
        // Head + Eurotrans Cap (y = 1.44 .. 1.78)
        db.addBox(-0.06f, 1.44f, -0.06f,  0.06f, 1.50f,  0.06f, 0.84f, 0.65f, 0.51f);
        db.addBox(-0.10f, 1.50f, -0.11f,  0.11f, 1.70f,  0.11f, 0.88f, 0.70f, 0.56f);
        db.addBox(-0.11f, 1.67f, -0.115f, 0.12f, 1.78f,  0.115f, 0.14f, 0.44f, 0.82f);
        db.addBox( 0.11f, 1.67f, -0.10f,  0.21f, 1.70f,  0.10f, 0.12f, 0.36f, 0.70f);
        playerSkinRig_.initArchetype(0, true);
        for (int ci = 0; ci < 4; ++ci) {
            crowdSkinRigs_[ci].initArchetype(ci, ci == 0);
        }
        playerSkinRig_.evaluateBonePalette(CharacterAnimState::IDLE, 0.0f, 0.0f, nullptr);
        RichMeshData skData;
        playerSkinRig_.buildSkinnedRichMesh(false, false, skData);
        driverRigMesh_.uploadRichMesh(skData);

        CharacterSkinRig lod1Rig;
        lod1Rig.initArchetype(1, false);
        lod1Rig.evaluateBonePalette(CharacterAnimState::WALK, 0.25f, 1.6f, nullptr);
        RichMeshData lod1Data;
        lod1Rig.buildSkinnedRichMesh(false, false, lod1Data);
        pedLod1Mesh_.uploadRichMesh(lod1Data);

        const RichMeshData aiDriverBust = GwtsAiDriverVisuals::buildSeatedDriverBustMesh(0, false);
        aiDriverMesh_.uploadRichMesh(aiDriverBust);
    }

    // Phase 08 Autonomous World Simulation Procedural Meshes (Road AI, Maritime Fleet, Airliners, Cranes, Radar)
    {
        RichMeshBuilder sd;
        sd.addBox(-2.35f, 0.28f, -0.90f,  2.35f, 0.92f,  0.90f, 0.22f, 0.34f, 0.56f);
        sd.addBox(-1.25f, 0.92f, -0.78f,  0.95f, 1.44f,  0.78f, 0.26f, 0.40f, 0.64f);
        sd.addBox( 0.85f, 0.94f, -0.72f,  1.28f, 1.38f,  0.72f, 0.12f, 0.20f, 0.30f);
        sd.addBox(-1.75f, 0.00f, -0.94f, -1.05f, 0.68f, -0.68f, 0.10f, 0.11f, 0.12f);
        sd.addBox(-1.75f, 0.00f,  0.68f, -1.05f, 0.68f,  0.94f, 0.10f, 0.11f, 0.12f);
        sd.addBox( 1.05f, 0.00f, -0.94f,  1.75f, 0.68f, -0.68f, 0.10f, 0.11f, 0.12f);
        sd.addBox( 1.05f, 0.00f,  0.68f,  1.75f, 0.68f,  0.94f, 0.10f, 0.11f, 0.12f);
        aiSedanMesh_.uploadRichMesh(sd.data);

        RichMeshBuilder tk;
        tk.addBox(-5.80f, 0.58f, -1.18f,  5.60f, 1.02f,  1.18f, 0.14f, 0.16f, 0.20f);
        tk.addBox( 2.80f, 1.02f, -1.22f,  5.70f, 3.25f,  1.22f, 0.82f, 0.28f, 0.14f); // COE Cab
        tk.addBox( 5.58f, 1.90f, -1.08f,  5.74f, 2.90f,  1.08f, 0.10f, 0.20f, 0.30f); // Windshield
        tk.addBox(-5.85f, 1.05f, -1.24f,  2.45f, 3.65f,  1.24f, 0.88f, 0.90f, 0.94f); // Cargo box
        tk.addBox(-5.87f, 1.85f, -1.26f,  2.47f, 2.25f,  1.26f, 0.16f, 0.44f, 0.78f); // Stripe
        tk.addBox(-4.80f, 0.00f, -1.24f, -2.80f, 1.00f,  1.24f, 0.11f, 0.12f, 0.13f);
        tk.addBox( 3.60f, 0.00f, -1.24f,  4.80f, 1.00f,  1.24f, 0.11f, 0.12f, 0.13f);
        aiTruckMesh_.uploadRichMesh(tk.data);

        RichMeshBuilder bs;
        bs.addBox(-5.80f, 0.44f, -1.22f,  5.80f, 3.10f,  1.22f, 0.90f, 0.68f, 0.16f);
        bs.addBox(-5.60f, 1.45f, -1.24f,  5.75f, 2.52f,  1.24f, 0.10f, 0.18f, 0.28f);
        bs.addBox(-4.30f, 0.00f, -1.20f, -2.90f, 0.92f,  1.20f, 0.11f, 0.12f, 0.13f);
        bs.addBox( 2.90f, 0.00f, -1.20f,  4.30f, 0.92f,  1.20f, 0.11f, 0.12f, 0.13f);
        aiBusMesh_.uploadRichMesh(bs.data);

        RichMeshBuilder mt;
        mt.addBox(-0.92f, 0.36f, -0.22f,  0.82f, 1.04f,  0.22f, 0.84f, 0.18f, 0.16f);
        mt.addBox(-0.20f, 0.96f, -0.18f,  0.20f, 1.62f,  0.18f, 0.18f, 0.24f, 0.34f); // Rider torso
        mt.addBox(-0.12f, 1.62f, -0.14f,  0.14f, 1.88f,  0.14f, 0.92f, 0.94f, 0.96f); // Helmet
        mt.addBox(-0.95f, 0.00f, -0.12f, -0.42f, 0.62f,  0.12f, 0.10f, 0.11f, 0.12f);
        mt.addBox( 0.42f, 0.00f, -0.12f,  0.95f, 0.62f,  0.12f, 0.10f, 0.11f, 0.12f);
        aiMotoMesh_.uploadRichMesh(mt.data);

        RichMeshBuilder fr;
        fr.addBox(-31.0f, -1.2f, -8.4f, 31.0f, 2.55f,  8.4f, 0.14f, 0.26f, 0.48f); // Ro-Ro Steel hull + drive deck
        fr.addBox(-24.0f, 5.8f, -7.8f, 22.0f, 10.6f,  7.8f, 0.94f, 0.95f, 0.97f); // Upper cabin above truck clearance (2.55..5.8m clear!)
        fr.addBox( -3.0f, 10.6f,-7.2f, 14.0f, 14.4f,  7.2f, 0.92f, 0.94f, 0.98f); // Bridge
        fr.addBox( 12.0f, 11.4f,-6.8f, 14.2f, 13.6f,  6.8f, 0.12f, 0.24f, 0.36f); // Bridge glass
        fr.addBox(-31.2f, 2.55f, -8.4f, 31.2f, 3.65f, -7.9f, 0.90f, 0.52f, 0.14f); // Port deck gunwale
        fr.addBox(-31.2f, 2.55f,  7.9f, 31.2f, 3.65f,  8.4f, 0.90f, 0.52f, 0.14f); // Stbd deck gunwale
        fr.addBox(-35.5f, 2.35f, -5.6f,-30.8f, 2.75f,  5.6f, 0.86f, 0.50f, 0.14f); // Stern ramp flap
        aiFerryShipMesh_.uploadRichMesh(fr.data);

        RichMeshBuilder cs;
        cs.addBox(-56.0f, -2.0f, -14.0f, 56.0f, 5.2f,  14.0f, 0.22f, 0.26f, 0.30f);
        cs.addBox(-48.0f,  5.2f, -12.0f,-36.0f, 17.5f, 12.0f, 0.94f, 0.95f, 0.97f); // Aft bridge tower
        cs.addBox(-32.0f,  5.2f, -12.2f, 44.0f, 13.8f, 12.2f, 0.16f, 0.44f, 0.72f); // Container stacks
        aiCargoShipMesh_.uploadRichMesh(cs.data);

        RichMeshBuilder bg;
        bg.addBox(-19.0f, -0.8f, -5.4f, 19.0f, 2.1f, 5.4f, 0.28f, 0.22f, 0.18f);
        bg.addBox(-13.0f,  2.1f, -4.4f, 13.0f, 3.6f, 4.4f, 0.56f, 0.46f, 0.32f);
        bg.addBox(-18.0f,  2.1f, -3.2f,-14.0f, 5.2f, 3.2f, 0.90f, 0.92f, 0.94f);
        aiBargeMesh_.uploadRichMesh(bg.data);

        RichMeshBuilder pl;
        pl.addBox(-16.0f, 1.35f, -1.65f, 16.5f, 4.45f,  1.65f, 0.95f, 0.96f, 0.98f); // Fuselage
        pl.addBox(-2.20f, 2.00f,-16.80f,  3.60f, 2.45f, 16.80f, 0.86f, 0.88f, 0.92f); // Swept wings
        pl.addBox(-15.8f, 4.20f, -0.25f,-12.0f, 9.60f,  0.25f, 0.14f, 0.42f, 0.82f); // Tail fin
        pl.addBox(-15.5f, 3.60f, -5.20f,-13.0f, 3.90f,  5.20f, 0.86f, 0.88f, 0.92f); // Horizontal stab
        pl.addBox( 0.40f, 1.00f, -6.20f,  4.20f, 2.05f, -4.80f, 0.28f, 0.32f, 0.38f); // Engine L
        pl.addBox( 0.40f, 1.00f,  4.80f,  4.20f, 2.05f,  6.20f, 0.28f, 0.32f, 0.38f); // Engine R
        aiAirlinerMesh_.uploadRichMesh(pl.data);

        RichMeshBuilder ib;
        ib.addBox(-6.10f, 0.0f, -1.25f, 6.10f, 2.60f, 1.25f, 0.90f, 0.42f, 0.14f);
        aiContainerBoxMesh_.uploadRichMesh(ib.data);

        RichMeshBuilder cr;
        cr.addBox(-2.2f, 0.0f, -8.5f,  2.2f, 22.5f, -6.5f, 0.92f, 0.62f, 0.12f); // Leg L
        cr.addBox(-2.2f, 0.0f,  6.5f,  2.2f, 22.5f,  8.5f, 0.92f, 0.62f, 0.12f); // Leg R
        cr.addBox(-26.0f, 21.0f,-7.8f, 18.0f, 23.2f, 7.8f, 0.94f, 0.66f, 0.14f); // Overhead crane boom
        cr.addBox(-2.8f, 10.0f,-6.8f,  2.8f, 13.2f, 6.8f, 0.96f, 0.96f, 0.98f); // Operator cabin
        aiCraneFrameMesh_.uploadRichMesh(cr.data);

        RichMeshBuilder sc;
        sc.addBox(-0.22f, 0.0f, -0.22f, 0.22f, 3.80f, 0.22f, 0.42f, 0.46f, 0.52f);
        sc.addBox(-0.45f, 3.55f,-0.45f, 0.45f, 4.35f, 0.45f, 0.18f, 0.22f, 0.28f);
        sc.addBox( 0.42f, 3.70f,-0.32f, 0.48f, 4.20f, 0.32f, 0.98f, 0.96f, 0.88f); // Radar flash aperture
        aiSpeedCamMesh_.uploadRichMesh(sc.data);

        RichMeshBuilder lp;
        lp.addBox(-0.18f, -0.18f, -0.18f, 0.18f, 0.18f, 0.18f, 1.0f, 0.35f, 0.12f);
        aiSignalLampMesh_.uploadRichMesh(lp.data);
    }

    rebuildPlayerVehicleMesh(activeVehicleClass_);

    const float fsVerts[] = {
        -1.0f,-1.0f,0.0f, 0.0f,0.0f,1.0f,
         1.0f,-1.0f,0.0f, 1.0f,0.0f,1.0f,
         1.0f, 1.0f,0.0f, 1.0f,1.0f,1.0f,
        -1.0f, 1.0f,0.0f, 0.0f,1.0f,1.0f
    };
    const uint16_t fsInds[] = {0, 1, 2, 0, 2, 3};
    fullscreenQuadMesh_.uploadIndexedUnitMesh(fsVerts, 4, fsInds, 6, 0);
}

const char* GwtsNativeEngine::fleetClassShortName(FleetVehicleClass cls) {
    switch (cls) {
        case FleetVehicleClass::SEMI_TRUCK:      return "TRUCK";
        case FleetVehicleClass::BOX_TRAILER:     return "TRAILER";
        case FleetVehicleClass::DELIVERY_VAN:    return "VAN";
        case FleetVehicleClass::MINIVAN:         return "MINIVAN";
        case FleetVehicleClass::EXECUTIVE_SEDAN: return "SEDAN";
        case FleetVehicleClass::CITY_BUS:        return "BUS";
        case FleetVehicleClass::MOTORCYCLE:      return "MOTO";
        case FleetVehicleClass::RAIL_TRAIN:      return "TRAIN";
        case FleetVehicleClass::FERRY_SHIP:      return "FERRY";
        case FleetVehicleClass::AIRPLANE:        return "PLANE";
    }
    return "TRUCK";
}

void GwtsNativeEngine::rebuildPlayerVehicleMesh(FleetVehicleClass cls) {
    RichMeshBuilder rig;

    switch (cls) {
        case FleetVehicleClass::DELIVERY_VAN: {
            rig.addBox(-2.90f, 0.42f, -0.98f,  2.85f, 2.48f,  0.98f, 0.92f, 0.94f, 0.96f);
            rig.addBox( 2.25f, 1.38f, -0.88f,  2.90f, 2.24f,  0.88f, 0.12f, 0.22f, 0.34f); // Windshield
            rig.addBox( 2.86f, 0.65f, -0.92f,  2.95f, 0.92f, -0.64f, 1.00f, 0.96f, 0.82f);
            rig.addBox( 2.86f, 0.65f,  0.64f,  2.95f, 0.92f,  0.92f, 1.00f, 0.96f, 0.82f);
            rig.addBox(-2.92f, 1.15f, -1.00f,  2.20f, 1.38f,  1.00f, 0.14f, 0.46f, 0.84f); // Blue fleet stripe
            break;
        }
        case FleetVehicleClass::MINIVAN: {
            rig.addBox(-2.40f, 0.38f, -0.92f,  2.35f, 1.35f,  0.92f, 0.28f, 0.36f, 0.48f);
            rig.addBox(-2.15f, 1.35f, -0.82f,  1.60f, 1.88f,  0.82f, 0.32f, 0.42f, 0.56f);
            rig.addBox( 1.55f, 1.35f, -0.78f,  1.95f, 1.80f,  0.78f, 0.12f, 0.22f, 0.34f);
            break;
        }
        case FleetVehicleClass::EXECUTIVE_SEDAN: {
            rig.addBox(-2.45f, 0.36f, -0.90f,  2.45f, 0.94f,  0.90f, 0.16f, 0.20f, 0.28f); // Metallic slate body
            rig.addBox(-1.35f, 0.94f, -0.78f,  0.95f, 1.44f,  0.78f, 0.18f, 0.22f, 0.30f); // Cabin roof
            rig.addBox( 0.88f, 0.96f, -0.72f,  1.25f, 1.38f,  0.72f, 0.10f, 0.20f, 0.32f); // Windshield
            rig.addBox( 2.40f, 0.52f, -0.86f,  2.48f, 0.72f, -0.56f, 0.96f, 0.98f, 1.00f); // LED matrix L
            rig.addBox( 2.40f, 0.52f,  0.56f,  2.48f, 0.72f,  0.86f, 0.96f, 0.98f, 1.00f); // LED matrix R
            break;
        }
        case FleetVehicleClass::CITY_BUS: {
            rig.addBox(-5.95f, 0.48f, -1.24f,  5.95f, 3.12f,  1.24f, 0.90f, 0.72f, 0.16f); // Yellow/amber city coach
            rig.addBox(-5.80f, 1.45f, -1.26f,  5.85f, 2.55f,  1.26f, 0.10f, 0.18f, 0.28f); // Panoramic windows
            rig.addBox( 5.88f, 2.60f, -0.85f,  6.00f, 2.95f,  0.85f, 0.98f, 0.52f, 0.12f); // LED destination board
            break;
        }
        case FleetVehicleClass::MOTORCYCLE: {
            rig.addBox(-0.92f, 0.48f, -0.18f,  0.72f, 1.04f,  0.18f, 0.86f, 0.16f, 0.16f); // Sport-tourer fairing
            rig.addBox(-0.85f, 0.56f, -0.44f, -0.35f, 0.95f, -0.20f, 0.14f, 0.16f, 0.20f); // Left pannier
            rig.addBox(-0.85f, 0.56f,  0.20f, -0.35f, 0.95f,  0.44f, 0.14f, 0.16f, 0.20f); // Right pannier
            rig.addBox( 0.35f, 0.96f, -0.38f,  0.52f, 1.12f,  0.38f, 0.20f, 0.22f, 0.25f); // Handlebars
            rig.addBox( 0.62f, 0.31f, -0.10f,  0.80f, 0.96f,  0.10f, 0.68f, 0.72f, 0.76f); // Front fork
            rig.addBox(-0.78f, 0.31f, -0.11f, -0.25f, 0.56f,  0.11f, 0.22f, 0.24f, 0.28f); // Rear swingarm
            break;
        }
        case FleetVehicleClass::RAIL_TRAIN: {
            rig.addBox(-9.60f, 0.72f, -1.46f,  9.60f, 3.85f,  1.46f, 0.82f, 0.14f, 0.16f); // Euro Cargo Red Loco
            rig.addBox(-9.50f, 2.25f, -1.48f,  9.50f, 2.65f,  1.48f, 0.94f, 0.94f, 0.96f); // Crisp rail stripe
            rig.addBox( 9.40f, 2.40f, -1.25f,  9.65f, 3.30f,  1.25f, 0.10f, 0.18f, 0.28f); // Cab windshield
            rig.addBox(-4.20f, 3.85f, -0.75f, -2.40f, 4.45f,  0.75f, 0.58f, 0.62f, 0.68f); // Pantograph
            rig.addBox(-7.50f, 0.00f, -1.10f, -4.10f, 0.90f,  1.10f, 0.12f, 0.14f, 0.16f); // Rear bogie
            rig.addBox( 4.10f, 0.00f, -1.10f,  7.50f, 0.90f,  1.10f, 0.12f, 0.14f, 0.16f); // Front bogie
            break;
        }
        case FleetVehicleClass::FERRY_SHIP: {
            rig.addBox(-38.0f, 0.00f, -8.50f, 38.0f, 6.20f,  8.50f, 0.14f, 0.24f, 0.44f); // Ro-Ro Steel Hull
            rig.addBox(-30.0f, 6.20f, -7.80f, 26.0f, 11.40f, 7.80f, 0.92f, 0.94f, 0.96f); // Superstructure
            rig.addBox( 10.0f, 11.40f,-7.20f, 20.0f, 15.80f, 7.20f, 0.94f, 0.96f, 0.98f); // Bridge Wheelhouse
            rig.addBox( 18.0f, 12.60f,-6.80f, 20.2f, 14.80f, 6.80f, 0.12f, 0.24f, 0.36f); // Bridge windows
            rig.addBox(-41.5f, 2.20f, -5.80f,-37.8f, 5.40f,  5.80f, 0.88f, 0.52f, 0.12f); // Stern Ro-Ro Ramp
            break;
        }
        case FleetVehicleClass::AIRPLANE: {
            rig.addBox(-11.2f, 1.35f, -1.25f, 11.4f, 3.65f,  1.25f, 0.94f, 0.96f, 0.98f); // Turboprop fuselage
            rig.addBox(-1.20f, 3.25f,-13.40f,  2.10f, 3.55f, 13.40f, 0.86f, 0.88f, 0.92f); // High wing span
            rig.addBox(-11.0f, 3.45f, -0.18f, -8.40f, 7.40f,  0.18f, 0.14f, 0.44f, 0.82f); // T-Tail vertical fin
            rig.addBox(-11.2f, 7.20f, -3.60f, -9.20f, 7.45f,  3.60f, 0.88f, 0.90f, 0.94f); // T-Tail elevator
            rig.addBox( 0.80f, 2.70f, -4.60f,  3.90f, 3.40f, -3.80f, 0.24f, 0.28f, 0.34f); // Left turboprop nacelle
            rig.addBox( 0.80f, 2.70f,  3.80f,  3.90f, 3.40f,  4.60f, 0.24f, 0.28f, 0.34f); // Right turboprop nacelle
            rig.addBox( 8.32f, 0.34f, -0.14f,  8.58f, 1.35f,  0.14f, 0.62f, 0.66f, 0.72f); // Nose strut
            rig.addBox(-0.70f, 0.34f, -2.02f, -0.40f, 1.35f, -1.78f, 0.62f, 0.66f, 0.72f); // Main strut L
            rig.addBox(-0.70f, 0.34f,  1.78f, -0.40f, 1.35f,  2.02f, 0.62f, 0.66f, 0.72f); // Main strut R
            break;
        }
        case FleetVehicleClass::SEMI_TRUCK:
        default: {
            rig.addBox(-4.4f, 0.55f, -1.05f,  4.3f, 0.95f,  1.05f, 0.14f, 0.16f, 0.20f);
            rig.addBox( 4.25f, 0.42f, -1.25f, 4.55f, 0.90f,  1.25f, 0.72f, 0.74f, 0.78f);
            rig.addBox(-4.55f, 0.48f, -1.25f,-4.35f, 0.88f,  1.25f, 0.25f, 0.27f, 0.30f);
            rig.addBox( 1.55f, 0.95f, -1.26f, 4.35f, 3.25f,  1.26f, 0.14f, 0.44f, 0.82f);
            rig.addBox( 1.60f, 3.25f, -1.16f, 3.70f, 3.68f,  1.16f, 0.90f, 0.92f, 0.95f);
            rig.addBox( 4.28f, 1.95f, -1.10f, 4.39f, 2.95f,  1.10f, 0.12f, 0.22f, 0.32f);
            rig.addBox( 2.40f, 2.00f, -1.29f, 3.85f, 2.88f,  1.29f, 0.12f, 0.22f, 0.32f);
            rig.addBox( 4.33f, 1.08f, -0.78f, 4.42f, 1.78f,  0.78f, 0.22f, 0.25f, 0.29f);
            rig.addBox( 4.35f, 0.98f, -1.18f, 4.45f, 1.24f, -0.84f, 1.00f, 0.96f, 0.78f);
            rig.addBox( 4.35f, 0.98f,  0.84f, 4.45f, 1.24f,  1.18f, 1.00f, 0.96f, 0.78f);
            rig.addBox( 3.10f, 3.68f, -0.82f, 3.45f, 3.88f, -0.25f, 0.98f, 0.64f, 0.10f);
            rig.addBox( 3.10f, 3.68f,  0.25f, 3.45f, 3.88f,  0.82f, 0.98f, 0.64f, 0.10f);
            rig.addBox(-4.35f, 1.02f, -1.30f, 1.35f, 3.72f,  1.30f, 0.88f, 0.90f, 0.92f);
            rig.addBox(-4.37f, 1.90f, -1.32f, 1.37f, 2.28f,  1.32f, 0.94f, 0.42f, 0.10f);
            rig.addBox(-4.42f, 1.10f, -1.16f,-4.34f, 1.42f, -0.78f, 0.96f, 0.14f, 0.12f);
            rig.addBox(-4.42f, 1.10f,  0.78f,-4.34f, 1.42f,  1.16f, 0.96f, 0.14f, 0.12f);
            rig.addBox( 3.55f, 2.15f, -1.52f, 3.75f, 2.75f, -1.28f, 0.16f, 0.18f, 0.22f);
            rig.addBox( 3.55f, 2.15f,  1.28f, 3.75f, 2.75f,  1.52f, 0.16f, 0.18f, 0.22f);
            break;
        }
    }

    if (playerRigMesh_.vaoId != 0 || frameCounter_ > 0) {
        playerRigMesh_.uploadRichMesh(rig.data);
    }
}

void GwtsNativeEngine::switchFleetClass(FleetVehicleClass cls, bool repositionToHubIfNeeded) {
    if (!worldPostInitApplied_) return;
    activeVehicleClass_ = cls;
    speedMps_ = 0.0;
    doorAnimator_.configureForClass(cls);

    if (cls == FleetVehicleClass::FERRY_SHIP && repositionToHubIfNeeded && targetX_ > -5800.0) {
        targetX_ = -7100.0; targetZ_ = 0.0; playerYawRad_ = kPi;
        orbitYawRad_ = 0.0; orbitDistM_ = 95.0;
    } else if (cls == FleetVehicleClass::AIRPLANE && repositionToHubIfNeeded) {
        targetX_ = -3200.0; targetZ_ = HubAirport::kRunwayCenterZ; playerYawRad_ = 0.0;
        orbitYawRad_ = kPi; orbitDistM_ = 48.0;
    } else if (cls == FleetVehicleClass::RAIL_TRAIN && repositionToHubIfNeeded) {
        trainCtrl_.configureOnWorld(world_.railNetwork, 8, 180.0);
        if (!trainCtrl_.consist.cars.empty()) {
            targetX_ = trainCtrl_.consist.cars[0].centerX;
            targetY_ = trainCtrl_.consist.cars[0].centerY;
            targetZ_ = trainCtrl_.consist.cars[0].centerZ;
            playerYawRad_ = trainCtrl_.consist.cars[0].yawRad;
            orbitYawRad_ = kPi - playerYawRad_;
            orbitDistM_ = 55.0;
        }
    } else {
        if (targetX_ < -6400.0 || cls == FleetVehicleClass::SEMI_TRUCK) {
            orbitDistM_ = std::clamp(orbitDistM_, 22.0, 58.0);
        }
    }

    world_.sampleGroundSurface(targetX_, targetZ_, ContinentalTerrainWorld::kNoRefY, GroundLayerMask::ALL_WITH_WATER, groundHit_);
    targetY_ = std::isfinite(groundHit_.hitY) ? groundHit_.hitY : 14.0;
    initPlayerPhysicsAt(targetX_, targetY_, targetZ_, playerYawRad_);
    rebuildPlayerVehicleMesh(cls);
    worldPartition_.teleportAndBarrier(targetX_, targetZ_, frameCounter_);
}

void GwtsNativeEngine::refreshHudLayout() {
    hudLayout_ = SlateHudLayout::compute(
        static_cast<float>(viewportWidth_), static_cast<float>(viewportHeight_),
        displayDensity_, safeLeft_, safeTop_, safeRight_, safeBottom_,
        inputMapper_.settings().steeringInputMode,
        inputMapper_.settings().pedalSwapLeftRight
    );
    careerHudRects_ = GwtsCareerSystem::computeLayout(hudLayout_);
    if (!touchStickActive_) {
        touchStickOriginX_ = hudLayout_.stickRestX;
        touchStickOriginY_ = hudLayout_.stickRestY;
        touchStickKnobX_ = hudLayout_.stickRestX;
        touchStickKnobY_ = hudLayout_.stickRestY;
    }
}

void GwtsNativeEngine::onSurfaceCreated(const std::string& gpuRendererName, int64_t totalRamMb,
                                        const uint8_t* demData, size_t demSize) {
    for (auto& b : cellBundles_) b.release();
    for (auto& m : propMeshes_) m.release();
    playerRigMesh_.release();
    driverRigMesh_.release();
    pedLod1Mesh_.release();
    aiDriverMesh_.release();
    fuelHoseMesh_.release();
    wheelMesh_.release();
    bayMarkerMesh_.release();
    showroomHouseMesh_.release();
    aiTrainLocoMesh_.release();
    aiTrainCarMesh_.release();
    aiSedanMesh_.release();
    aiTruckMesh_.release();
    aiBusMesh_.release();
    aiMotoMesh_.release();
    aiFerryShipMesh_.release();
    aiCargoShipMesh_.release();
    aiBargeMesh_.release();
    aiAirlinerMesh_.release();
    aiContainerBoxMesh_.release();
    aiCraneFrameMesh_.release();
    aiSpeedCamMesh_.release();
    aiSignalLampMesh_.release();
    fullscreenQuadMesh_.release();
    farContinentMesh_.release();
    tbdrTarget_.release();
    skyLut_.release();
    cloudLayer_.release();
    shadowCsm_.release();
    skyBounceGi_.release();
    weatherEngine_.release();
    wetnessFx_.release();
    sideMirrorRenderer_.release();
    waterfallFx_.release();
    shaderCache_.release();
    slateBatcher_.release();
    audioEngine_.init();

    locPostSceneTex_ = -1;
    locSkyRight_ = locSkyUp_ = locSkyFwd_ = -1;
    locFarModel_ = locTerrainModel_ = locRoadModel_ = locWaterModel_ = -1;
    locShadowModel_ = locShadowMeshVP_ = locShadowInstVP_ = -1;
    locFoliageModel_ = locWindParams_ = locDecalModel_ = -1;
    locShadowFoliageModel_ = locShadowFoliageVP_ = locShadowFoliageWind_ = -1;
    locMirrorTex_ = locMirrorRect_ = -1;
    locSlateViewport_ = locSlateFontTex_ = -1;

    if (!hasStartedAsyncWorldInit()) {
        std::vector<uint8_t> demCopy;
        if (demData != nullptr && demSize > 0) {
            demCopy.assign(demData, demData + demSize);
        }
        beginAsyncWorldInit(totalRamMb, std::move(demCopy));
    }

    totalRamMb_ = totalRamMb;
    if (totalRamMb >= 7500) {
        worldPartition_.configure(12, 128);
        lodBias_ = 1.15f;
        gpuLabel_ = "Native C++20 Flagship 60FPS";
    } else if (totalRamMb < 4500) {
        worldPartition_.configure(9, 128);
        lodBias_ = 0.78f;
        renderScale_ = 0.67f;
        gpuLabel_ = "Native C++20 Eco 30/60";
    } else {
        worldPartition_.configure(9, 128);
        lodBias_ = 1.0f;
        renderScale_ = 0.85f;
        gpuLabel_ = "Native C++20 " + gpuRendererName.substr(0, std::min<size_t>(18, gpuRendererName.size()));
    }

    worldPartition_.teleportAndBarrier(targetX_, targetZ_, frameCounter_);

    // Frame 1 Boot Fast-Path (< 15ms): compile ONLY POST_ACES_BLIT + NATIVE_SLATE_UI, init SDF UI atlas & fullscreen quad.
    // All 3D shaders and heavy Phase 03 textures warm progressively across Frames 2..4 so SurfaceSyncGroup never times out.
    shaderCache_.precacheBootFrame1();

    const GLuint postProg = shaderCache_.getIfCompiled(ShaderFeatures::POST_ACES_BLIT);
    if (postProg) locPostSceneTex_ = glGetUniformLocation(postProg, "uSceneTex");

    slateBatcher_.init();
    const GLuint slateProg = shaderCache_.getIfCompiled(ShaderFeatures::NATIVE_SLATE_UI);
    if (slateProg) {
        locSlateViewport_ = glGetUniformLocation(slateProg, "uViewportSize");
        locSlateFontTex_  = glGetUniformLocation(slateProg, "uFontTex");
    }

    const float fsVerts[] = {
        -1.0f,-1.0f,0.0f, 0.0f,0.0f,1.0f,
         1.0f,-1.0f,0.0f, 1.0f,0.0f,1.0f,
         1.0f, 1.0f,0.0f, 1.0f,1.0f,1.0f,
        -1.0f, 1.0f,0.0f, 0.0f,1.0f,1.0f
    };
    const uint16_t fsInds[] = {0, 1, 2, 0, 2, 3};
    fullscreenQuadMesh_.uploadIndexedUnitMesh(fsVerts, 4, fsInds, 6, 0);

    autoExposure_.reset(1.0f);
    gpuWarmupStage_ = 0;
    farContinentUploaded_ = false;
    refreshHudLayout();

    glEnable(GL_DEPTH_TEST);
    glDepthFunc(GL_LEQUAL);
    glEnable(GL_CULL_FACE);
    glCullFace(GL_BACK);
    engineLoop_.resume(nowNanos());
}

void GwtsNativeEngine::onSurfaceChanged(int32_t width, int32_t height) {
    viewportWidth_ = std::max(1, width);
    viewportHeight_ = std::max(1, height);
    refreshHudLayout();
    tbdrTarget_.ensureSize(static_cast<int32_t>(viewportWidth_ * renderScale_), static_cast<int32_t>(viewportHeight_ * renderScale_));
    glViewport(0, 0, viewportWidth_, viewportHeight_);
}

void GwtsNativeEngine::buildAndUploadCell(CellGpuBundle& b, int cx, int cz, int64_t key, int64_t frameStamp) {
    b.release();
    const double ox = -32000.0 + cx * 500.0, oz = -32000.0 + cz * 500.0;
    b.cellKey = key; b.cellOriginX = ox; b.cellOriginZ = oz; b.lastUsedFrame = frameStamp;

    TerrainCellPackage pkg;
    world_.buildQuantizedTerrainCellMesh(ox, oz, 500.0, 10.0, pkg);
    if (!pkg.mesh.empty()) { b.terrainMesh.uploadRichMesh(pkg.mesh); b.hasTerrain = true; }

    RichMeshData mesh;
    if (world_.hydrology.buildCellWaterMesh(ox, oz, 500.0, 10.0, world_, mesh)) {
        b.waterMesh.uploadRichMesh(mesh); b.hasWater = true;
    }
    if (world_.roadNetwork.buildCellRoadMesh(ox, oz, 500.0, mesh)) {
        b.roadMesh.uploadRichMesh(mesh); b.hasRoad = true;
    }
    if (world_.railNetwork.buildCellRailMesh(ox, oz, 500.0, world_, mesh)) {
        b.railMesh.uploadRichMesh(mesh); b.hasRail = true;
    }
    if (world_.tunnelBridgeManager.buildStructuralMeshes(ox, oz, 500.0, world_, mesh)) {
        b.structMesh.uploadRichMesh(mesh); b.hasStruct = true;
    }
    if (HubAirport::buildAirportCellMesh(ox, oz, 500.0, mesh)) {
        b.airportMesh.uploadRichMesh(mesh); b.hasAirport = true;
    }
    if (HubSeaport::buildSeaportCellMesh(ox, oz, 500.0, mesh)) {
        b.seaportMesh.uploadRichMesh(mesh); b.hasSeaport = true;
    }

    size_t cellBytes = static_cast<size_t>(pkg.mesh.vertices10.size()) * sizeof(float)
                     + static_cast<size_t>(pkg.mesh.indices.size()) * sizeof(int32_t);
    int cellDraws = b.hasTerrain ? 1 : 0;
    auto accBytes = [&](const RichMeshData& m, bool present) {
        if (!present) return;
        cellBytes += static_cast<size_t>(m.vertices10.size()) * sizeof(float)
                   + static_cast<size_t>(m.indices.size()) * sizeof(int32_t);
        cellDraws++;
    };

    if (urbanBuilder_.buildCellBuildingMesh(ox, oz, 500.0, mesh)) {
        b.buildingMesh.uploadRichMesh(mesh); b.hasBuilding = true;
        accBytes(mesh, true);
    }
    if (foliageSystem_.buildCellFoliageMesh(ox, oz, 500.0, 0.0f, 0.0f, 1.0f, 0.0f, mesh)) {
        b.foliageMesh.uploadRichMesh(mesh); b.hasFoliage = true;
        accBytes(mesh, true);
    }
    if (powerGrid_.buildCellPowerGridMesh(ox, oz, 500.0, mesh)) {
        b.powerGridMesh.uploadRichMesh(mesh); b.hasPowerGrid = true;
        accBytes(mesh, true);
    }
    if (streetFurniture_.buildCellFurnitureMesh(ox, oz, 500.0, mesh)) {
        b.furnitureMesh.uploadRichMesh(mesh); b.hasFurniture = true;
        accBytes(mesh, true);
    }
    if (interactiveProps_.buildCellPropsMesh(ox, oz, 500.0, mesh)) {
        b.interactiveMesh.uploadRichMesh(mesh); b.hasInteractive = true;
        accBytes(mesh, true);
    }
    if (decalSystem_.buildCellDecalMesh(ox, oz, 500.0, mesh)) {
        b.decalMesh.uploadRichMesh(mesh); b.hasDecal = true;
        accBytes(mesh, true);
    }
    AssetBudgetValidator::instance().recordCellBudget(cx, cz, cellBytes, 4 * 1024 * 1024, cellDraws, 32);
}

void GwtsNativeEngine::refreshCenterCellDynamicMeshes(double camX, double camZ, bool refreshInteractives, bool refreshDecals) {
    const int centerCx = std::clamp(static_cast<int>(std::floor((camX + 32000.0) / 500.0)), 0, 127);
    const int centerCz = std::clamp(static_cast<int>(std::floor((camZ + 32000.0) / 500.0)), 0, 127);
    const int64_t key = (static_cast<int64_t>(centerCz) << 16) | static_cast<int64_t>(centerCx);
    for (auto& b : cellBundles_) {
        if (b.cellKey != key) continue;
        RichMeshData mesh;
        if (refreshInteractives) {
            if (streetFurniture_.buildCellFurnitureMesh(b.cellOriginX, b.cellOriginZ, 500.0, mesh)) {
                b.furnitureMesh.uploadRichMesh(mesh); b.hasFurniture = true;
            }
            if (interactiveProps_.buildCellPropsMesh(b.cellOriginX, b.cellOriginZ, 500.0, mesh)) {
                b.interactiveMesh.uploadRichMesh(mesh); b.hasInteractive = true;
            }
        }
        if (refreshDecals) {
            if (decalSystem_.buildCellDecalMesh(b.cellOriginX, b.cellOriginZ, 500.0, mesh)) {
                b.decalMesh.uploadRichMesh(mesh); b.hasDecal = true;
            }
        }
        break;
    }
}

void GwtsNativeEngine::updateActiveCellsAndUpload(double camX, double camZ, int64_t frameStamp, int maxUploads) {
    const int centerCx = std::clamp(static_cast<int>(std::floor((camX + 32000.0) / 500.0)), 0, 127);
    const int centerCz = std::clamp(static_cast<int>(std::floor((camZ + 32000.0) / 500.0)), 0, 127);
    static constexpr int kRadialOffsets[9][2] = {
        {0, 0}, {1, 0}, {-1, 0}, {0, 1}, {0, -1}, {1, 1}, {-1, 1}, {1, -1}, {-1, -1}
    };
    int uploads = 0;

    for (const auto& off : kRadialOffsets) {
        const int cx = std::clamp(centerCx + off[0], 0, 127);
        const int cz = std::clamp(centerCz + off[1], 0, 127);
        const int64_t key = (static_cast<int64_t>(cz) << 16) | static_cast<int64_t>(cx);
        CellGpuBundle* found = nullptr;
        for (auto& b : cellBundles_) { if (b.cellKey == key) { found = &b; break; } }
        if (found) {
            found->lastUsedFrame = frameStamp;
        } else if (uploads < maxUploads) {
            CellGpuBundle* slot = nullptr;
            for (auto& b : cellBundles_) { if (b.cellKey < 0) { slot = &b; break; } }
            if (!slot) {
                slot = &cellBundles_[0];
                for (int i = 1; i < kMaxResidentGpuCells; ++i) {
                    if (cellBundles_[i].lastUsedFrame < slot->lastUsedFrame) slot = &cellBundles_[i];
                }
            }
            buildAndUploadCell(*slot, cx, cz, key, frameStamp);
            uploads++;
        }
    }
}

void GwtsNativeEngine::bindSceneLightingTextures() {
    skyLut_.bindLut(0);
    cloudLayer_.bindNoiseTexture(1);
    shadowCsm_.bindShadowAtlas(2);
    skyBounceGi_.bindProbeVolume(3);
    wetnessFx_.bindRippleTexture(4);
}

void GwtsNativeEngine::updateLightingAndEnvironment(double dtSec, double camX, double camY, double camZ,
                                                    const EphemerisState& ephem, const HeightFogProfile& fogProf,
                                                    const UnderwaterAbyssState& uwState) {
    float turbidity = 1.0f;
    if (weatherPreset_ == WeatherPreset::DENSE_FOG) turbidity = 1.85f;
    else if (weatherPreset_ == WeatherPreset::OVERCAST || weatherPreset_ == WeatherPreset::STORM) turbidity = 1.40f;

    skyLut_.updateIfNeeded(ephem.sunDir, turbidity);
    const float groundAlbedo[3] = {0.22f, 0.27f, 0.19f};
    skyBounceGi_.updateSh9FromSky(skyLut_, groundAlbedo);
    skyBounceGi_.updateProbeVolume(camX, camZ, world_, ephem.streetlightsOn);

    shadowCsm_.updateLightMatrices(ephem.sunDir, camX, camY, camZ, ephem.sunElevDeg);
    lightCluster_.updateFrameLights(
        targetX_, targetY_, targetZ_, playerYawRad_,
        camX, camY, camZ,
        headlightsOn_, highBeamOn_, ephem.streetlightsOn, groundHit_.inTunnel
    );

    const float totalExposure = autoExposure_.update(dtSec, ephem.sunElevDeg, groundHit_.inTunnel, postColorParams_.exposureEv);

    LightingPbrUboData ubo{};
    std::memcpy(ubo.cascadeVP0, shadowCsm_.cascadeViewProj(0), 16 * sizeof(float));
    std::memcpy(ubo.cascadeVP1, shadowCsm_.cascadeViewProj(1), 16 * sizeof(float));

    const float skyWeatherAtten = (weatherPreset_ == WeatherPreset::STORM) ? 0.42f :
                                  (weatherPreset_ == WeatherPreset::OVERCAST || weatherPreset_ == WeatherPreset::RAIN) ? 0.58f : 1.0f;
    ubo.sunColorAndShadow[0] = ephem.sunColor[0] * ephem.sunIntensity * skyWeatherAtten;
    ubo.sunColorAndShadow[1] = ephem.sunColor[1] * ephem.sunIntensity * skyWeatherAtten;
    ubo.sunColorAndShadow[2] = ephem.sunColor[2] * ephem.sunIntensity * skyWeatherAtten;
    ubo.sunColorAndShadow[3] = shadowCsm_.shadowStrength() * (weatherPreset_ == WeatherPreset::DENSE_FOG ? 0.35f : 1.0f);

    ubo.skyMoodAndCloud[0] = ephem.starVisibility;
    ubo.skyMoodAndCloud[1] = cloudLayer_.coverage();
    ubo.skyMoodAndCloud[2] = cloudLayer_.windOffsetX();
    ubo.skyMoodAndCloud[3] = cloudLayer_.windOffsetZ();

    ubo.moonDirAndIntensity[0] = ephem.moonDir[0];
    ubo.moonDirAndIntensity[1] = ephem.moonDir[1];
    ubo.moonDirAndIntensity[2] = ephem.moonDir[2];
    ubo.moonDirAndIntensity[3] = ephem.moonIntensity;

    const auto& ws = weatherEngine_.state();
    ubo.weatherFx[0] = ws.wetness;
    ubo.weatherFx[1] = ws.blackIceMask;
    ubo.weatherFx[2] = wetnessFx_.ripplePhase();
    ubo.weatherFx[3] = ws.rainIntensity;

    ubo.underwaterAndFog[0] = fogProf.heightFalloff;
    ubo.underwaterAndFog[1] = fogProf.mieInscatter;
    ubo.underwaterAndFog[2] = uwState.causticsStrength;
    ubo.underwaterAndFog[3] = uwState.abyssDarkness;

    ubo.probeOriginAndSpan[0] = skyBounceGi_.volumeOriginX();
    ubo.probeOriginAndSpan[1] = SkyBounceGiSystem::kVolumeMinY;
    ubo.probeOriginAndSpan[2] = skyBounceGi_.volumeOriginZ();
    ubo.probeOriginAndSpan[3] = SkyBounceGiSystem::kVolumeHalfSpanXZ * 2.0f;

    ubo.probeVertAndLights[0] = SkyBounceGiSystem::kVolumeSpanY;
    ubo.probeVertAndLights[1] = static_cast<float>(lightCluster_.activeLightCount());
    ubo.probeVertAndLights[2] = 1.0f;
    ubo.probeVertAndLights[3] = autoExposure_.adaptedExposure();

    const auto& sh = skyBounceGi_.sh9Coeffs();
    for (int i = 0; i < 9; ++i) {
        ubo.sh9[i * 4 + 0] = sh[i][0];
        ubo.sh9[i * 4 + 1] = sh[i][1];
        ubo.sh9[i * 4 + 2] = sh[i][2];
        ubo.sh9[i * 4 + 3] = 0.0f;
    }

    lightCluster_.packShaderLightArray(ubo.lights);

    postColorParams_.clamp();
    ubo.colorGrade[0] = totalExposure;
    ubo.colorGrade[1] = postColorParams_.contrast;
    ubo.colorGrade[2] = postColorParams_.saturation;
    ubo.colorGrade[3] = 1.0f / std::max(0.5f, postColorParams_.gamma);

    ubo.wiperParams[0] = wetnessFx_.wiperAngleRad();
    ubo.wiperParams[1] = groundHit_.inTunnel ? 0.0f : ws.rainIntensity;
    ubo.wiperParams[2] = uwState.isSubmerged ? 1.0f : 0.0f;
    ubo.wiperParams[3] = ws.snowIntensity;

    shaderCache_.updateLightingPbrUbo(ubo);
}

void GwtsNativeEngine::renderShadowCsmPass(int32_t* outStats) {
    if (gpuWarmupStage_ < 3 || shadowCsm_.shadowStrength() <= 0.02f || groundHit_.inTunnel) return;

    const GLuint shMeshProg = shaderCache_.getIfCompiled(ShaderFeatures::SHADOW_DEPTH);
    const GLuint shInstProg = shaderCache_.getIfCompiled(ShaderFeatures::SHADOW_DEPTH | ShaderFeatures::INSTANCING);
    if (!shMeshProg || !shInstProg) return;
    if (locShadowModel_ < 0) {
        locShadowModel_  = glGetUniformLocation(shMeshProg, "uModel");
        locShadowMeshVP_ = glGetUniformLocation(shMeshProg, "uCascadeVP");
    }
    if (locShadowInstVP_ < 0) {
        locShadowInstVP_ = glGetUniformLocation(shInstProg, "uCascadeVP");
    }

    float rigModel[16];
    buildPlayerRigModelMatrix(
        static_cast<float>(floatingOrigin_.cameraWorldPos.x),
        static_cast<float>(floatingOrigin_.cameraWorldPos.y),
        static_cast<float>(floatingOrigin_.cameraWorldPos.z),
        rigModel);

    float cellModel[16];

    for (int cascade = 0; cascade < CascadedShadowMap::kCascadeCount; ++cascade) {
        shadowCsm_.beginShadowPass(cascade);
        const float* vp = shadowCsm_.cascadeViewProj(cascade);

        // 1. Static meshes (player rig + bridge/tunnel structs + nearby terrain on cascade 1)
        glUseProgram(shMeshProg);
        glUniformMatrix4fv(locShadowMeshVP_, 1, GL_FALSE, vp);

        if (playerRigMesh_.indexCount > 0) {
            glUniformMatrix4fv(locShadowModel_, 1, GL_FALSE, rigModel);
            playerRigMesh_.drawSingle();
            outStats[0]++;
            outStats[1] += playerRigMesh_.triangleCount;
        }
        if ((entryExit_.isOnFoot() || entryExit_.isBusy()) && driverRigMesh_.indexCount > 0) {
            float drvModel[16];
            buildWorldYawPitchModelMatrix(
                targetX_, targetY_, targetZ_, playerYawRad_, 0.0,
                static_cast<float>(floatingOrigin_.cameraWorldPos.x),
                static_cast<float>(floatingOrigin_.cameraWorldPos.y),
                static_cast<float>(floatingOrigin_.cameraWorldPos.z),
                drvModel);
            glUniformMatrix4fv(locShadowModel_, 1, GL_FALSE, drvModel);
            driverRigMesh_.drawSingle();
            outStats[0]++;
            outStats[1] += driverRigMesh_.triangleCount;
        }

        if (wheelMesh_.indexCount > 0 &&
            activeVehicleClass_ != FleetVehicleClass::RAIL_TRAIN &&
            activeVehicleClass_ != FleetVehicleClass::FERRY_SHIP &&
            playerSuspension_.specs.size() == playerSuspension_.states.size()) {
            float wModel[16];
            for (size_t wi = 0; wi < playerSuspension_.specs.size(); ++wi) {
                buildWheelModelMatrix(
                    playerSuspension_.specs[wi], playerSuspension_.states[wi],
                    static_cast<float>(floatingOrigin_.cameraWorldPos.x),
                    static_cast<float>(floatingOrigin_.cameraWorldPos.y),
                    static_cast<float>(floatingOrigin_.cameraWorldPos.z),
                    wModel);
                glUniformMatrix4fv(locShadowModel_, 1, GL_FALSE, wModel);
                wheelMesh_.drawSingle();
                outStats[0]++;
                outStats[1] += wheelMesh_.triangleCount;
            }
        }

        if (ambientTrainInitialized_ && !ambientTrain_.cars.empty()) {
            float tModel[16];
            for (size_t ci = 0; ci < ambientTrain_.cars.size(); ++ci) {
                const auto& car = ambientTrain_.cars[ci];
                const NativeGpuMesh& mesh = (ci == 0) ? aiTrainLocoMesh_ : aiTrainCarMesh_;
                if (mesh.indexCount <= 0) continue;
                buildWorldYawPitchModelMatrix(
                    car.centerX, car.centerY, car.centerZ, car.yawRad, car.pitchRad,
                    static_cast<float>(floatingOrigin_.cameraWorldPos.x),
                    static_cast<float>(floatingOrigin_.cameraWorldPos.y),
                    static_cast<float>(floatingOrigin_.cameraWorldPos.z),
                    tModel);
                glUniformMatrix4fv(locShadowModel_, 1, GL_FALSE, tModel);
                mesh.drawSingle();
                outStats[0]++;
                outStats[1] += mesh.triangleCount;
            }
        }

        for (auto& b : cellBundles_) {
            if (b.cellKey < 0 || frameCounter_ - b.lastUsedFrame > 16) continue;
            Mat4f::setIdentity(cellModel);
            cellModel[12] = static_cast<float>(b.cellOriginX - floatingOrigin_.cameraWorldPos.x);
            cellModel[13] = static_cast<float>(-floatingOrigin_.cameraWorldPos.y);
            cellModel[14] = static_cast<float>(b.cellOriginZ - floatingOrigin_.cameraWorldPos.z);
            glUniformMatrix4fv(locShadowModel_, 1, GL_FALSE, cellModel);
            if (b.hasStruct) {
                b.structMesh.drawSingle();
                outStats[0]++;
                outStats[1] += b.structMesh.triangleCount;
            }
            if (b.hasBuilding) {
                b.buildingMesh.drawSingle();
                outStats[0]++;
                outStats[1] += b.buildingMesh.triangleCount;
            }
            if (cascade == 1 && b.hasTerrain) {
                b.terrainMesh.drawSingle();
                outStats[0]++;
                outStats[1] += b.terrainMesh.triangleCount;
            }
        }

        // 2. Wind-animated foliage shadow casters (double-sided crowns)
        const GLuint shFolProg = shaderCache_.getIfCompiled(ShaderFeatures::SHADOW_DEPTH | ShaderFeatures::FOLIAGE_WIND);
        if (shFolProg) {
            if (locShadowFoliageModel_ < 0) {
                locShadowFoliageModel_ = glGetUniformLocation(shFolProg, "uModel");
                locShadowFoliageVP_    = glGetUniformLocation(shFolProg, "uCascadeVP");
                locShadowFoliageWind_  = glGetUniformLocation(shFolProg, "uWindParams");
            }
            glDisable(GL_CULL_FACE);
            glUseProgram(shFolProg);
            glUniformMatrix4fv(locShadowFoliageVP_, 1, GL_FALSE, vp);
            glUniform4f(locShadowFoliageWind_, simWindDirX_, simWindDirZ_, simWindSpeed_, static_cast<float>(engineLoop_.totalSimTimeSec));
            for (auto& b : cellBundles_) {
                if (b.cellKey < 0 || !b.hasFoliage || frameCounter_ - b.lastUsedFrame > 16) continue;
                Mat4f::setIdentity(cellModel);
                cellModel[12] = static_cast<float>(b.cellOriginX - floatingOrigin_.cameraWorldPos.x);
                cellModel[13] = static_cast<float>(-floatingOrigin_.cameraWorldPos.y);
                cellModel[14] = static_cast<float>(b.cellOriginZ - floatingOrigin_.cameraWorldPos.z);
                glUniformMatrix4fv(locShadowFoliageModel_, 1, GL_FALSE, cellModel);
                b.foliageMesh.drawSingle();
                outStats[0]++;
                outStats[1] += b.foliageMesh.triangleCount;
            }
            glEnable(GL_CULL_FACE);
        }

        // 3. Instanced shadow casters (towers, barns, Alpine trees, cargo boxes)
        glUseProgram(shInstProg);
        glUniformMatrix4fv(locShadowInstVP_, 1, GL_FALSE, vp);
        for (size_t k = 0; k < 4; ++k) {
            if (nearBatchers_[k].instanceCount() > 0 && propMeshes_[k].vaoId != 0) {
                propMeshes_[k].updateInstancesAndDraw(nearBatchers_[k]);
                outStats[0]++;
                outStats[1] += propMeshes_[k].triangleCount * nearBatchers_[k].instanceCount();
            }
        }
    }
    shadowCsm_.endShadowPass();
}

void GwtsNativeEngine::renderMirrorCapturePass(double camX, double camY, double camZ,
                                               const EphemerisState& ephem, const HeightFogProfile& fogProf,
                                               int32_t* outStats) {
    if (gpuWarmupStage_ < 3) return;
    const int side = sideMirrorRenderer_.selectMirrorSideForFrame(frameCounter_);
    if (side < 0) return;

    float mirrorVP[16];
    sideMirrorRenderer_.computeMirrorViewProj(side, targetX_, targetY_, targetZ_, playerYawRad_, mirrorVP);

    // Mirror eye offset near cab wing mirror
    const double fwdX = std::cos(playerYawRad_);
    const double fwdZ = -std::sin(playerYawRad_);
    const double rightX = -fwdZ;
    const double rightZ = fwdX;
    const double sgn = (side == 0) ? -1.0 : 1.0;
    const double mCamX = targetX_ + fwdX * 3.6 + rightX * (sgn * 1.65);
    const double mCamY = targetY_ + 2.55;
    const double mCamZ = targetZ_ + fwdZ * 3.6 + rightZ * (sgn * 1.65);

    const float offX = static_cast<float>(mCamX);
    const float offY = static_cast<float>(mCamY);
    const float offZ = static_cast<float>(mCamZ);
    const float simTime = static_cast<float>(engineLoop_.totalSimTimeSec);

    sideMirrorRenderer_.beginMirrorCapture(side);
    glEnable(GL_DEPTH_TEST);
    glClearColor(fogProf.fogColor[0], fogProf.fogColor[1], fogProf.fogColor[2], 1.0f);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

    // passIndex = 2.0 tells surface shaders to skip expensive CSM shadow lookups during mirror capture
    shaderCache_.updatePerFrameUbo(mirrorVP,
                                   ephem.sunDir[0], ephem.sunDir[1], ephem.sunDir[2], simTime,
                                   fogProf.fogColor[0], fogProf.fogColor[1], fogProf.fogColor[2],
                                   fogProf.baseDensity * 0.55f, offX, offY, offZ, 2.0f);

    // Render sky + terrain/roads relative to wing mirror eye
    const GLuint skyProg = shaderCache_.getIfCompiled(ShaderFeatures::SKY_DOME);
    if (skyProg) {
        if (locSkyRight_ < 0) {
            locSkyRight_ = glGetUniformLocation(skyProg, "uSkyRight");
            locSkyUp_    = glGetUniformLocation(skyProg, "uSkyUp");
            locSkyFwd_   = glGetUniformLocation(skyProg, "uSkyFwd");
        }
        glDisable(GL_DEPTH_TEST); glDisable(GL_CULL_FACE); glDepthMask(GL_FALSE);
        glUseProgram(skyProg);
        const float lookX = static_cast<float>(-fwdX * 0.96 + rightX * (sgn * 0.24));
        const float lookZ = static_cast<float>(-fwdZ * 0.96 + rightZ * (sgn * 0.24));
        const float skyRx = lookZ;
        const float skyRz = -lookX;
        glUniform3f(locSkyRight_, skyRx * 0.45f, 0.0f, skyRz * 0.45f);
        glUniform3f(locSkyUp_,    0.0f, 0.52f, 0.0f);
        glUniform3f(locSkyFwd_,   lookX, -0.06f, lookZ);
        fullscreenQuadMesh_.drawSingle();
        glDepthMask(GL_TRUE); glEnable(GL_CULL_FACE); glEnable(GL_DEPTH_TEST);
    }

    float modelM[16];
    auto setRelModel = [&](double ox, double oz) {
        Mat4f::setIdentity(modelM);
        modelM[12] = static_cast<float>(ox - offX);
        modelM[13] = static_cast<float>(-offY);
        modelM[14] = static_cast<float>(oz - offZ);
    };

    const GLuint terProg = shaderCache_.getIfCompiled(ShaderFeatures::TERRAIN_TRIPLANAR);
    if (terProg) {
        if (locTerrainModel_ < 0) locTerrainModel_ = glGetUniformLocation(terProg, "uModel");
        glUseProgram(terProg);
        for (auto& b : cellBundles_) {
            if (b.cellKey < 0 || !b.hasTerrain || frameCounter_ - b.lastUsedFrame > 16) continue;
            setRelModel(b.cellOriginX, b.cellOriginZ);
            glUniformMatrix4fv(locTerrainModel_, 1, GL_FALSE, modelM);
            b.terrainMesh.drawSingle();
            outStats[0]++;
        }
    }

    const GLuint roadProg = shaderCache_.getIfCompiled(ShaderFeatures::ROAD_OR_RAIL);
    if (roadProg) {
        if (locRoadModel_ < 0) locRoadModel_ = glGetUniformLocation(roadProg, "uModel");
        glUseProgram(roadProg);
        for (auto& b : cellBundles_) {
            if (b.cellKey < 0 || frameCounter_ - b.lastUsedFrame > 16) continue;
            setRelModel(b.cellOriginX, b.cellOriginZ);
            glUniformMatrix4fv(locRoadModel_, 1, GL_FALSE, modelM);
            if (b.hasRoad)     { b.roadMesh.drawSingle();     outStats[0]++; }
            if (b.hasStruct)   { b.structMesh.drawSingle();   outStats[0]++; }
            if (b.hasBuilding) { b.buildingMesh.drawSingle(); outStats[0]++; }
        }
    }

    const GLuint folProg = shaderCache_.getIfCompiled(ShaderFeatures::FOLIAGE_WIND);
    if (folProg) {
        if (locFoliageModel_ < 0) {
            locFoliageModel_ = glGetUniformLocation(folProg, "uModel");
            locWindParams_   = glGetUniformLocation(folProg, "uWindParams");
        }
        glDisable(GL_CULL_FACE);
        glUseProgram(folProg);
        glUniform4f(locWindParams_, simWindDirX_, simWindDirZ_, simWindSpeed_, simTime);
        for (auto& b : cellBundles_) {
            if (b.cellKey < 0 || !b.hasFoliage || frameCounter_ - b.lastUsedFrame > 16) continue;
            setRelModel(b.cellOriginX, b.cellOriginZ);
            glUniformMatrix4fv(locFoliageModel_, 1, GL_FALSE, modelM);
            b.foliageMesh.drawSingle();
            outStats[0]++;
        }
        glEnable(GL_CULL_FACE);
    }

    sideMirrorRenderer_.invalidateDepthAndEndCapture();
    (void)camX; (void)camY; (void)camZ;
}

void GwtsNativeEngine::renderWingMirrorOverlays() {
    if (gpuWarmupStage_ < 3 || !worldPostInitApplied_ || !sideMirrorRenderer_.isActive() ||
        entryExit_.isOnFoot() || activeVehicleClass_ == FleetVehicleClass::MOTORCYCLE ||
        (career_.screenMode != CareerScreenMode::IN_WORLD &&
         career_.screenMode != CareerScreenMode::PICKUP_JOB_BOARD) ||
        showNativeProfiler_ || showNativeFastTravel_ || showNativeEnvPanel_ || showNativeSettings_) return;
    const GLuint mirProg = shaderCache_.getIfCompiled(ShaderFeatures::MIRROR_BLIT);
    if (!mirProg) return;
    if (locMirrorTex_ < 0) {
        locMirrorTex_  = glGetUniformLocation(mirProg, "uMirrorTex");
        locMirrorRect_ = glGetUniformLocation(mirProg, "uMirrorRect");
    }

    glDisable(GL_DEPTH_TEST);
    glDisable(GL_CULL_FACE);
    glUseProgram(mirProg);
    glUniform1i(locMirrorTex_, 0);
    glActiveTexture(GL_TEXTURE0);

    // Compact wing mirror insets positioned below top GPS minimap & above bottom aux buttons
    const float vpW = std::max(320.0f, static_cast<float>(viewportWidth_));
    const float vpH = std::max(240.0f, static_cast<float>(viewportHeight_));
    const float wPx = hudLayout_.scale * 44.0f;
    const float hPx = hudLayout_.scale * 58.0f;
    const float wNdc = (wPx / vpW) * 2.0f;
    const float hNdc = (hPx / vpH) * 2.0f;
    const float yNdc = -0.14f;

    // Left mirror
    glBindTexture(GL_TEXTURE_2D, sideMirrorRenderer_.colorTexId(0));
    glUniform4f(locMirrorRect_, -0.985f, yNdc, wNdc, hNdc);
    fullscreenQuadMesh_.drawSingle();

    // Right mirror
    glBindTexture(GL_TEXTURE_2D, sideMirrorRenderer_.colorTexId(1));
    glUniform4f(locMirrorRect_, 0.985f - wNdc, yNdc, wNdc, hNdc);
    fullscreenQuadMesh_.drawSingle();

    glEnable(GL_CULL_FACE);
    glEnable(GL_DEPTH_TEST);
}

void GwtsNativeEngine::renderFarPass(int32_t* outStats) {
    if (!farContinentUploaded_ || farContinentMesh_.indexCount <= 0) return;
    const GLuint prog = shaderCache_.getIfCompiled(ShaderFeatures::TERRAIN_TRIPLANAR | ShaderFeatures::FAR_HORIZON_HAZE);
    if (!prog) return;
    if (locFarModel_ < 0) {
        locFarModel_ = glGetUniformLocation(prog, "uModel");
    }
    glUseProgram(prog);
    float modelM[16];
    Mat4f::setIdentity(modelM);
    modelM[12] = static_cast<float>(-floatingOrigin_.cameraWorldPos.x);
    modelM[13] = static_cast<float>(-floatingOrigin_.cameraWorldPos.y);
    modelM[14] = static_cast<float>(-floatingOrigin_.cameraWorldPos.z);
    glUniformMatrix4fv(locFarModel_, 1, GL_FALSE, modelM);
    farContinentMesh_.drawSingle();
    outStats[0] += 1;
    outStats[1] += farContinentMesh_.triangleCount;
}

void GwtsNativeEngine::renderNearPass(int64_t frameStamp, float offX, float offY, float offZ, int32_t* outStats) {
    float modelM[16];
    auto setCellModel = [&](double ox, double oz) {
        Mat4f::setIdentity(modelM);
        modelM[12] = static_cast<float>(ox - offX);
        modelM[13] = static_cast<float>(-offY);
        modelM[14] = static_cast<float>(oz - offZ);
    };

    const GLuint terProg = shaderCache_.getIfCompiled(ShaderFeatures::TERRAIN_TRIPLANAR);
    if (terProg) {
        if (locTerrainModel_ < 0) locTerrainModel_ = glGetUniformLocation(terProg, "uModel");
        glUseProgram(terProg);
        for (auto& b : cellBundles_) {
            if (b.cellKey < 0 || !b.hasTerrain || frameStamp - b.lastUsedFrame > 16) continue;
            setCellModel(b.cellOriginX, b.cellOriginZ);
            glUniformMatrix4fv(locTerrainModel_, 1, GL_FALSE, modelM);
            b.terrainMesh.drawSingle();
            outStats[0] += 1; outStats[1] += b.terrainMesh.triangleCount;
        }
    }

    const GLuint roadProg = shaderCache_.getIfCompiled(ShaderFeatures::ROAD_OR_RAIL);
    if (roadProg) {
        if (locRoadModel_ < 0) locRoadModel_ = glGetUniformLocation(roadProg, "uModel");
        glUseProgram(roadProg);
        for (auto& b : cellBundles_) {
            if (b.cellKey < 0 || frameStamp - b.lastUsedFrame > 16) continue;
            setCellModel(b.cellOriginX, b.cellOriginZ);
            glUniformMatrix4fv(locRoadModel_, 1, GL_FALSE, modelM);
            if (b.hasRoad)        { b.roadMesh.drawSingle();        outStats[0]++; outStats[1] += b.roadMesh.triangleCount; }
            if (b.hasRail)        { b.railMesh.drawSingle();        outStats[0]++; outStats[1] += b.railMesh.triangleCount; }
            if (b.hasStruct)      { b.structMesh.drawSingle();      outStats[0]++; outStats[1] += b.structMesh.triangleCount; }
            if (b.hasAirport)     { b.airportMesh.drawSingle();     outStats[0]++; outStats[1] += b.airportMesh.triangleCount; }
            if (b.hasSeaport)     { b.seaportMesh.drawSingle();     outStats[0]++; outStats[1] += b.seaportMesh.triangleCount; }
            if (b.hasBuilding)    { b.buildingMesh.drawSingle();    outStats[0]++; outStats[1] += b.buildingMesh.triangleCount; }
        }

        // Thin double-sided poles, catenary conductors, signs, and interactive barriers
        glDisable(GL_CULL_FACE);
        for (auto& b : cellBundles_) {
            if (b.cellKey < 0 || frameStamp - b.lastUsedFrame > 16) continue;
            setCellModel(b.cellOriginX, b.cellOriginZ);
            glUniformMatrix4fv(locRoadModel_, 1, GL_FALSE, modelM);
            if (b.hasPowerGrid)   { b.powerGridMesh.drawSingle();   outStats[0]++; outStats[1] += b.powerGridMesh.triangleCount; }
            if (b.hasFurniture)   { b.furnitureMesh.drawSingle();   outStats[0]++; outStats[1] += b.furnitureMesh.triangleCount; }
            if (b.hasInteractive) { b.interactiveMesh.drawSingle(); outStats[0]++; outStats[1] += b.interactiveMesh.triangleCount; }
        }
        glEnable(GL_CULL_FACE);

        // Draw visible 3D Player Transit Rig oriented by Phase 05 6-DOF quaternion & zero-sink wheel contacts
        // Hide exterior opaque cab hull in C3 CABIN cockpit view so camera looks cleanly through windshield
        const bool inWorldScreen = (career_.screenMode == CareerScreenMode::IN_WORLD ||
                                    career_.screenMode == CareerScreenMode::PICKUP_JOB_BOARD);
        const bool hideCabForCockpit = inWorldScreen && !entryExit_.isOnFoot() && !entryExit_.isBusy() && (drivingCamView_ == 2);
        if (playerRigMesh_.indexCount > 0 && !hideCabForCockpit) {
            buildPlayerRigModelMatrix(offX, offY, offZ, modelM);
            glUniformMatrix4fv(locRoadModel_, 1, GL_FALSE, modelM);
            playerRigMesh_.drawSingle();
            outStats[0]++;
            outStats[1] += playerRigMesh_.triangleCount;
        }
        // Draw articulated 22-bone skinned driver character when walking on-foot (all 3 views incl. 1st-person body/legs) or climbing in/out
        if (inWorldScreen && (entryExit_.isOnFoot() || entryExit_.isBusy()) && driverRigMesh_.indexCount > 0) {
            const CharacterAnimState animSt = !entryExit_.isOnFoot() ? CharacterAnimState::SEATED_DRIVE :
                (playerMover_.state.horizSpeedMps > 4.2f ? CharacterAnimState::SPRINT :
                 (playerMover_.state.horizSpeedMps > 0.25f ? CharacterAnimState::WALK : CharacterAnimState::IDLE));
            playerSkinRig_.evaluateBonePalette(animSt, playerMover_.state.gaitPhase01, playerMover_.state.horizSpeedMps, &playerPoseOverride_);
            RichMeshData skinnedFrame;
            const bool hideHead = entryExit_.isOnFoot() && (onFootCamView_ == 1);
            playerSkinRig_.buildSkinnedRichMesh(hideHead, false, skinnedFrame);
            driverRigMesh_.uploadRichMesh(skinnedFrame);
            buildWorldYawPitchModelMatrix(targetX_, targetY_, targetZ_, playerYawRad_, 0.0, offX, offY, offZ, modelM);
            glUniformMatrix4fv(locRoadModel_, 1, GL_FALSE, modelM);
            driverRigMesh_.drawSingle();
            outStats[0]++;
            outStats[1] += driverRigMesh_.triangleCount;
        }

        // Draw dynamic per-wheel cylindrical meshes synced with suspension hub heights, steer, and spin
        if (wheelMesh_.indexCount > 0 &&
            activeVehicleClass_ != FleetVehicleClass::RAIL_TRAIN &&
            activeVehicleClass_ != FleetVehicleClass::FERRY_SHIP &&
            playerSuspension_.specs.size() == playerSuspension_.states.size()) {
            for (size_t wi = 0; wi < playerSuspension_.specs.size(); ++wi) {
                buildWheelModelMatrix(playerSuspension_.specs[wi], playerSuspension_.states[wi], offX, offY, offZ, modelM);
                glUniformMatrix4fv(locRoadModel_, 1, GL_FALSE, modelM);
                wheelMesh_.drawSingle();
                outStats[0]++;
                outStats[1] += wheelMesh_.triangleCount;
            }
        }

        // Draw moving AI freight consist & Phase 08 scheduled trains along European ballasted railway
        if (!phase08Initialized_ && ambientTrainInitialized_ && !ambientTrain_.cars.empty()) {
            for (size_t ci = 0; ci < ambientTrain_.cars.size(); ++ci) {
                const auto& car = ambientTrain_.cars[ci];
                const NativeGpuMesh& mesh = (ci == 0) ? aiTrainLocoMesh_ : aiTrainCarMesh_;
                if (mesh.indexCount <= 0) continue;
                buildWorldYawPitchModelMatrix(car.centerX, car.centerY, car.centerZ, car.yawRad, car.pitchRad, offX, offY, offZ, modelM);
                glUniformMatrix4fv(locRoadModel_, 1, GL_FALSE, modelM);
                mesh.drawSingle();
                outStats[0]++;
                outStats[1] += mesh.triangleCount;
            }
        }

        if (phase08Initialized_) {
            const float blinkPulse = (std::fmod(engineLoop_.totalSimTimeSec, 0.7) < 0.35) ? 1.0f : 0.0f;

            // 1. Mass-Scale Autonomous Road Vehicles (Ring0 + Ring1 + nearby Ring2 up to 850m)
            for (int32_t vi = 0; vi < trafficMass_.count; ++vi) {
                const double dxC = trafficMass_.posX[vi] - floatingOrigin_.cameraWorldPos.x;
                const double dzC = trafficMass_.posZ[vi] - floatingOrigin_.cameraWorldPos.z;
                if (dxC * dxC + dzC * dzC > 850.0 * 850.0) continue;

                const NativeGpuMesh* vMesh = &aiSedanMesh_;
                if (trafficMass_.archetype[vi] == TrafficArchetype::TRUCK) vMesh = &aiTruckMesh_;
                else if (trafficMass_.archetype[vi] == TrafficArchetype::BUS) vMesh = &aiBusMesh_;
                else if (trafficMass_.archetype[vi] == TrafficArchetype::MOTO) vMesh = &aiMotoMesh_;
                if (vMesh->indexCount <= 0) continue;

                buildWorldYawPitchModelMatrix(
                    trafficMass_.posX[vi], trafficMass_.posY[vi], trafficMass_.posZ[vi],
                    trafficMass_.yawRad[vi], static_cast<double>(trafficMass_.pitchRad[vi]),
                    offX, offY, offZ, modelM);
                glUniformMatrix4fv(locRoadModel_, 1, GL_FALSE, modelM);
                vMesh->drawSingle();
                outStats[0]++;
                outStats[1] += vMesh->triangleCount;

                // Animated Brake Lights / Turn Signals / Hazards for Ring0/Ring1 vehicles
                if (trafficMass_.lodTier[vi] != TrafficLodTier::RING2_SPLINE && aiSignalLampMesh_.indexCount > 0) {
                    const bool brk = (trafficMass_.braking[vi] != 0);
                    const bool lSig = (trafficMass_.leftSignal[vi] != 0 || trafficMass_.hazardBlinkers[vi] != 0) && (blinkPulse > 0.5f);
                    const bool rSig = (trafficMass_.rightSignal[vi] != 0 || trafficMass_.hazardBlinkers[vi] != 0) && (blinkPulse > 0.5f);
                    if (brk || lSig || rSig) {
                        const double fX = std::cos(trafficMass_.yawRad[vi]);
                        const double fZ = -std::sin(trafficMass_.yawRad[vi]);
                        const double rtX = -fZ, rtZ = fX;
                        const double rearOff = -0.5 * static_cast<double>(trafficMass_.lengthM[vi]);
                        const double latOff = static_cast<double>(trafficMass_.halfWidthM[vi]) * 0.78;
                        if (brk || lSig) {
                            buildWorldYawPitchModelMatrix(
                                trafficMass_.posX[vi] + fX * rearOff - rtX * latOff,
                                trafficMass_.posY[vi] + 0.72,
                                trafficMass_.posZ[vi] + fZ * rearOff - rtZ * latOff,
                                trafficMass_.yawRad[vi], 0.0, offX, offY, offZ, modelM);
                            glUniformMatrix4fv(locRoadModel_, 1, GL_FALSE, modelM);
                            aiSignalLampMesh_.drawSingle();
                            outStats[0]++; outStats[1] += aiSignalLampMesh_.triangleCount;
                        }
                        if (brk || rSig) {
                            buildWorldYawPitchModelMatrix(
                                trafficMass_.posX[vi] + fX * rearOff + rtX * latOff,
                                trafficMass_.posY[vi] + 0.72,
                                trafficMass_.posZ[vi] + fZ * rearOff + rtZ * latOff,
                                trafficMass_.yawRad[vi], 0.0, offX, offY, offZ, modelM);
                            glUniformMatrix4fv(locRoadModel_, 1, GL_FALSE, modelM);
                            aiSignalLampMesh_.drawSingle();
                            outStats[0]++; outStats[1] += aiSignalLampMesh_.triangleCount;
                        }
                    }
                }
            }

            // 2. Scheduled Continental Trains (8 consists, LOD2 merged ribbon >650m)
            for (const auto& t : railScheduler_.trains) {
                if (t.cars.empty()) continue;
                const double distCam = std::hypot(t.cars[0].centerX - floatingOrigin_.cameraWorldPos.x,
                                                  t.cars[0].centerZ - floatingOrigin_.cameraWorldPos.z);
                if (distCam > 1800.0) continue;
                const bool lod2 = (distCam > RailSchedulerSystem::kDistantLod2RadiusM);
                for (size_t ci = 0; ci < t.cars.size(); ++ci) {
                    if (lod2 && (ci % 2 == 1)) continue;
                    const auto& car = t.cars[ci];
                    const NativeGpuMesh& mesh = (ci == 0) ? aiTrainLocoMesh_ : aiTrainCarMesh_;
                    if (mesh.indexCount <= 0) continue;
                    buildWorldYawPitchModelMatrix(car.centerX, car.centerY, car.centerZ, car.yawRad, car.pitchRad, offX, offY, offZ, modelM);
                    glUniformMatrix4fv(locRoadModel_, 1, GL_FALSE, modelM);
                    mesh.drawSingle();
                    outStats[0]++; outStats[1] += mesh.triangleCount;
                }
            }

            // 3. Scheduled Maritime Ro-Ro Ferries, Container Ships & River Barges (visible across 20km ocean)
            for (const auto& v : maritimeScheduler_.vessels) {
                const double dSea = std::hypot(v.posX - floatingOrigin_.cameraWorldPos.x,
                                               v.posZ - floatingOrigin_.cameraWorldPos.z);
                if (dSea > 9500.0) continue;
                const NativeGpuMesh& m = (v.kind == MaritimeVesselKind::RORO_FERRY) ? aiFerryShipMesh_ :
                    (v.kind == MaritimeVesselKind::CONTAINER_SHIP ? aiCargoShipMesh_ : aiBargeMesh_);
                if (m.indexCount <= 0) continue;
                buildWorldYawPitchModelMatrix(v.posX, v.posY, v.posZ, v.yawRad, 0.0, offX, offY, offZ, modelM);
                glUniformMatrix4fv(locRoadModel_, 1, GL_FALSE, modelM);
                m.drawSingle();
                outStats[0]++; outStats[1] += m.triangleCount;
            }

            // 4. Air Traffic Corridors, ILS Pattern Airliners & High-Altitude Cruise Contrails
            for (const auto& fl : airTraffic_.flights) {
                const double dAir = std::hypot(fl.posX - floatingOrigin_.cameraWorldPos.x,
                                               fl.posZ - floatingOrigin_.cameraWorldPos.z);
                if (dAir < 12000.0 && aiAirlinerMesh_.indexCount > 0) {
                    buildWorldYawPitchModelMatrix(fl.posX, fl.posY, fl.posZ, fl.yawRad, fl.pitchRad, offX, offY, offZ, modelM);
                    glUniformMatrix4fv(locRoadModel_, 1, GL_FALSE, modelM);
                    aiAirlinerMesh_.drawSingle();
                    outStats[0]++; outStats[1] += aiAirlinerMesh_.triangleCount;
                    if (aiSignalLampMesh_.indexCount > 0 && fl.beaconStrobePhase < 0.20f) {
                        buildWorldYawPitchModelMatrix(fl.posX, fl.posY + 4.5, fl.posZ, fl.yawRad, 0.0, offX, offY, offZ, modelM);
                        glUniformMatrix4fv(locRoadModel_, 1, GL_FALSE, modelM);
                        aiSignalLampMesh_.drawSingle();
                    }
                    if (!fl.contrailPts.empty() && aiSignalLampMesh_.indexCount > 0) {
                        for (size_t cpi = 0; cpi < fl.contrailPts.size(); cpi += 2) {
                            const auto& cp = fl.contrailPts[cpi];
                            buildWorldYawPitchModelMatrix(cp.x, cp.y, cp.z, fl.yawRad, 0.0, offX, offY, offZ, modelM);
                            for (int r = 0; r < 3; ++r) {
                                modelM[r * 4 + 0] *= 3.8f;
                                modelM[r * 4 + 1] *= 1.4f;
                                modelM[r * 4 + 2] *= 3.8f;
                            }
                            glUniformMatrix4fv(locRoadModel_, 1, GL_FALSE, modelM);
                            aiSignalLampMesh_.drawSingle();
                            outStats[0]++; outStats[1] += aiSignalLampMesh_.triangleCount;
                        }
                    }
                }
            }

            // 5. Multimodal Port Cranes, Straddle Carriers & Forklifts + Hoisted ISO Containers
            for (const auto& u : terminalMachinery_.units) {
                if (u.pausedCulled) continue;
                if (u.kind == TerminalMachineKind::STS_GANTRY_CRANE && aiCraneFrameMesh_.indexCount > 0) {
                    buildWorldYawPitchModelMatrix(u.posX, u.posY, u.posZ, u.yawRad, 0.0, offX, offY, offZ, modelM);
                    glUniformMatrix4fv(locRoadModel_, 1, GL_FALSE, modelM);
                    aiCraneFrameMesh_.drawSingle();
                    outStats[0]++; outStats[1] += aiCraneFrameMesh_.triangleCount;
                } else if (aiContainerBoxMesh_.indexCount > 0) {
                    buildWorldYawPitchModelMatrix(u.posX, u.posY, u.posZ, u.yawRad, 0.0, offX, offY, offZ, modelM);
                    glUniformMatrix4fv(locRoadModel_, 1, GL_FALSE, modelM);
                    aiContainerBoxMesh_.drawSingle();
                    outStats[0]++; outStats[1] += aiContainerBoxMesh_.triangleCount;
                }
                if (u.carryingContainer && aiContainerBoxMesh_.indexCount > 0) {
                    buildWorldYawPitchModelMatrix(u.containerX, u.containerY, u.containerZ, u.yawRad, 0.0, offX, offY, offZ, modelM);
                    glUniformMatrix4fv(locRoadModel_, 1, GL_FALSE, modelM);
                    aiContainerBoxMesh_.drawSingle();
                    outStats[0]++; outStats[1] += aiContainerBoxMesh_.triangleCount;
                }
            }

            // 6. Speed Camera Radar Gantries + Railway Crossing Twin Red Warning Lamps
            if (aiSpeedCamMesh_.indexCount > 0) {
                for (const auto& cam : trafficLaw_.cameras) {
                    const double dCam = std::hypot(cam.x - floatingOrigin_.cameraWorldPos.x,
                                                   cam.z - floatingOrigin_.cameraWorldPos.z);
                    if (dCam > 420.0) continue;
                    buildWorldYawPitchModelMatrix(cam.x, cam.y, cam.z, cam.yawRad, 0.0, offX, offY, offZ, modelM);
                    glUniformMatrix4fv(locRoadModel_, 1, GL_FALSE, modelM);
                    aiSpeedCamMesh_.drawSingle();
                    outStats[0]++; outStats[1] += aiSpeedCamMesh_.triangleCount;
                    if (cam.flashTimerSec > 0.0f && aiSignalLampMesh_.indexCount > 0) {
                        buildWorldYawPitchModelMatrix(cam.x, cam.y + 4.1, cam.z, cam.yawRad, 0.0, offX, offY, offZ, modelM);
                        for (int r = 0; r < 3; ++r) {
                            modelM[r * 4 + 0] *= 2.4f; modelM[r * 4 + 1] *= 2.4f; modelM[r * 4 + 2] *= 2.4f;
                        }
                        glUniformMatrix4fv(locRoadModel_, 1, GL_FALSE, modelM);
                        aiSignalLampMesh_.drawSingle();
                    }
                }
            }
            if (aiSignalLampMesh_.indexCount > 0) {
                for (const auto& lc : intersections_.crossings) {
                    if (!lc.warningLightsActive) continue;
                    const double dLc = std::hypot(lc.x - floatingOrigin_.cameraWorldPos.x,
                                                  lc.z - floatingOrigin_.cameraWorldPos.z);
                    if (dLc > 420.0) continue;
                    const float lampXOff = lc.flashAltState ? -1.4f : 1.4f;
                    buildWorldYawPitchModelMatrix(lc.x + lampXOff, lc.y + 2.8, lc.z + 5.2, 0.0, 0.0, offX, offY, offZ, modelM);
                    for (int r = 0; r < 3; ++r) {
                        modelM[r * 4 + 0] *= 1.8f; modelM[r * 4 + 1] *= 1.8f; modelM[r * 4 + 2] *= 1.8f;
                    }
                    glUniformMatrix4fv(locRoadModel_, 1, GL_FALSE, modelM);
                    aiSignalLampMesh_.drawSingle();
                }
            }
        }

        // Phase 07 Tasks 07.07 & 07.08: Draw Living Pedestrians (LOD0 <=28m, LOD1 28-150m)
        if (inWorldScreen && pedCrowdInitialized_ && pedLod1Mesh_.indexCount > 0) {
            for (int32_t pi : pedMass_.lod0Indices) {
                if (pi < 0 || pi >= pedMass_.activeCount) continue;
                const double fallPitch = (pedMass_.state[pi] == PedestrianAiState::RAGDOLL_STRUCK) ? 1.48 : 0.0;
                buildWorldYawPitchModelMatrix(pedMass_.posX[pi], pedMass_.posY[pi], pedMass_.posZ[pi],
                                              static_cast<double>(pedMass_.yawRad[pi]), fallPitch,
                                              offX, offY, offZ, modelM);
                glUniformMatrix4fv(locRoadModel_, 1, GL_FALSE, modelM);
                pedLod1Mesh_.drawSingle();
                outStats[0]++;
                outStats[1] += pedLod1Mesh_.triangleCount;
            }
            for (int32_t pi : pedMass_.lod1Indices) {
                if (pi < 0 || pi >= pedMass_.activeCount) continue;
                buildWorldYawPitchModelMatrix(pedMass_.posX[pi], pedMass_.posY[pi], pedMass_.posZ[pi],
                                              static_cast<double>(pedMass_.yawRad[pi]), 0.0,
                                              offX, offY, offZ, modelM);
                glUniformMatrix4fv(locRoadModel_, 1, GL_FALSE, modelM);
                pedLod1Mesh_.drawSingle();
                outStats[0]++;
                outStats[1] += pedLod1Mesh_.triangleCount;
            }
        }

        // Phase 07 Task 07.09: Draw Seated AI Drivers inside passing traffic & train locomotive (< 65m)
        if (inWorldScreen && aiDriverMesh_.indexCount > 0 && !visibleAiDrivers_.empty()) {
            for (const auto& drv : visibleAiDrivers_) {
                GwtsAiDriverVisuals::buildInstanceModelMatrix(drv, offX, offY, offZ, modelM);
                glUniformMatrix4fv(locRoadModel_, 1, GL_FALSE, modelM);
                aiDriverMesh_.drawSingle();
                outStats[0]++;
                outStats[1] += aiDriverMesh_.triangleCount;
            }
        }

        // Phase 07 Task 07.06: Draw Bezier Fuel Dispenser Hose Ribbon when grabbing / pumping
        if (inWorldScreen && walkaround_.fuel.stage != FuelHoseStage::IDLE) {
            RichMeshData hoseMesh;
            if (walkaround_.buildFuelHoseRichMesh(offX, offY, offZ, hoseMesh)) {
                fuelHoseMesh_.uploadRichMesh(hoseMesh);
                const float ident[16] = {
                    1.0f, 0.0f, 0.0f, 0.0f,
                    0.0f, 1.0f, 0.0f, 0.0f,
                    0.0f, 0.0f, 1.0f, 0.0f,
                    0.0f, 0.0f, 0.0f, 1.0f
                };
                glUniformMatrix4fv(locRoadModel_, 1, GL_FALSE, ident);
                fuelHoseMesh_.drawSingle();
                outStats[0]++;
                outStats[1] += fuelHoseMesh_.triangleCount;
            }
        }

        // Draw 3D European Garage / Showroom House enclosing turntable when on Home Hub or Showroom
        if (worldPostInitApplied_ && showroomHouseMesh_.indexCount > 0 &&
            (career_.screenMode == CareerScreenMode::HOME_HUB ||
             career_.screenMode == CareerScreenMode::SHOWROOM ||
             (career_.screenMode == CareerScreenMode::EUROPE_MAP_MODAL &&
              europeMapReturnMode_ == CareerScreenMode::HOME_HUB))) {
            GroundHit ghHit{};
            world_.sampleGroundSurface(GwtsCareerSystem::kShowroomTurntableX, GwtsCareerSystem::kShowroomTurntableZ,
                                       ContinentalTerrainWorld::kNoRefY, GroundLayerMask::ALL_SOLID, ghHit);
            const double ghY = std::isfinite(ghHit.hitY) ? ghHit.hitY : 14.0;
            buildWorldYawPitchModelMatrix(GwtsCareerSystem::kShowroomTurntableX, ghY, GwtsCareerSystem::kShowroomTurntableZ,
                                          0.0, 0.0, offX, offY, offZ, modelM);
            glUniformMatrix4fv(locRoadModel_, 1, GL_FALSE, modelM);
            showroomHouseMesh_.drawSingle();
            outStats[0]++;
            outStats[1] += showroomHouseMesh_.triangleCount;
        }

        // Draw highlighted 3D HQ Pickup Bay & Active Freight Destination Unload Bay markers
        if (worldPostInitApplied_ && bayMarkerMesh_.indexCount > 0 &&
            (career_.screenMode == CareerScreenMode::IN_WORLD ||
             career_.screenMode == CareerScreenMode::PICKUP_JOB_BOARD)) {
            GroundHit bayHit{};
            const double pBayX = career_.activePickupBayX();
            const double pBayZ = career_.activePickupBayZ();
            world_.sampleGroundSurface(pBayX, pBayZ,
                                       ContinentalTerrainWorld::kNoRefY, GroundLayerMask::ALL_SOLID, bayHit);
            const double bayY = std::isfinite(bayHit.hitY) ? bayHit.hitY : 14.0;
            buildWorldYawPitchModelMatrix(pBayX, bayY + 0.03, pBayZ,
                                          0.0, 0.0, offX, offY, offZ, modelM);
            glUniformMatrix4fv(locRoadModel_, 1, GL_FALSE, modelM);
            bayMarkerMesh_.drawSingle();
            outStats[0]++;
            outStats[1] += bayMarkerMesh_.triangleCount;

            if (career_.hasActiveJob) {
                GroundHit destHit{};
                world_.sampleGroundSurface(career_.activeJob.destX, career_.activeJob.destZ,
                                           ContinentalTerrainWorld::kNoRefY, GroundLayerMask::ALL_SOLID, destHit);
                const double destY = std::isfinite(destHit.hitY) ? destHit.hitY : 14.0;
                buildWorldYawPitchModelMatrix(career_.activeJob.destX, destY + 0.03, career_.activeJob.destZ,
                                              0.0, 0.0, offX, offY, offZ, modelM);
                glUniformMatrix4fv(locRoadModel_, 1, GL_FALSE, modelM);
                bayMarkerMesh_.drawSingle();
                outStats[0]++;
                outStats[1] += bayMarkerMesh_.triangleCount;
            }
        }
    }

    // Wind-swaying 3D trees & meadow grass
    const GLuint folProg = shaderCache_.getIfCompiled(ShaderFeatures::FOLIAGE_WIND);
    if (folProg) {
        if (locFoliageModel_ < 0) {
            locFoliageModel_ = glGetUniformLocation(folProg, "uModel");
            locWindParams_   = glGetUniformLocation(folProg, "uWindParams");
        }
        glDisable(GL_CULL_FACE);
        glUseProgram(folProg);
        glUniform4f(locWindParams_, simWindDirX_, simWindDirZ_, simWindSpeed_, static_cast<float>(engineLoop_.totalSimTimeSec));
        for (auto& b : cellBundles_) {
            if (b.cellKey < 0 || !b.hasFoliage || frameStamp - b.lastUsedFrame > 16) continue;
            setCellModel(b.cellOriginX, b.cellOriginZ);
            glUniformMatrix4fv(locFoliageModel_, 1, GL_FALSE, modelM);
            b.foliageMesh.drawSingle();
            outStats[0]++; outStats[1] += b.foliageMesh.triangleCount;
        }
        glEnable(GL_CULL_FACE);
    }

    // Surface road decals (crosswalks, stop lines, arrows, oil stains, ABS tire skids)
    const GLuint decalProg = shaderCache_.getIfCompiled(ShaderFeatures::DECAL_OVERLAY);
    if (decalProg) {
        if (locDecalModel_ < 0) {
            locDecalModel_ = glGetUniformLocation(decalProg, "uModel");
        }
        glEnable(GL_BLEND);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
        glEnable(GL_POLYGON_OFFSET_FILL);
        glPolygonOffset(-1.0f, -2.0f);
        glDepthMask(GL_FALSE);
        glUseProgram(decalProg);
        for (auto& b : cellBundles_) {
            if (b.cellKey < 0 || !b.hasDecal || frameStamp - b.lastUsedFrame > 16) continue;
            setCellModel(b.cellOriginX, b.cellOriginZ);
            glUniformMatrix4fv(locDecalModel_, 1, GL_FALSE, modelM);
            b.decalMesh.drawSingle();
            outStats[0]++; outStats[1] += b.decalMesh.triangleCount;
        }
        glDepthMask(GL_TRUE);
        glDisable(GL_POLYGON_OFFSET_FILL);
        glDisable(GL_BLEND);
    }

    const GLuint waterProg = shaderCache_.getIfCompiled(ShaderFeatures::SINGLE_LAYER_WATER);
    if (waterProg) {
        if (locWaterModel_ < 0) {
            locWaterModel_ = glGetUniformLocation(waterProg, "uModel");
        }
        glEnable(GL_BLEND);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
        glUseProgram(waterProg);
        for (auto& b : cellBundles_) {
            if (b.cellKey < 0 || !b.hasWater || frameStamp - b.lastUsedFrame > 16) continue;
            setCellModel(b.cellOriginX, b.cellOriginZ);
            glUniformMatrix4fv(locWaterModel_, 1, GL_FALSE, modelM);
            b.waterMesh.drawSingle();
            outStats[0] += 1; outStats[1] += b.waterMesh.triangleCount;
        }
        glDisable(GL_BLEND);
    }
}

void GwtsNativeEngine::evaluateGroundedProps(float projY) {
    for (auto& b : nearBatchers_) b.beginBatch();
    for (auto& b : farBatchers_) b.beginBatch();

    for (auto& c : worldProps_) {
        const int idx = static_cast<int>(c.meshKind);
        switch (virtualGeo_.evaluateCluster(c, floatingOrigin_.cameraWorldPos.x, floatingOrigin_.cameraWorldPos.y, floatingOrigin_.cameraWorldPos.z, projY, lodBias_)) {
            case LodTier::LOD0_NEAR:
            case LodTier::LOD1_MID:
                nearBatchers_[idx].pushInstance(floatingOrigin_, c);
                break;
            case LodTier::LOD2_FAR:
                nearBatchers_[idx].pushInstance(floatingOrigin_, c);
                farBatchers_[idx].pushInstance(floatingOrigin_, c);
                break;
            case LodTier::LOD3_HLOD:
                farBatchers_[idx].pushInstance(floatingOrigin_, c);
                break;
            case LodTier::CULLED:
                break;
        }
    }
}

void GwtsNativeEngine::stageSplashRgba(std::vector<uint8_t> rgba, int32_t w, int32_t h) {
    std::lock_guard<std::mutex> lock(careerSyncMutex_);
    pendingSplashRgba_ = std::move(rgba);
    pendingSplashW_ = w;
    pendingSplashH_ = h;
    hasPendingSplash_ = !pendingSplashRgba_.empty() && w > 0 && h > 0;
}

void GwtsNativeEngine::stageFontAtlasRgba(std::vector<uint8_t> rgba, int32_t w, int32_t h, const float* advances96, int32_t advCount) {
    std::lock_guard<std::mutex> lock(careerSyncMutex_);
    pendingFontAtlasRgba_ = std::move(rgba);
    pendingFontAtlasW_ = w;
    pendingFontAtlasH_ = h;
    pendingFontAdvance_.fill(0.60f);
    if (advances96 && advCount > 0) {
        const int32_t cpy = std::min(96, advCount);
        for (int32_t i = 0; i < cpy; ++i) {
            pendingFontAdvance_[i] = advances96[i];
        }
    }
    hasPendingFontAtlas_ = !pendingFontAtlasRgba_.empty() && w > 0 && h > 0;
}

void GwtsNativeEngine::stageCareerJson(std::string json) {
    std::lock_guard<std::mutex> lock(careerSyncMutex_);
    pendingCareerJson_ = std::move(json);
    hasPendingCareerJson_ = !pendingCareerJson_.empty();
}

void GwtsNativeEngine::stageAuthState(bool signedIn, std::string uid, std::string displayName, bool hasSave) {
    std::lock_guard<std::mutex> lock(careerSyncMutex_);
    pendingSignedIn_ = signedIn;
    pendingUid_ = std::move(uid);
    pendingDisplayName_ = std::move(displayName);
    pendingHasSave_ = hasSave;
    pendingAuthDirty_ = true;
}

std::string GwtsNativeEngine::snapshotCareerJson() const {
    std::lock_guard<std::mutex> lock(careerSyncMutex_);
    return cachedCareerJson_;
}

std::string GwtsNativeEngine::pollCareerAction() {
    std::lock_guard<std::mutex> lock(careerSyncMutex_);
    if (outgoingCareerActions_.empty()) return {};
    std::string act = std::move(outgoingCareerActions_.front());
    outgoingCareerActions_.pop_front();
    return act;
}

void GwtsNativeEngine::enqueueCareerAction(const std::string& action) {
    std::lock_guard<std::mutex> lock(careerSyncMutex_);
    if (outgoingCareerActions_.size() < 16) {
        outgoingCareerActions_.push_back(action);
    }
}

void GwtsNativeEngine::refreshCareerJsonCache() {
    const std::string snap = career_.toSaveJson(
        targetX_, targetY_, targetZ_,
        playerYawRad_ * (180.0 / kPi),
        static_cast<int32_t>(activeVehicleClass_),
        static_cast<int32_t>(inputMapper_.settings().steeringInputMode),
        inputMapper_.settings().pedalSwapLeftRight,
        inputMapper_.settings().invertYAxis,
        inputMapper_.settings().steeringSensitivity,
        targetFpsMode_,
        cameraPassMode_,
        static_cast<int32_t>(weatherPreset_),
        static_cast<int32_t>(preferredTransMode_)
    );
    std::lock_guard<std::mutex> lock(careerSyncMutex_);
    cachedCareerJson_ = snap;
}

void GwtsNativeEngine::enqueueCareerSave() {
    refreshCareerJsonCache();
    std::string jsonCopy;
    {
        std::lock_guard<std::mutex> lock(careerSyncMutex_);
        jsonCopy = cachedCareerJson_;
    }
    enqueueCareerAction("SAVE_CAREER:" + jsonCopy);
}

void GwtsNativeEngine::syncShowroomIndexToClass(FleetVehicleClass cls) {
    const auto& cat = career_.catalog();
    for (int32_t i = 0; i < static_cast<int32_t>(cat.size()); ++i) {
        if (cat[i].vehicleClass == cls) {
            career_.showroomIndex = i;
            return;
        }
    }
}

void GwtsNativeEngine::spawnInWorldAtCity(int32_t cityIdx, FleetVehicleClass cls) {
    const auto& cities = GwtsCareerSystem::europeCities();
    const int idx = std::clamp(cityIdx, 0, GwtsCareerSystem::kEuropeCityCount - 1);
    const auto& city = cities[idx];

    activeVehicleClass_ = cls;
    career_.generateOffers();
    syncShowroomIndexToClass(cls);
    showroomPreviewClass_ = static_cast<FleetVehicleClass>(-1);
    showNativeProfiler_ = false;
    showNativeFastTravel_ = false;
    showNativeEnvPanel_ = false;
    showNativeSettings_ = false;
    confirmResetArmed_ = false;

    if (cls == FleetVehicleClass::FERRY_SHIP) {
        targetX_ = -7100.0;
        targetZ_ = 0.0;
        playerYawRad_ = kPi;
        orbitYawRad_ = 0.0;
        orbitPitchRad_ = 0.24;
        orbitDistM_ = 95.0;
        switchFleetClass(cls, true);
        return;
    }
    if (cls == FleetVehicleClass::AIRPLANE) {
        targetX_ = -3200.0;
        targetZ_ = HubAirport::kRunwayCenterZ;
        playerYawRad_ = 0.0;
        orbitYawRad_ = kPi;
        orbitPitchRad_ = 0.24;
        orbitDistM_ = 48.0;
        switchFleetClass(cls, true);
        return;
    }
    if (cls == FleetVehicleClass::RAIL_TRAIN) {
        switchFleetClass(cls, true);
        return;
    }

    targetX_ = city.worldX;
    targetZ_ = city.worldZ;
    playerYawRad_ = 0.0;
    orbitYawRad_ = kPi;
    orbitPitchRad_ = 0.24;
    orbitDistM_ = 22.0;
    switchFleetClass(cls, false);
}

void GwtsNativeEngine::onDrawFrame(float thermalHeadroom) {
    const int64_t frameStartNs = nowNanos();
    frameCounter_++;
    bool didTeleport = false;

    // Drain staged splash image, AA font atlas, Firebase Auth status, and Cloud/Local Career JSON cleanly on GLThread
    {
        std::vector<uint8_t> splashBytes;
        int32_t spW = 0, spH = 0;
        std::vector<uint8_t> fontBytes;
        int32_t faW = 0, faH = 0;
        std::array<float, 96> fontAdv{};
        bool applyAuth = false, signedIn = false, hasSave = false;
        std::string uid, displayName, careerJson;
        {
            std::lock_guard<std::mutex> lock(careerSyncMutex_);
            if (hasPendingSplash_) {
                splashBytes = std::move(pendingSplashRgba_);
                spW = pendingSplashW_;
                spH = pendingSplashH_;
                hasPendingSplash_ = false;
            }
            if (hasPendingFontAtlas_) {
                fontBytes = std::move(pendingFontAtlasRgba_);
                faW = pendingFontAtlasW_;
                faH = pendingFontAtlasH_;
                fontAdv = pendingFontAdvance_;
                hasPendingFontAtlas_ = false;
            }
            if (pendingAuthDirty_) {
                applyAuth = true;
                signedIn = pendingSignedIn_;
                uid = pendingUid_;
                displayName = pendingDisplayName_;
                hasSave = pendingHasSave_;
                pendingAuthDirty_ = false;
            }
            if (hasPendingCareerJson_) {
                careerJson = std::move(pendingCareerJson_);
                hasPendingCareerJson_ = false;
            }
        }
        if (!splashBytes.empty()) {
            slateBatcher_.uploadSplashTextureRgba(splashBytes.data(), spW, spH);
        }
        if (!fontBytes.empty()) {
            const float capRatio = (fontAdv[95] > 0.25f && fontAdv[95] < 0.85f) ? fontAdv[95] : (31.0f / 64.0f);
            slateBatcher_.uploadCustomFontAtlasRgba(fontBytes.data(), faW, faH, fontAdv.data(),
                                                    capRatio, 8.0f / 64.0f, 15.0f / 64.0f);
        }
        if (applyAuth) {
            career_.googleSignedIn = signedIn;
            career_.googleUid = std::move(uid);
            career_.googleDisplayName = std::move(displayName);
            career_.hasSavedCareer = hasSave;
        }
        if (!careerJson.empty()) {
            double wx = targetX_, wy = targetY_, wz = targetZ_, yawDeg = 0.0, steerSens = 1.0;
            int32_t clsInt = static_cast<int32_t>(activeVehicleClass_);
            int32_t steerModeInt = static_cast<int32_t>(inputMapper_.settings().steeringInputMode);
            int32_t fpsInt = targetFpsMode_;
            int32_t camInt = cameraPassMode_;
            int32_t weatherInt = static_cast<int32_t>(weatherPreset_);
            int32_t transModeInt = static_cast<int32_t>(preferredTransMode_);
            bool pedalSwap = inputMapper_.settings().pedalSwapLeftRight;
            bool invertY = inputMapper_.settings().invertYAxis;

            if (career_.applySaveJson(careerJson, wx, wy, wz, yawDeg, clsInt, steerModeInt,
                                      pedalSwap, invertY, steerSens, fpsInt, camInt, weatherInt, &transModeInt)) {
                inputMapper_.setSteeringMode(static_cast<SteeringInputMode>(steerModeInt));
                inputMapper_.settingsMutable().pedalSwapLeftRight = pedalSwap;
                inputMapper_.settingsMutable().invertYAxis = invertY;
                inputMapper_.settingsMutable().steeringSensitivity = steerSens;
                inputMapper_.settingsMutable().clamp();
                targetFpsMode_ = fpsInt;
                effectiveFpsMode_ = fpsInt;
                cameraPassMode_ = camInt;
                weatherPreset_ = static_cast<WeatherPreset>(weatherInt);
                preferredTransMode_ = static_cast<TransmissionMode>(std::clamp(transModeInt, 0, 3));
                activeVehicleClass_ = static_cast<FleetVehicleClass>(clsInt);
                playerPowertrainProf_ = PowertrainSystem::getProfile(
                    activeVehicleClass_ == FleetVehicleClass::CITY_BUS ? PowertrainClass::BUS_360HP :
                    (activeVehicleClass_ == FleetVehicleClass::EXECUTIVE_SEDAN ? PowertrainClass::SEDAN_TURBO_260HP :
                    (activeVehicleClass_ == FleetVehicleClass::DELIVERY_VAN || activeVehicleClass_ == FleetVehicleClass::MINIVAN ? PowertrainClass::VAN_DIESEL_150HP :
                    (activeVehicleClass_ == FleetVehicleClass::MOTORCYCLE ? PowertrainClass::MOTO_140HP : PowertrainClass::SCANIA_V8_730HP))));
                playerPowertrain_.mode = PowertrainSystem::sanitizeModeForClass(playerPowertrainProf_.klass, preferredTransMode_);
                syncShowroomIndexToClass(activeVehicleClass_);
                showroomPreviewClass_ = static_cast<FleetVehicleClass>(-1);
                if (career_.ownedMask == 0) {
                    career_.markVehicleOwned(FleetVehicleClass::SEMI_TRUCK);
                }
                targetX_ = wx;
                targetY_ = wy;
                targetZ_ = wz;
                playerYawRad_ = yawDeg * (kPi / 180.0);
                if (worldPostInitApplied_) {
                    rebuildPlayerVehicleMesh(activeVehicleClass_);
                    initPlayerPhysicsAt(targetX_, targetY_, targetZ_, playerYawRad_);
                    worldPartition_.teleportAndBarrier(targetX_, targetZ_, frameCounter_);
                    didTeleport = true;
                }
                refreshHudLayout();
                refreshCareerJsonCache();
            }
        }
    }

    inputRing_.drainAll([&](const NativeInputEvent& ev) {
        switch (ev.type) {
            case InputActionType::TOUCH_DOWN:
                handleTouchDown(ev.intArg, static_cast<float>(ev.arg0), static_cast<float>(ev.arg1));
                break;
            case InputActionType::TOUCH_MOVE:
                handleTouchMove(ev.intArg, static_cast<float>(ev.arg0), static_cast<float>(ev.arg1));
                break;
            case InputActionType::TOUCH_UP:
                handleTouchUp(ev.intArg, static_cast<float>(ev.arg0), static_cast<float>(ev.arg1));
                break;
            case InputActionType::ORBIT_DELTA:
                playerHasInteracted_ = true;
                manualOrbitCooldownSec_ = 2.2;
                orbitYawRad_ += ev.arg0 * 0.0055;
                orbitPitchRad_ = std::clamp(orbitPitchRad_ + ev.arg1 * 0.0045, 0.05, 1.32);
                break;
            case InputActionType::ZOOM_DELTA:
                playerHasInteracted_ = true;
                orbitDistM_ = std::clamp(orbitDistM_ + ev.arg0, 10.0, 420.0);
                break;
            case InputActionType::MOVE_INPUT:
                playerHasInteracted_ = true;
                moveStrafe_ = std::clamp(ev.arg0, -1.0, 1.0);
                moveForward_ = std::clamp(ev.arg1, -1.0, 1.0);
                break;
            case InputActionType::TELEPORT: {
                targetX_ = ev.arg0;
                targetZ_ = ev.arg2;
                if (ev.intArg > 0) {
                    const double headingRad = (static_cast<double>((ev.intArg - 1) % 360)) * (kPi / 180.0);
                    playerYawRad_ = headingRad;
                    orbitYawRad_ = kPi - playerYawRad_;
                }
                speedMps_ = 0.0;
                if (worldPostInitApplied_) {
                    const double refHint = (ev.arg1 > -999.0 && std::isfinite(ev.arg1)) ? (ev.arg1 + 2.0) : ContinentalTerrainWorld::kNoRefY;
                    world_.sampleGroundSurface(targetX_, targetZ_, refHint, GroundLayerMask::ALL_WITH_WATER, groundHit_);
                    targetY_ = std::isfinite(groundHit_.hitY) ? groundHit_.hitY : 14.0;
                    initPlayerPhysicsAt(targetX_, targetY_, targetZ_, playerYawRad_);
                    worldPartition_.teleportAndBarrier(targetX_, targetZ_, frameCounter_);
                    didTeleport = true;
                } else {
                    targetY_ = (ev.arg1 > -999.0 && std::isfinite(ev.arg1)) ? ev.arg1 : 14.0;
                }
                break;
            }
            case InputActionType::TOGGLE_PAUSE:
                if (engineLoop_.isPaused) engineLoop_.resume(frameStartNs);
                else engineLoop_.pause();
                break;
            case InputActionType::SET_CAMERA_PASS_MODE:
                cameraPassMode_ = std::clamp(ev.intArg, 0, 2);
                break;
            case InputActionType::SET_TARGET_FPS_MODE:
                targetFpsMode_ = std::clamp(ev.intArg, 0, 2);
                effectiveFpsMode_ = targetFpsMode_;
                break;
            case InputActionType::SET_DISPLAY_METRICS:
                displayDensity_ = static_cast<float>(ev.arg0);
                safeLeft_ = static_cast<float>(ev.arg1);
                safeTop_ = static_cast<float>(ev.arg2);
                refreshHudLayout();
                break;
            case InputActionType::SET_SAFE_INSETS:
                safeRight_ = static_cast<float>(ev.arg0);
                safeBottom_ = static_cast<float>(ev.arg1);
                refreshHudLayout();
                break;
            case InputActionType::TILT_STEER_INPUT:
                latestTiltRollRad_ = ev.arg0;
                rawInput_.tiltRollRad = ev.arg0;
                break;
            default:
                break;
        }
    });

    // Progressive shader & GPU resource warmup after Frame 1 swaps cleanly (< 15ms)
    if (frameCounter_ > 1) {
        shaderCache_.prewarmOneSecondary();
        if (gpuWarmupStage_ == 0) {
            skyLut_.init();
            skyBounceGi_.init();
            weatherEngine_.init();
            buildPropUnitMeshes();
            gpuWarmupStage_ = 1;
        } else if (gpuWarmupStage_ == 1) {
            cloudLayer_.init();
            gpuWarmupStage_ = 2;
        } else if (gpuWarmupStage_ == 2) {
            wetnessFx_.init();
            shadowCsm_.init();
            sideMirrorRenderer_.init();
            gpuWarmupStage_ = 3;
        }
    }

    // Check async CPU world completion and finalize GPU uploads on GLThread
    if (!worldPostInitApplied_ && worldInitDone_.load(std::memory_order_acquire)) {
        if (worldInitThread_.joinable()) {
            worldInitThread_.join();
        }
        world_.sampleGroundSurface(targetX_, targetZ_, ContinentalTerrainWorld::kNoRefY, GroundLayerMask::ALL_WITH_WATER, groundHit_);
        targetY_ = std::isfinite(groundHit_.hitY) ? groundHit_.hitY : 14.0;
        initPlayerPhysicsAt(targetX_, targetY_, targetZ_, playerYawRad_);
        worldPartition_.teleportAndBarrier(targetX_, targetZ_, frameCounter_);
        waterfallFx_.init(world_);
        if (!farContinentCpuMesh_.empty()) {
            farContinentMesh_.uploadRichMesh(farContinentCpuMesh_);
            farContinentCpuMesh_.vertices10.clear();
            farContinentCpuMesh_.vertices10.shrink_to_fit();
            farContinentCpuMesh_.indices.clear();
            farContinentCpuMesh_.indices.shrink_to_fit();
            farContinentUploaded_ = true;
        }
        if (!ambientTrainInitialized_) {
            ambientTrain_.configureFreightConsist(world_.railNetwork, 7, 320.0);
            ambientTrain_.throttleNotch = 5;
            ambientTrainInitialized_ = true;
        }
        if (!pedCrowdInitialized_) {
            pedMass_.initCityCrowds(world_, &urbanBuilder_, GwtsPedestrianMassSystem::kMaxPedestrians);
            pedCrowdInitialized_ = true;
        }
        if (!phase08Initialized_) {
            intersections_.initFromWorld(world_);
            trafficMass_.init(world_, TrafficMassSoA::kDefaultVehicles);
            railScheduler_.initFromWorld(world_);
            maritimeScheduler_.initFromWorld();
            airTraffic_.initFromWorld();
            trafficLaw_.initFromWorld(world_);
            terminalMachinery_.initFromWorld();
            phase08Initialized_ = true;
        }
        worldPostInitApplied_ = true;
    }

    const float minS = (effectiveFpsMode_ == 0) ? 0.50f : ((effectiveFpsMode_ == 1) ? 0.72f : 0.85f);
    const float maxS = (effectiveFpsMode_ == 0) ? 0.67f : ((effectiveFpsMode_ == 1) ? 0.92f : 1.00f);
    renderScale_ = std::clamp(renderScale_, minS, maxS);

    // Fast Boot Splash / Frame 1 Path while async world thread initializes DEM & road networks
    if (!worldPostInitApplied_) {
        const int64_t renderStartNs = nowNanos();
        int32_t stats[2] = {0, 0};

        tbdrTarget_.ensureSize(static_cast<int32_t>(viewportWidth_ * renderScale_), static_cast<int32_t>(viewportHeight_ * renderScale_));
        tbdrTarget_.bindForScene();
        glEnable(GL_DEPTH_TEST);
        glClearColor(0.055f, 0.088f, 0.145f, 1.0f);
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
        tbdrTarget_.invalidateDepthAndUnbind();

        glViewport(0, 0, viewportWidth_, viewportHeight_);
        glDisable(GL_DEPTH_TEST);
        const GLuint postProg = shaderCache_.getIfCompiled(ShaderFeatures::POST_ACES_BLIT);
        if (postProg) {
            if (locPostSceneTex_ < 0) locPostSceneTex_ = glGetUniformLocation(postProg, "uSceneTex");
            glUseProgram(postProg);
            glActiveTexture(GL_TEXTURE0);
            glBindTexture(GL_TEXTURE_2D, tbdrTarget_.colorTexId);
            glUniform1i(locPostSceneTex_, 0);
            fullscreenQuadMesh_.drawSingle();
            stats[0]++; stats[1] += fullscreenQuadMesh_.triangleCount;
        }

        renderNativeSlateHud();
        glEnable(GL_DEPTH_TEST);

        const float renderCpuMs = static_cast<float>(nowNanos() - renderStartNs) * 1e-6f;
        prevPaceEndNs_ = nowNanos();
        const float totalMs = std::clamp(static_cast<float>(prevPaceEndNs_ - frameStartNs) * 1e-6f, 0.5f, 200.0f);
        frameTimesMs_[frameTimeCursor_] = totalMs;
        frameTimeCursor_ = (frameTimeCursor_ + 1) % 120;
        if (frameTimeCount_ < 120) frameTimeCount_++;
        if (frameCounter_ == 1 || frameCounter_ % 4 == 0) {
            publishTelemetry(0.0f, 0.0f, renderCpuMs, 0.0f, totalMs, stats[0], stats[1]);
        }
        return;
    }

    const int64_t physStartNs = nowNanos();

    double frameSimDt = 0.0;
    const bool inGarageMode =
        (career_.screenMode == CareerScreenMode::HOME_HUB ||
         career_.screenMode == CareerScreenMode::SHOWROOM ||
         (career_.screenMode == CareerScreenMode::EUROPE_MAP_MODAL &&
          europeMapReturnMode_ == CareerScreenMode::HOME_HUB));

    engineLoop_.tickWallClock(frameStartNs, [&](double fixedDt) {
        frameSimDt += fixedDt;
        if (career_.screenMode == CareerScreenMode::SHOWROOM) {
            if (!touchOrbitActive_) {
                orbitYawRad_ += 0.35 * fixedDt;
            }
        } else if (career_.screenMode == CareerScreenMode::SPLASH_HOME ||
                   career_.screenMode == CareerScreenMode::COMPANY_SETUP ||
                   career_.screenMode == CareerScreenMode::HOME_HUB ||
                   career_.screenMode == CareerScreenMode::EUROPE_MAP_MODAL) {
            // Static framing unless user manually swipes to inspect garage vehicle
        } else {
            stepPlayerPhysics(fixedDt);
        }
    });

    if (inGarageMode) {
        const auto& cat = career_.catalog();
        if (!cat.empty()) {
            const int idx = std::clamp(career_.showroomIndex, 0, static_cast<int>(cat.size()) - 1);
            const FleetVehicleClass previewCls = cat[idx].vehicleClass;
            if (previewCls != showroomPreviewClass_ ||
                std::hypot(targetX_ - GwtsCareerSystem::kShowroomTurntableX,
                           targetZ_ - GwtsCareerSystem::kShowroomTurntableZ) > 2.0) {
                showroomPreviewClass_ = previewCls;
                activeVehicleClass_ = previewCls;
                targetX_ = GwtsCareerSystem::kShowroomTurntableX;
                targetZ_ = GwtsCareerSystem::kShowroomTurntableZ;
                playerYawRad_ = 0.0;
                speedMps_ = 0.0;
                world_.sampleGroundSurface(targetX_, targetZ_, ContinentalTerrainWorld::kNoRefY, GroundLayerMask::ALL_SOLID, groundHit_);
                targetY_ = std::isfinite(groundHit_.hitY) ? groundHit_.hitY : 14.0;
                initPlayerPhysicsAt(targetX_, targetY_, targetZ_, playerYawRad_);
                rebuildPlayerVehicleMesh(previewCls);
                orbitYawRad_ = 0.62;
                orbitPitchRad_ = 0.19;
                orbitDistM_ = (previewCls == FleetVehicleClass::FERRY_SHIP) ? 68.0 :
                              (previewCls == FleetVehicleClass::AIRPLANE ? 26.0 : 14.5);
            }
        }
    } else if (career_.screenMode == CareerScreenMode::IN_WORLD) {
        const bool wasComplete = career_.jobCompletionBannerVisible;
        career_.updateProximityAndDeliveries(targetX_, targetZ_, speedMps_, frameSimDt);
        if (!wasComplete && career_.jobCompletionBannerVisible) {
            syncVehicleMassAndSuspension();
            enqueueCareerSave();
        }
    }
    if (frameCounter_ % 30 == 0) {
        refreshCareerJsonCache();
    }

    const double refGroundY = std::isfinite(playerBody_.pos.y) ? (playerBody_.pos.y + 1.5) : ContinentalTerrainWorld::kNoRefY;
    world_.sampleGroundSurface(targetX_, targetZ_, refGroundY, GroundLayerMask::ALL_WITH_WATER, groundHit_);

    // Task 03.06: 1-Hour Real-World Day-Night WorldClock progression
    if (!engineLoop_.isPaused && frameSimDt > 0.0) {
        worldClock_.tick(frameSimDt);
    }
    const EphemerisState& ephem = worldClock_.state();
    const float physMs = static_cast<float>(nowNanos() - physStartNs) * 1e-6f;

    double camX = targetX_, camY = targetY_ + 4.0, camZ = targetZ_;
    float lookX = 0.0f, lookY = 0.0f, lookZ = -1.0f;
    const bool inNonWorldScreen = inGarageMode ||
                                  career_.screenMode == CareerScreenMode::SPLASH_HOME ||
                                  career_.screenMode == CareerScreenMode::COMPANY_SETUP;

    if (inNonWorldScreen) {
        const double cosP = std::cos(orbitPitchRad_);
        camX = targetX_ + std::cos(orbitYawRad_) * cosP * orbitDistM_;
        camZ = targetZ_ + std::sin(orbitYawRad_) * cosP * orbitDistM_;
        camY = targetY_ + 3.8 + std::sin(orbitPitchRad_) * orbitDistM_;
        if (groundHit_.inTunnel) {
            camY = std::clamp(camY, targetY_ + 2.4, targetY_ + 7.2);
        } else {
            const double camGround = world_.sampleTerrainHeight(camX, camZ);
            if (std::isfinite(camGround) && camGround > HydrologySystem::kSeaLevelY - 1.0) {
                camY = std::max(camY, camGround + 2.6);
            }
        }
        lookX = static_cast<float>(targetX_ - camX);
        lookY = static_cast<float>(targetY_ + 2.5 - camY);
        lookZ = static_cast<float>(targetZ_ - camZ);
    } else if (entryExit_.isOnFoot() || entryExit_.isBusy()) {
        // 3 On-Person Camera Views: P1 3RD / P2 1ST / P3 WIDE
        const double cosP = std::cos(orbitPitchRad_);
        if (onFootCamView_ == 1) {
            camX = targetX_;
            camY = targetY_ + 1.66;
            camZ = targetZ_;
            const double lookPitch = std::clamp(0.18 - orbitPitchRad_, -0.75, 0.75);
            lookX = static_cast<float>(-std::cos(orbitYawRad_) * std::cos(lookPitch) * 30.0);
            lookY = static_cast<float>(std::sin(lookPitch) * 30.0);
            lookZ = static_cast<float>(-std::sin(orbitYawRad_) * std::cos(lookPitch) * 30.0);
        } else {
            const double personDist = (onFootCamView_ == 2)
                ? std::clamp(orbitDistM_ * 0.58, 12.0, 26.0)
                : std::clamp(orbitDistM_ * 0.28, 3.8, 8.5);
            camX = targetX_ + std::cos(orbitYawRad_) * cosP * personDist;
            camZ = targetZ_ + std::sin(orbitYawRad_) * cosP * personDist;
            camY = targetY_ + (onFootCamView_ == 2 ? 2.6 : 1.75) + std::sin(orbitPitchRad_) * personDist;
            const double camGround = world_.sampleTerrainHeight(camX, camZ);
            if (std::isfinite(camGround) && camGround > HydrologySystem::kSeaLevelY - 1.0) {
                camY = std::max(camY, camGround + 1.2);
            }
            lookX = static_cast<float>(targetX_ - camX);
            lookY = static_cast<float>(targetY_ + 1.45 - camY);
            lookZ = static_cast<float>(targetZ_ - camZ);
        }
    } else {
        // 6 Driving Camera Views: C1 CHASE / C2 FAR / C3 CABIN / C4 BUMPER / C5 HOOD / C6 QUARTER
        struct CabCamSpec { double eyeX, eyeY, eyeZ, hoodX, hoodY, bmpX, bmpY, quarterDist; };
        CabCamSpec spec{3.35, 2.75, -0.55, 3.85, 3.85, 4.55, 0.90, 12.5};
        switch (activeVehicleClass_) {
            case FleetVehicleClass::DELIVERY_VAN:    spec = {1.90, 1.98, -0.48, 2.35, 2.65, 2.98, 0.72, 8.8}; break;
            case FleetVehicleClass::MINIVAN:         spec = {1.15, 1.56, -0.44, 1.75, 2.02, 2.48, 0.64, 7.6}; break;
            case FleetVehicleClass::EXECUTIVE_SEDAN: spec = {0.45, 1.18, -0.42, 1.35, 1.58, 2.56, 0.56, 7.4}; break;
            case FleetVehicleClass::CITY_BUS:        spec = {5.10, 2.35, -0.65, 5.35, 3.28, 6.12, 0.78, 14.5}; break;
            case FleetVehicleClass::MOTORCYCLE:      spec = {0.18, 1.42,  0.00, 0.42, 1.52, 0.98, 0.74, 4.8}; break;
            case FleetVehicleClass::RAIL_TRAIN:      spec = {8.80, 2.85, -0.55, 8.95, 4.05, 9.85, 1.15, 18.5}; break;
            case FleetVehicleClass::FERRY_SHIP:      spec = {18.5, 14.2,  0.00, 15.0, 17.2, 38.8, 4.20, 62.0}; break;
            case FleetVehicleClass::AIRPLANE:        spec = {9.60, 2.78, -0.45, 8.60, 4.10, 11.8, 1.65, 24.0}; break;
            default: break;
        }

        const Vec3d vAx = playerBody_.orientation.rotate({1.0, 0.0, 0.0});
        const Vec3d vAy = playerBody_.orientation.rotate({0.0, 1.0, 0.0});
        const Vec3d vAz = playerBody_.orientation.rotate({0.0, 0.0, 1.0});
        const Vec3d vBase{
            playerBody_.pos.x - vAy.x * playerBody_.halfExtents.y,
            playerBody_.pos.y - vAy.y * playerBody_.halfExtents.y,
            playerBody_.pos.z - vAy.z * playerBody_.halfExtents.y
        };

        if (drivingCamView_ == 2) {
            // C3 CABIN: Driver interior seat eye
            camX = vBase.x + vAx.x * spec.eyeX + vAy.x * spec.eyeY + vAz.x * spec.eyeZ;
            camY = vBase.y + vAx.y * spec.eyeX + vAy.y * spec.eyeY + vAz.y * spec.eyeZ;
            camZ = vBase.z + vAx.z * spec.eyeX + vAy.z * spec.eyeY + vAz.z * spec.eyeZ;
            double relYaw = std::fmod((kPi - playerYawRad_) - orbitYawRad_ + kPi, 2.0 * kPi);
            if (relYaw < 0.0) relYaw += 2.0 * kPi;
            relYaw = std::clamp(relYaw - kPi, -0.95, 0.95);
            const double lookPitch = std::clamp(0.22 - orbitPitchRad_, -0.45, 0.45);
            const Vec3d lookDir{
                vAx.x * std::cos(relYaw) + vAz.x * std::sin(relYaw),
                vAx.y + std::sin(lookPitch) * 0.65,
                vAx.z * std::cos(relYaw) + vAz.z * std::sin(relYaw)
            };
            lookX = static_cast<float>(lookDir.x * 60.0);
            lookY = static_cast<float>(lookDir.y * 60.0);
            lookZ = static_cast<float>(lookDir.z * 60.0);
        } else if (drivingCamView_ == 3) {
            // C4 BUMPER: Low front road-rush view
            camX = vBase.x + vAx.x * spec.bmpX + vAy.x * spec.bmpY;
            camY = vBase.y + vAx.y * spec.bmpX + vAy.y * spec.bmpY;
            camZ = vBase.z + vAx.z * spec.bmpX + vAy.z * spec.bmpY;
            const double camGround = world_.sampleTerrainHeight(camX, camZ);
            if (std::isfinite(camGround) && camGround > HydrologySystem::kSeaLevelY - 1.0) {
                camY = std::max(camY, camGround + 0.55);
            }
            lookX = static_cast<float>((vAx.x + vAy.x * 0.02) * 60.0);
            lookY = static_cast<float>((vAx.y + vAy.y * 0.02) * 60.0);
            lookZ = static_cast<float>((vAx.z + vAy.z * 0.02) * 60.0);
        } else if (drivingCamView_ == 4) {
            // C5 HOOD: High roof / bonnet overlooking road
            camX = vBase.x + vAx.x * spec.hoodX + vAy.x * spec.hoodY;
            camY = vBase.y + vAx.y * spec.hoodX + vAy.y * spec.hoodY;
            camZ = vBase.z + vAx.z * spec.hoodX + vAy.z * spec.hoodY;
            lookX = static_cast<float>((vAx.x - vAy.x * 0.09) * 60.0);
            lookY = static_cast<float>((vAx.y - vAy.y * 0.09) * 60.0);
            lookZ = static_cast<float>((vAx.z - vAy.z * 0.09) * 60.0);
        } else if (drivingCamView_ == 5) {
            // C6 QUARTER: Front-left 3/4 cinematic hero angle
            camX = targetX_ + (vAx.x * 0.72 - vAz.x * 0.68) * spec.quarterDist;
            camZ = targetZ_ + (vAx.z * 0.72 - vAz.z * 0.68) * spec.quarterDist;
            camY = targetY_ + (activeVehicleClass_ == FleetVehicleClass::FERRY_SHIP ? 14.0 : 2.6);
            const double camGround = world_.sampleTerrainHeight(camX, camZ);
            if (std::isfinite(camGround) && camGround > HydrologySystem::kSeaLevelY - 1.0) {
                camY = std::max(camY, camGround + 1.4);
            }
            lookX = static_cast<float>(targetX_ - camX);
            lookY = static_cast<float>(targetY_ + 1.6 - camY);
            lookZ = static_cast<float>(targetZ_ - camZ);
        } else {
            // C1 CHASE (0) or C2 FAR (1)
            const double effDist = (drivingCamView_ == 1)
                ? std::clamp(orbitDistM_ * 1.45, 32.0, 82.0)
                : orbitDistM_;
            const double cosP = std::cos(orbitPitchRad_);
            camX = targetX_ + std::cos(orbitYawRad_) * cosP * effDist;
            camZ = targetZ_ + std::sin(orbitYawRad_) * cosP * effDist;
            camY = targetY_ + 3.8 + std::sin(orbitPitchRad_) * effDist;
            if (groundHit_.inTunnel) {
                camY = std::clamp(camY, targetY_ + 2.4, targetY_ + 7.2);
            } else {
                const double camGround = world_.sampleTerrainHeight(camX, camZ);
                if (std::isfinite(camGround) && camGround > HydrologySystem::kSeaLevelY - 1.0) {
                    camY = std::max(camY, camGround + 2.2);
                }
            }
            lookX = static_cast<float>(targetX_ - camX);
            lookY = static_cast<float>(targetY_ + 2.5 - camY);
            lookZ = static_cast<float>(targetZ_ - camZ);
        }
    }
    floatingOrigin_.updateCamera(camX, camY, camZ);

    const int64_t streamStartNs = nowNanos();
    worldPartition_.updateStreaming(targetX_, targetZ_, frameCounter_, 4);
    updateActiveCellsAndUpload(targetX_, targetZ_, frameCounter_, didTeleport ? 4 : 2);
    const float streamMs = static_cast<float>(nowNanos() - streamStartNs) * 1e-6f;

    spatialGrid_.raycast(camX, camY, camZ, lookX, lookY, lookZ, 500.0, CollisionLayer::ALL, raycastHit_);

    const int64_t cullStartNs = nowNanos();
    const float aspect = static_cast<float>(viewportWidth_) / static_cast<float>(viewportHeight_);
    dualCam_.update(60.0f, aspect, lookX, lookY, lookZ);
    virtualGeo_.resetFrameCounts();
    virtualGeo_.extractFrustumPlanes(dualCam_.viewProjNear, dualCam_.viewProjFar);
    evaluateGroundedProps(dualCam_.projNear[5]);
    const float cullMs = static_cast<float>(nowNanos() - cullStartNs) * 1e-6f;

    // Phase 03 Weather, Wetness, Clouds, Fog, Underwater & GI/Shadow updates
    const double fxDt = std::max(0.016, frameSimDt);
    weatherEngine_.setPreset(weatherPreset_);
    weatherEngine_.update(fxDt, targetX_, targetY_, targetZ_, speedMps_, groundHit_, camX, camY, camZ);
    weatherEngine_.setTireSurfaceParticles(simWheelDust_, simWheelSnowSpray_);
    wetnessFx_.update(fxDt, weatherEngine_.state().rainIntensity, weatherEngine_.state().wetness);
    cloudLayer_.update(fxDt, weatherPreset_, weatherEngine_.state().windX, weatherEngine_.state().windZ);

    // Phase 04 Dynamic Signals, Toll/Rail Barriers, Live Wind Sway, AI Freight Train & Tire Skid Marks
    if (!engineLoop_.isPaused) {
        if (!phase08Initialized_ && ambientTrainInitialized_ && !ambientTrain_.chain.segmentIndices.empty()) {
            ambientTrain_.throttleNotch = 5;
            ambientTrain_.pneumaticBrakeCmd01 = 0.0;
            if (ambientTrain_.headArcSM >= ambientTrain_.chain.totalLengthM - 35.0) {
                ambientTrain_.headArcSM = 280.0;
            }
            ambientTrain_.step(world_.railNetwork, camX, camZ, fxDt);
        }
        const auto& ws = weatherEngine_.state();
        const float wLen = std::sqrt(ws.windX * ws.windX + ws.windZ * ws.windZ);
        if (wLen > 0.05f) {
            simWindDirX_ = ws.windX / wLen;
            simWindDirZ_ = ws.windZ / wLen;
            simWindSpeed_ = std::clamp(wLen * 0.45f, 0.9f, 4.5f);
        } else {
            simWindDirX_ = 0.85f;
            simWindDirZ_ = 0.52f;
            simWindSpeed_ = 1.35f;
        }
        streetFurniture_.updateSignals(static_cast<float>(engineLoop_.totalSimTimeSec));
        interactiveProps_.update(static_cast<float>(fxDt), targetX_, targetY_, targetZ_);

        const bool onAsphalt = (groundHit_.surfaceType == SurfaceType::ASPHALT_DRY ||
                                groundHit_.surfaceType == SurfaceType::ASPHALT_WET);
        const double decelMps2 = (prevSpeedMps_ - speedMps_) / fxDt;
        const bool isSkidding = onAsphalt && (prevSpeedMps_ > 8.0) &&
                                (playerBrakes_.absActive || decelMps2 > 11.0 || (speedMps_ > 20.0 && std::abs(moveStrafe_) > 0.85));
        if (isSkidding && prevSkidValid_) {
            const double dx = targetX_ - prevSkidX_;
            const double dz = targetZ_ - prevSkidZ_;
            if (dx * dx + dz * dz >= 1.2 * 1.2) {
                decalSystem_.addSkidSegment(prevSkidX_, targetY_, prevSkidZ_, targetX_, targetY_, targetZ_, 0.36f, 0.72f);
                prevSkidX_ = targetX_;
                prevSkidZ_ = targetZ_;
            }
        } else {
            prevSkidX_ = targetX_;
            prevSkidZ_ = targetZ_;
            prevSkidValid_ = true;
        }
        prevSpeedMps_ = speedMps_;

        dynamicPropsRefreshTimer_ += static_cast<float>(fxDt);
        const bool needInteractives = (dynamicPropsRefreshTimer_ >= 0.25f);
        const bool needDecals = (decalSystem_.activeSkidCount() != lastSkidCount_);
        if (needInteractives || needDecals) {
            refreshCenterCellDynamicMeshes(targetX_, targetZ_, needInteractives, needDecals);
            if (needInteractives) dynamicPropsRefreshTimer_ = 0.0f;
            lastSkidCount_ = decalSystem_.activeSkidCount();
        }

        // Phase 08 Mass-Scale Autonomous World Simulation (Traffic, Intersections, Trains, Maritime, Air, Law, Terminal, Watchdog)
        PlayerHazardBox playerHazard{};
        if (phase08Initialized_) {
            const bool playerDrivingGround = (career_.screenMode == CareerScreenMode::IN_WORLD) &&
                                             !entryExit_.isOnFoot() &&
                                             activeVehicleClass_ != FleetVehicleClass::AIRPLANE &&
                                             activeVehicleClass_ != FleetVehicleClass::FERRY_SHIP &&
                                             activeVehicleClass_ != FleetVehicleClass::RAIL_TRAIN;
            playerHazard.active = playerDrivingGround;
            playerHazard.x = playerBody_.pos.x;
            playerHazard.y = playerBody_.pos.y - playerBody_.halfExtents.y;
            playerHazard.z = playerBody_.pos.z;
            playerHazard.yawRad = playerYawRad_;
            playerHazard.velX = playerBody_.vel.x;
            playerHazard.velZ = playerBody_.vel.z;
            playerHazard.halfLengthM = playerBody_.halfExtents.x;
            playerHazard.halfWidthM = playerBody_.halfExtents.z;

            trafficEnvCurve_ = TrafficPatternsController::evaluate(
                worldClock_.timeOfDayHours(),
                weatherPreset_,
                weatherEngine_.state().rainIntensity,
                weatherEngine_.state().snowIntensity,
                weatherEngine_.state().blackIceMask);

            bool playerOnRailHazard = false;
            if (career_.screenMode == CareerScreenMode::IN_WORLD &&
                activeVehicleClass_ != FleetVehicleClass::RAIL_TRAIN &&
                activeVehicleClass_ != FleetVehicleClass::AIRPLANE &&
                speedMps_ < 3.5) {
                RailSample rSamp{};
                if (world_.railNetwork.sampleRailAt(playerBody_.pos.x, playerBody_.pos.z, rSamp) &&
                    rSamp.onRailCorridor && rSamp.distanceM < 3.6 &&
                    std::abs((playerBody_.pos.y - playerBody_.halfExtents.y) - rSamp.railheadY) < 3.2) {
                    playerOnRailHazard = true;
                }
            }

            railScheduler_.step(fxDt, world_,
                                playerBody_.pos.x, playerBody_.pos.y - playerBody_.halfExtents.y, playerBody_.pos.z,
                                playerOnRailHazard);
            intersections_.step(fxDt, railScheduler_.crossingEtaSec, &streetFurniture_, &interactiveProps_);

            const double camFwdX = -std::cos(orbitYawRad_);
            const double camFwdZ = -std::sin(orbitYawRad_);
            trafficIdm_.step(fxDt, trafficMass_, world_, intersections_, playerHazard, trafficEnvCurve_.headwaySec);
            trafficOvertake_.step(fxDt, trafficMass_, world_, intersections_, playerHazard);
            trafficMass_.stepKinematicsAndLod(
                fxDt, world_, camX, camZ, camFwdX, camFwdZ,
                trafficEnvCurve_.densityMultiplier * trafficDensitySetting_,
                trafficEnvCurve_.speedMultiplier,
                trafficEnvCurve_.headlightsOn);
            trafficWatchdog_.step(fxDt, trafficMass_, world_, intersections_, playerHazard, camX, camZ);

            maritimeScheduler_.step(fxDt, engineLoop_.totalSimTimeSec, trafficEnvCurve_.headlightsOn);
            airTraffic_.step(fxDt, engineLoop_.totalSimTimeSec,
                             activeVehicleClass_ == FleetVehicleClass::AIRPLANE && !entryExit_.isOnFoot(),
                             targetX_, targetY_, targetZ_);
            terminalMachinery_.step(fxDt, targetX_, targetZ_,
                                    career_.hasActiveJob, career_.activeJob.destX, career_.activeJob.destZ);

            if (career_.screenMode == CareerScreenMode::IN_WORLD) {
                const double fwdX = std::cos(playerYawRad_);
                const double fwdZ = -std::sin(playerYawRad_);
                const bool isPlaneOrShip = (activeVehicleClass_ == FleetVehicleClass::AIRPLANE ||
                                            activeVehicleClass_ == FleetVehicleClass::FERRY_SHIP ||
                                            activeVehicleClass_ == FleetVehicleClass::RAIL_TRAIN);
                trafficLaw_.step(fxDt,
                                 targetX_, targetY_, targetZ_,
                                 fwdX, fwdZ,
                                 speedMps_,
                                 !entryExit_.isOnFoot(),
                                 isPlaneOrShip,
                                 headlightsOn_,
                                 trafficEnvCurve_.headlightsOn,
                                 intersections_,
                                 &career_.balanceEur);
            }

            // Phase 08 Transient Spatial Audio Pulses (Level Crossing Bell, Speed Radar Shutter, AI Horns & Ship Foghorns)
            if (intersections_.crossingBellPulseCount != prevCrossingBellCount_) {
                prevCrossingBellCount_ = intersections_.crossingBellPulseCount;
                if (intersections_.hasAnyActiveCrossingBell(targetX_, targetZ_, 200.0)) {
                    audioEngine_.triggerCrossingBell();
                }
            }
            if (trafficLaw_.shutterPulseCount != prevRadarShutterCount_) {
                prevRadarShutterCount_ = trafficLaw_.shutterPulseCount;
                audioEngine_.triggerRadarShutter();
            }
            const int32_t totalAiHorns = trafficIdm_.metrics.aiHornPulses + trafficWatchdog_.playerBlockHornCount;
            if (totalAiHorns != prevAiHornCount_) {
                prevAiHornCount_ = totalAiHorns;
                audioEngine_.triggerAiHorn(false);
            }
            if (maritimeScheduler_.departureHornCount != prevShipHornCount_) {
                prevShipHornCount_ = maritimeScheduler_.departureHornCount;
                audioEngine_.triggerAiHorn(true);
            }
            if (railScheduler_.emergencyHornCount != prevTrainHornCount_) {
                prevTrainHornCount_ = railScheduler_.emergencyHornCount;
                audioEngine_.triggerAiHorn(true);
            }
        }

        // Phase 07 Crowd Density Scheduler, Living Pedestrian AI & AI Driver Visuals
        if (career_.screenMode == CareerScreenMode::IN_WORLD) {
            const bool busBoardable = (activeVehicleClass_ == FleetVehicleClass::CITY_BUS) &&
                                      doorAnimator_.isDoorOpen("door_front", 0.2);
            crowdSnapshot_ = crowdScheduler_.evaluate(
                worldClock_.timeOfDayHours(),
                weatherEngine_.state().rainIntensity,
                weatherEngine_.state().snowIntensity,
                busBoardable,
                fxDt);
            if (pedCrowdInitialized_) {
                const PedestrianStrikeEvent strike = pedMass_.step(
                    fxDt, camX, camZ,
                    playerBody_.pos.x, playerBody_.pos.z,
                    entryExit_.isOnFoot() ? 0.0 : speedMps_,
                    playerBody_.halfExtents.z, playerBody_.halfExtents.x,
                    world_, &streetFurniture_, &urbanBuilder_,
                    crowdSnapshot_.densityMultiplier,
                    crowdSnapshot_.walkSpeedMultiplier,
                    crowdSnapshot_.openUmbrellas);
                if (strike.triggered) {
                    career_.balanceEur = std::max<int64_t>(0, career_.balanceEur - strike.legalFineEur);
                }
            }

            std::vector<AiVehicleDriverInput> aiInputs;
            if (phase08Initialized_) {
                for (int32_t vi = 0; vi < trafficMass_.count; ++vi) {
                    if (trafficMass_.lodTier[vi] != TrafficLodTier::RING0_PHYSICS) continue;
                    AiVehicleDriverInput dv{};
                    dv.vehicleId = trafficMass_.vehicleId[vi];
                    dv.vehicleClass = trafficMass_.toFleetClass(vi);
                    dv.worldX = trafficMass_.posX[vi];
                    dv.worldY = trafficMass_.posY[vi];
                    dv.worldZ = trafficMass_.posZ[vi];
                    dv.yawRad = trafficMass_.yawRad[vi];
                    dv.steerAngleRad = trafficMass_.steerAngleRad[vi];
                    dv.speedMps = trafficMass_.speedMps[vi];
                    dv.isParkedEmpty = false;
                    dv.isTrainEngine = false;
                    dv.variantId = trafficMass_.colorVariant[vi] & 3;
                    aiInputs.push_back(dv);
                }
                for (const auto& t : railScheduler_.trains) {
                    if (t.cars.empty()) continue;
                    AiVehicleDriverInput td{};
                    td.vehicleId = 5000 + t.trainId;
                    td.vehicleClass = FleetVehicleClass::RAIL_TRAIN;
                    td.worldX = t.cars[0].centerX;
                    td.worldY = t.cars[0].centerY;
                    td.worldZ = t.cars[0].centerZ;
                    td.yawRad = t.cars[0].yawRad;
                    td.speedMps = static_cast<float>(t.speedMps);
                    td.isParkedEmpty = false;
                    td.isTrainEngine = true;
                    td.variantId = t.trainId & 3;
                    aiInputs.push_back(td);
                }
            } else if (ambientTrainInitialized_ && !ambientTrain_.cars.empty()) {
                AiVehicleDriverInput td{};
                td.vehicleId = 9001;
                td.vehicleClass = FleetVehicleClass::RAIL_TRAIN;
                td.worldX = ambientTrain_.cars[0].centerX;
                td.worldY = ambientTrain_.cars[0].centerY;
                td.worldZ = ambientTrain_.cars[0].centerZ;
                td.yawRad = ambientTrain_.cars[0].yawRad;
                td.speedMps = static_cast<float>(ambientTrain_.speedMps);
                td.isParkedEmpty = false;
                td.isTrainEngine = true;
                td.variantId = 1;
                aiInputs.push_back(td);
            }
            GwtsAiDriverVisuals::evaluateVisibleDrivers(camX, camY, camZ, aiInputs, visibleAiDrivers_);

            if (!entryExit_.isOnFoot()) {
                const float steerDeg = static_cast<float>(mappedInput_.steerNormalized * 450.0);
                handIk_.evaluateDriverHands(
                    activeVehicleClass_, steerDeg, playerPowertrain_.currentGear,
                    static_cast<float>(activeVehicleClass_ == FleetVehicleClass::MOTORCYCLE ? motoCtrl_.motoState.leanAngleRad : 0.0),
                    orbitDistM_, fxDt, playerPoseOverride_);
                GwtsFootIK::solveCockpitPedals(
                    static_cast<float>(mappedInput_.throttle01),
                    static_cast<float>(mappedInput_.brake01),
                    0.0f, playerPoseOverride_);
                currentInteractTarget_ = InteractionRayResult{};
            } else {
                const double rayOx = (onFootCamView_ == 1) ? camX : targetX_;
                const double rayOy = (onFootCamView_ == 1) ? camY : (targetY_ + 1.62);
                const double rayOz = (onFootCamView_ == 1) ? camZ : targetZ_;
                interactionRay_.collectWorldCandidates(
                    playerBody_, activeVehicleClass_, interactiveProps_, urbanBuilder_, interactCandidates_);
                currentInteractTarget_ = interactionRay_.trace(
                    rayOx, rayOy, rayOz, lookX, lookY, lookZ, interactCandidates_, &urbanBuilder_);
            }
        }
    }

    // Pure C++ OpenSL ES Audio Synthesis State Update
    {
        const Vec3d fwdW = playerBody_.orientation.rotate({1.0, 0.0, 0.0});
        const float uphillLoad = static_cast<float>(std::clamp(
            std::max(0.0, fwdW.y) * 4.5 + (mappedInput_.throttle01 * 0.45), 0.0, 1.0));
        AudioTelemetryState aud{};
        aud.vehicleClass = activeVehicleClass_;
        aud.groundSurface = groundHit_.surfaceType;
        aud.inWorldActive = (career_.screenMode == CareerScreenMode::IN_WORLD) && !engineLoop_.isPaused;
        aud.onFoot = entryExit_.isOnFoot();
        aud.engineRunning = engineIgnitionOn_ && !engineStarterCranking_ && !playerHydro_.engineHydroLocked;
        aud.engineCranking = engineStarterCranking_;
        aud.hornHeld = career_.hornHeld;
        aud.brakeHeld = mappedInput_.brake01 > 0.08;
        aud.retarderActive = (playerBrakes_.retarderStage > 0) && (speedMps_ > 4.0);
        aud.jakeBrakeActive = (activeVehicleClass_ == FleetVehicleClass::SEMI_TRUCK) &&
                              (playerBrakes_.retarderStage > 0 || playerPowertrain_.engineBrakeTorqueNm < -100.0) &&
                              (mappedInput_.throttle01 < 0.05) && (speedMps_ > 8.0);
        aud.lowAirWarning = (playerBrakes_.airPressureBar < 5.5f) &&
                            (activeVehicleClass_ == FleetVehicleClass::SEMI_TRUCK ||
                             activeVehicleClass_ == FleetVehicleClass::CITY_BUS);
        aud.wipersMoving = wetnessFx_.wiperMode() != WiperMode::OFF;
        aud.submerged = (groundHit_.waterDepthM > 1.2f) || playerHydro_.needsTowRecovery;
        aud.engineRpm = static_cast<float>(playerPowertrain_.engineRpm);
        aud.idleRpm = static_cast<float>(playerPowertrainProf_.idleRpm);
        aud.redlineRpm = static_cast<float>(playerPowertrainProf_.redlineRpm);
        aud.throttle01 = static_cast<float>(mappedInput_.throttle01);
        aud.turboBoost01 = static_cast<float>(std::clamp(playerPowertrain_.turboBoostBar / 2.2, 0.0, 1.0));
        aud.speedMps = static_cast<float>(speedMps_);
        aud.uphillLoad01 = uphillLoad;
        aud.rainIntensity = weatherEngine_.state().rainIntensity;
        aud.windSpeedMps = simWindSpeed_;
        audioEngine_.updateState(aud);

        if (aud.inWorldActive && !aud.onFoot && playerPowertrain_.currentGear != prevAudioGear_) {
            audioEngine_.triggerGearShiftClunk(0.75f);
            prevAudioGear_ = playerPowertrain_.currentGear;
        }
        prevAudioOnFoot_ = aud.onFoot;
    }

    const HeightFogProfile fogProf = HeightFogSolver::profileForWeather(weatherPreset_, ephem.sunElevDeg, ephem.sunColor);
    const UnderwaterAbyssState uwState = WaterfallAndUnderwaterFx::evaluateUnderwaterState(camX, camY, camZ, world_);
    updateLightingAndEnvironment(fxDt, camX, camY, camZ, ephem, fogProf, uwState);

    // Thermal + Dynamic Render Scale
    if (thermalHeadroom >= 0.95f) {
        if (++thermalOverCount_ >= 45) {
            thermalThrottled_ = true;
            effectiveFpsMode_ = std::max(0, targetFpsMode_ - 1);
        }
        thermalCoolCount_ = 0;
    } else if (thermalHeadroom <= 0.80f) {
        thermalOverCount_ = 0;
        if (thermalThrottled_ && ++thermalCoolCount_ >= 120) {
            thermalThrottled_ = false;
            effectiveFpsMode_ = targetFpsMode_;
        }
    }
    renderScale_ = std::clamp(renderScale_, minS, maxS);

    const int64_t renderStartNs = nowNanos();
    int32_t stats[2] = {0, 0};

    // Pass A: Dual-Cascaded Shadow Map Atlas (only once staggered warmup stage >= 3)
    bindSceneLightingTextures();
    if (gpuWarmupStage_ >= 3) {
        renderShadowCsmPass(stats);
    }

    // Pass B: Real-time alternate-frame Wing Mirror capture
    if (gpuWarmupStage_ >= 3) {
        renderMirrorCapturePass(camX, camY, camZ, ephem, fogProf, stats);
    }

    // Pass C: Main TBDR Scene Target
    tbdrTarget_.ensureSize(static_cast<int32_t>(viewportWidth_ * renderScale_), static_cast<int32_t>(viewportHeight_ * renderScale_));
    tbdrTarget_.bindForScene();
    bindSceneLightingTextures();

    glEnable(GL_DEPTH_TEST);
    glClearColor(fogProf.fogColor[0], fogProf.fogColor[1], fogProf.fogColor[2], 1.0f);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

    const float simTime = static_cast<float>(engineLoop_.totalSimTimeSec);
    const float offX = static_cast<float>(floatingOrigin_.cameraWorldPos.x);
    const float offY = static_cast<float>(floatingOrigin_.cameraWorldPos.y);
    const float offZ = static_cast<float>(floatingOrigin_.cameraWorldPos.z);
    const float effFog = HeightFogSolver::effectiveDensityAtAltitude(camY, fogProf.baseDensity, fogProf.heightFalloff);

    // Sky Dome (SkyAtmosphereLut + Stars + Moon + 2-layer Worley-Perlin Clouds)
    const GLuint skyProg = shaderCache_.getIfCompiled(ShaderFeatures::SKY_DOME);
    if (skyProg) {
        if (locSkyRight_ < 0) {
            locSkyRight_ = glGetUniformLocation(skyProg, "uSkyRight");
            locSkyUp_    = glGetUniformLocation(skyProg, "uSkyUp");
            locSkyFwd_   = glGetUniformLocation(skyProg, "uSkyFwd");
        }
        shaderCache_.updatePerFrameUbo(dualCam_.viewProjFar,
                                       ephem.sunDir[0], ephem.sunDir[1], ephem.sunDir[2], simTime,
                                       fogProf.fogColor[0], fogProf.fogColor[1], fogProf.fogColor[2], effFog,
                                       offX, offY, offZ, 1.0f);
        const float* vm = dualCam_.viewMatrix;
        const float invX = 1.0f / std::max(1e-4f, dualCam_.projNear[0]);
        const float invY = 1.0f / std::max(1e-4f, dualCam_.projNear[5]);
        glDisable(GL_DEPTH_TEST); glDisable(GL_CULL_FACE); glDepthMask(GL_FALSE);
        glUseProgram(skyProg);
        glUniform3f(locSkyRight_, vm[0] * invX, vm[4] * invX, vm[8] * invX);
        glUniform3f(locSkyUp_,    vm[1] * invY, vm[5] * invY, vm[9] * invY);
        glUniform3f(locSkyFwd_,  -vm[2], -vm[6], -vm[10]);
        fullscreenQuadMesh_.drawSingle();
        stats[0]++; stats[1] += fullscreenQuadMesh_.triangleCount;
        glDepthMask(GL_TRUE); glEnable(GL_CULL_FACE); glEnable(GL_DEPTH_TEST);
    }

    if (cameraPassMode_ == 0 || cameraPassMode_ == 2) {
        shaderCache_.updatePerFrameUbo(dualCam_.viewProjFar,
                                       ephem.sunDir[0], ephem.sunDir[1], ephem.sunDir[2], simTime,
                                       fogProf.fogColor[0], fogProf.fogColor[1], fogProf.fogColor[2], effFog,
                                       offX, offY, offZ, 1.0f);
        renderFarPass(stats);
        const GLuint farInstProg = shaderCache_.getIfCompiled(ShaderFeatures::INSTANCING | ShaderFeatures::FAR_HORIZON_HAZE);
        if (farInstProg) {
            glUseProgram(farInstProg);
            for (size_t k = 0; k < 4; ++k) {
                if (farBatchers_[k].instanceCount() > 0 && propMeshes_[k].vaoId != 0) {
                    propMeshes_[k].updateInstancesAndDraw(farBatchers_[k]);
                    stats[0]++; stats[1] += propMeshes_[k].triangleCount * farBatchers_[k].instanceCount();
                }
            }
        }
    }

    if (cameraPassMode_ == 0) glClear(GL_DEPTH_BUFFER_BIT);

    if (cameraPassMode_ == 0 || cameraPassMode_ == 1) {
        shaderCache_.updatePerFrameUbo(dualCam_.viewProjNear,
                                       ephem.sunDir[0], ephem.sunDir[1], ephem.sunDir[2], simTime,
                                       fogProf.fogColor[0], fogProf.fogColor[1], fogProf.fogColor[2], effFog,
                                       offX, offY, offZ, 0.0f);
        renderNearPass(frameCounter_, offX, offY, offZ, stats);
        const GLuint nearInstProg = shaderCache_.getIfCompiled(ShaderFeatures::INSTANCING);
        if (nearInstProg) {
            glUseProgram(nearInstProg);
            for (size_t k = 0; k < 4; ++k) {
                if (nearBatchers_[k].instanceCount() > 0 && propMeshes_[k].vaoId != 0) {
                    propMeshes_[k].updateInstancesAndDraw(nearBatchers_[k]);
                    stats[0]++; stats[1] += propMeshes_[k].triangleCount * nearBatchers_[k].instanceCount();
                }
            }
        }

        // Task 03.12: Waterfall foam ribbon & plunge pool spray when within 750m of Gorge
        const GLuint wfProg = shaderCache_.getIfCompiled(ShaderFeatures::WATERFALL_FX);
        const double wfDx = 4100.0 - camX;
        const double wfDz = 4100.0 - camZ;
        if (wfProg && (wfDx * wfDx + wfDz * wfDz < 750.0 * 750.0)) {
            waterfallFx_.drawWaterfallRibbon(wfProg, offX, offY, offZ);
            stats[0]++; stats[1] += waterfallFx_.triangleCount();
        }

        // Task 03.08: GPU-Instanced Rain/Snow/Dust/Mist particles
        const GLuint ptProg = shaderCache_.getIfCompiled(ShaderFeatures::WEATHER_PARTICLES);
        if (ptProg && weatherEngine_.activeParticleCount() > 0) {
            const float* vm = dualCam_.viewMatrix;
            const float vRight[3] = {vm[0], vm[4], vm[8]};
            const float vUp[3]    = {vm[1], vm[5], vm[9]};
            weatherEngine_.drawParticles(ptProg, vRight, vUp);
            stats[0]++; stats[1] += weatherEngine_.activeParticleCount() * 2;
        }
    }

    tbdrTarget_.invalidateDepthAndUnbind();
    glViewport(0, 0, viewportWidth_, viewportHeight_);
    glDisable(GL_DEPTH_TEST);

    const GLuint postProg = shaderCache_.getIfCompiled(ShaderFeatures::POST_ACES_BLIT);
    if (postProg) {
        if (locPostSceneTex_ < 0) locPostSceneTex_ = glGetUniformLocation(postProg, "uSceneTex");
        glUseProgram(postProg);
        glActiveTexture(GL_TEXTURE0);
        glBindTexture(GL_TEXTURE_2D, tbdrTarget_.colorTexId);
        glUniform1i(locPostSceneTex_, 0);
        fullscreenQuadMesh_.drawSingle();
        stats[0]++; stats[1] += fullscreenQuadMesh_.triangleCount;
    }

    // Wing Mirror Picture-in-Picture Overlays (when enabled & driving, after warmup)
    if (gpuWarmupStage_ >= 3) {
        renderWingMirrorOverlays();
    }

    // Render Native C++ Slate UI / In-Engine HUD
    renderNativeSlateHud();
    glEnable(GL_DEPTH_TEST);

    const float renderCpuMs = static_cast<float>(nowNanos() - renderStartNs) * 1e-6f;
    const float workMs = static_cast<float>(nowNanos() - frameStartNs) * 1e-6f;
    const float budgetMs = (effectiveFpsMode_ == 0) ? 33.33f : ((effectiveFpsMode_ == 1) ? 16.67f : 8.33f);
    if (workMs > budgetMs * 0.94f) renderScale_ = std::max(minS, renderScale_ - 0.02f);
    else if (workMs < budgetMs * 0.72f && !thermalThrottled_) renderScale_ = std::min(maxS, renderScale_ + 0.01f);

    const int64_t intervalNs = (effectiveFpsMode_ == 0) ? 33333333LL : ((effectiveFpsMode_ == 1) ? 16666667LL : 8333333LL);
    const int64_t nowEnd = nowNanos();
    if (prevPaceEndNs_ != 0) {
        const int64_t remNs = (prevPaceEndNs_ + intervalNs) - nowEnd;
        if (remNs > 1500000LL) {
            std::this_thread::sleep_for(std::chrono::nanoseconds(remNs - 600000LL));
        }
    }
    prevPaceEndNs_ = nowNanos();

    const float totalMs = static_cast<float>(prevPaceEndNs_ - frameStartNs) * 1e-6f;
    frameTimesMs_[frameTimeCursor_] = std::clamp(totalMs, 0.5f, 200.0f);
    frameTimeCursor_ = (frameTimeCursor_ + 1) % 120;
    if (frameTimeCount_ < 120) frameTimeCount_++;

    if (frameCounter_ == 1 || frameCounter_ % 4 == 0) {
        publishTelemetry(physMs, cullMs, renderCpuMs, streamMs, totalMs, stats[0], stats[1]);
    }
}

void GwtsNativeEngine::publishTelemetry(float physMs, float cullMs, float renderCpuMs, float streamMs, float /*totalMs*/, int32_t draws, int32_t tris) {
    float sorted[120];
    const int n = std::max(1, frameTimeCount_);
    for (int i = 0; i < n; ++i) sorted[i] = frameTimesMs_[i];
    std::sort(sorted, sorted + n);
    const float p50 = sorted[std::clamp((n * 50) / 100, 0, n - 1)];
    const float p95 = sorted[std::clamp((n * 95) / 100, 0, n - 1)];
    const float p99 = sorted[std::clamp((n * 99) / 100, 0, n - 1)];

    const int writeIdx = 1 - activeTelemetryIdx_.load(std::memory_order_relaxed);
    NativeTelemetrySnapshot& snap = telemetryBuffers_[writeIdx];
    snap.fps = p50 > 0.1f ? std::min(120.0f, 1000.0f / p50) : 60.0f;
    snap.targetFpsMode = targetFpsMode_;
    snap.effectiveFpsMode = effectiveFpsMode_;
    snap.p50Ms = p50; snap.p95Ms = p95; snap.p99Ms = p99;
    snap.physicsMs = physMs; snap.cullMs = cullMs; snap.renderCpuMs = renderCpuMs; snap.streamMs = streamMs;
    snap.drawCalls = draws; snap.activeTriangles = tris;
    snap.pssMb = 96;
    snap.camWorldX = targetX_; snap.camWorldY = targetY_; snap.camWorldZ = targetZ_;
    snap.originTileX = floatingOrigin_.originTileX; snap.originTileZ = floatingOrigin_.originTileZ;
    snap.activeFullCells = worldPartition_.activeFullCount;
    snap.activeHlodCells = worldPartition_.activeHlodCount;
    snap.renderScale = renderScale_;
    snap.thermalThrottled = thermalThrottled_;
    snap.cameraPassMode = cameraPassMode_;
    snap.raycastProbeDistM = raycastHit_.hit ? static_cast<float>(raycastHit_.distance) : -1.0f;
    snap.lod0Count = virtualGeo_.lod0Count; snap.lod1Count = virtualGeo_.lod1Count;
    snap.lod2Count = virtualGeo_.lod2Count; snap.lod3Count = virtualGeo_.lod3Count;
    snap.coneCulledCount = virtualGeo_.coneCulledCount;
    snap.frustumCulledCount = virtualGeo_.frustumCulledCount;
    snap.groundY = static_cast<float>(groundHit_.hitY);
    snap.waterDepthM = groundHit_.waterDepthM;

    const double lookX = targetX_ - floatingOrigin_.cameraWorldPos.x;
    const double lookZ = targetZ_ - floatingOrigin_.cameraWorldPos.z;
    const double deg = std::fmod(std::atan2(lookX, -lookZ) * (180.0 / kPi) + 360.0, 360.0);
    snap.headingDeg = static_cast<float>(deg);
    snap.speedKmh = static_cast<float>(speedMps_ * 3.6);
    snap.isPaused = engineLoop_.isPaused;
    snap.airPressureBar = playerBrakes_.airPressureBar;
    snap.absActive = playerBrakes_.absActive;
    snap.retarderStage = playerBrakes_.retarderStage;
    snap.parkingBrake = playerBrakes_.parkingBrake;
    snap.engineRpm = static_cast<float>(playerPowertrain_.engineRpm);
    snap.currentGear = playerPowertrain_.currentGear;
    snap.needsTowRecovery = playerHydro_.needsTowRecovery;
    snap.engineHealth = playerDamage_.engineHealth;

    std::snprintf(snap.surfaceName, sizeof(snap.surfaceName), "%s", surfaceTypeName(groundHit_.surfaceType));
    std::snprintf(snap.regionName, sizeof(snap.regionName), "%s", resolveRegionName(targetX_, targetZ_, groundHit_.inTunnel, groundHit_.onBridge));
    std::snprintf(snap.qualityTierLabel, sizeof(snap.qualityTierLabel), "%s", gpuLabel_.c_str());

    activeTelemetryIdx_.store(writeIdx, std::memory_order_release);
}

const char* GwtsNativeEngine::resolveRegionName(double x, double z, bool inTunnel, bool onBridge) {
    if (inTunnel) return "Alpine Tunnel (1.2 km)";
    if (onBridge) return "River Viaduct";
    if (x < -5800.0 && z >= -900.0 && z <= 900.0) return "Calais Seaport";
    if (x < -7600.0) return "Atlantic Ocean";
    if (x >= -3900.0 && x <= -1100.0 && z >= -4000.0 && z <= -2800.0) return "Regional Airport";
    if (x >= -700.0 && x <= -150.0 && z >= 80.0 && z <= 360.0) return "Company HQ Yard";
    if (x >= -1100.0 && x <= 1100.0 && z >= -1100.0 && z <= 1100.0) return "Metro Central";
    if (x < -2000.0 && z < -8000.0) return "Lille Plains";
    if (x > 6500.0 && z < -6000.0) return "Brussels / Ruhr";
    if (x > 11000.0 && z > 18000.0) return "Milan South";
    if (x > 9000.0 && z > 8000.0) return "Zurich Piedmont";
    if (x > 3400.0 || z > 4200.0) return "High Alps";
    if (z >= 1300.0 && z <= 2600.0 && x >= -4800.0 && x <= 3400.0) return "River Basin";
    return "Continental Europe";
}

void GwtsNativeEngine::handleTouchDown(int32_t pointerId, float x, float y) {
    playerHasInteracted_ = true;

    // 0. Career Flow Screens (Splash -> 3-Step Onboarding -> ETS2 Home Hub -> Showroom -> Map -> Pickup Board)
    if (worldPostInitApplied_) {
        if (career_.screenMode == CareerScreenMode::SPLASH_HOME) {
            if ((career_.hasSavedCareer || career_.companyFounded) &&
                careerHudRects_.homeResumeBtn.contains(x, y)) {
                career_.companyFounded = true;
                if (career_.ownedMask == 0) {
                    career_.markVehicleOwned(FleetVehicleClass::SEMI_TRUCK);
                }
                syncShowroomIndexToClass(activeVehicleClass_);
                showroomPreviewClass_ = static_cast<FleetVehicleClass>(-1);
                career_.screenMode = CareerScreenMode::HOME_HUB;
                return;
            }
            if (careerHudRects_.homeGoogleBtn.contains(x, y)) {
                if (!career_.googleSignedIn) {
                    enqueueCareerAction("GOOGLE_SIGNIN");
                } else {
                    if (career_.hasSavedCareer || career_.companyFounded) {
                        career_.companyFounded = true;
                        if (career_.ownedMask == 0) career_.markVehicleOwned(FleetVehicleClass::SEMI_TRUCK);
                        syncShowroomIndexToClass(activeVehicleClass_);
                        showroomPreviewClass_ = static_cast<FleetVehicleClass>(-1);
                        career_.screenMode = CareerScreenMode::HOME_HUB;
                    } else {
                        career_.setupStep = 0;
                        career_.screenMode = CareerScreenMode::COMPANY_SETUP;
                    }
                }
                return;
            }
            if (careerHudRects_.homeGuestBtn.contains(x, y)) {
                if (career_.hasSavedCareer || career_.companyFounded) {
                    career_.companyFounded = false;
                }
                career_.setupStep = 0;
                career_.screenMode = CareerScreenMode::COMPANY_SETUP;
                return;
            }
            return;
        }

        if (career_.screenMode == CareerScreenMode::COMPANY_SETUP) {
            static constexpr char kKeyChars[29] = {
                'Q','W','E','R','T','Y','U','I','O','P',
                'A','S','D','F','G','H','J','K','L',
                'Z','X','C','V','B','N','M','-',' ','<'
            };
            if (career_.setupStep == 0) {
                if (careerHudRects_.setupAgeMinusBtn.contains(x, y)) {
                    career_.driverAge = std::max(18, career_.driverAge - 1);
                    return;
                }
                if (careerHudRects_.setupAgePlusBtn.contains(x, y)) {
                    career_.driverAge = std::min(99, career_.driverAge + 1);
                    return;
                }
                static const char* kCountries[6] = {"GERMANY", "FRANCE", "UK", "ITALY", "SPAIN", "POLAND"};
                for (int i = 0; i < 6; ++i) {
                    if (careerHudRects_.setupCountryBtn[i].contains(x, y)) {
                        career_.driverCountry = kCountries[i];
                        return;
                    }
                }
                for (int i = 0; i < 29; ++i) {
                    if (careerHudRects_.companyKeyBtn[i].contains(x, y)) {
                        const char ch = kKeyChars[i];
                        if (ch == '<') {
                            if (!career_.driverName.empty()) career_.driverName.pop_back();
                        } else if (ch == ' ') {
                            if (!career_.driverName.empty() && career_.driverName.size() < 20 &&
                                career_.driverName.back() != ' ') {
                                career_.driverName.push_back(' ');
                            }
                        } else if (career_.driverName.size() < 20) {
                            career_.driverName.push_back(ch);
                        }
                        return;
                    }
                }
                if (careerHudRects_.setupBackBtn.contains(x, y)) {
                    career_.screenMode = CareerScreenMode::SPLASH_HOME;
                    return;
                }
                if (careerHudRects_.setupNextBtn.contains(x, y)) {
                    if (career_.driverName.empty()) career_.driverName = "ALEX MERCER";
                    career_.setupStep = 1;
                    return;
                }
                return;
            }
            if (career_.setupStep == 1) {
                static const char* kPresets[6] = {
                    "EUROTRANS", "ALPINE HAUL", "NORDIC LINE",
                    "RHINE CARGO", "CALAIS PORT", "MILAN FREIGHT"
                };
                for (int i = 0; i < 6; ++i) {
                    if (careerHudRects_.companyPresetBtn[i].contains(x, y)) {
                        career_.companyName = kPresets[i];
                        career_.hiringCompany = kPresets[i];
                        return;
                    }
                }
                for (int i = 0; i < 16; ++i) {
                    if (careerHudRects_.companyEmblemBtn[i].contains(x, y)) {
                        career_.selectedEmblemId = i;
                        return;
                    }
                }
                for (int i = 0; i < 29; ++i) {
                    if (careerHudRects_.companyKeyBtn[i].contains(x, y)) {
                        const char ch = kKeyChars[i];
                        if (ch == '<') {
                            if (!career_.companyName.empty()) career_.companyName.pop_back();
                        } else if (ch == ' ') {
                            if (!career_.companyName.empty() && career_.companyName.size() < 20 &&
                                career_.companyName.back() != ' ') {
                                career_.companyName.push_back(' ');
                            }
                        } else if (career_.companyName.size() < 20) {
                            career_.companyName.push_back(ch);
                        }
                        career_.hiringCompany = career_.companyName;
                        return;
                    }
                }
                if (careerHudRects_.setupBackBtn.contains(x, y)) {
                    career_.setupStep = 0;
                    return;
                }
                if (careerHudRects_.setupNextBtn.contains(x, y)) {
                    if (career_.companyName.empty()) career_.companyName = "EUROTRANS LOGISTICS";
                    career_.hiringCompany = career_.companyName;
                    career_.setupStep = 2;
                    return;
                }
                return;
            }
            // Step 2: Select First City HQ on Interactive Europe Map
            for (int i = 0; i < GwtsCareerSystem::kEuropeCityCount; ++i) {
                if (careerHudRects_.setupCityBtn[i].contains(x, y)) {
                    career_.startingCityIndex = i;
                    career_.selectedMapCityIndex = i;
                    career_.generateOffers();
                    return;
                }
            }
            if (careerHudRects_.setupBackBtn.contains(x, y)) {
                career_.setupStep = 1;
                return;
            }
            if (careerHudRects_.companyConfirmBtn.contains(x, y) ||
                careerHudRects_.setupNextBtn.contains(x, y)) {
                if (career_.driverName.empty()) career_.driverName = "ALEX MERCER";
                if (career_.companyName.empty()) career_.companyName = "EUROTRANS LOGISTICS";
                career_.hiringCompany = career_.companyName;
                career_.companyFounded = true;
                career_.hasSavedCareer = true;
                career_.markVehicleOwned(FleetVehicleClass::SEMI_TRUCK);
                career_.setShowroomFilter(ShowroomFilterTab::ALL_ROAD);
                career_.showroomIndex = 4; // Scania S730 V8
                activeVehicleClass_ = FleetVehicleClass::SEMI_TRUCK;
                showroomPreviewClass_ = static_cast<FleetVehicleClass>(-1);
                career_.screenMode = CareerScreenMode::HOME_HUB;
                enqueueCareerSave();
                return;
            }
            return;
        }

        if (career_.screenMode == CareerScreenMode::HOME_HUB) {
            if (showNativeSettings_) {
                if (hudLayout_.settingsPanel.contains(x, y)) {
                    handleSettingsPanelTouch(x, y);
                } else {
                    showNativeSettings_ = false;
                    confirmResetArmed_ = false;
                }
                return;
            }
            if (careerHudRects_.homeHubDriveBtn.contains(x, y)) {
                FleetVehicleClass chosen = activeVehicleClass_;
                if (!career_.isVehicleOwned(chosen)) {
                    chosen = FleetVehicleClass::SEMI_TRUCK;
                    career_.markVehicleOwned(chosen);
                }
                spawnInWorldAtCity(career_.startingCityIndex, chosen);
                career_.screenMode = CareerScreenMode::IN_WORLD;
                enqueueCareerSave();
                return;
            }
            if (careerHudRects_.homeHubShowroomBtn.contains(x, y)) {
                career_.setShowroomFilter(ShowroomFilterTab::ALL_ROAD);
                career_.screenMode = CareerScreenMode::SHOWROOM;
                showroomPreviewClass_ = static_cast<FleetVehicleClass>(-1);
                return;
            }
            if (careerHudRects_.homeHubMapBtn.contains(x, y)) {
                europeMapReturnMode_ = CareerScreenMode::HOME_HUB;
                career_.screenMode = CareerScreenMode::EUROPE_MAP_MODAL;
                return;
            }
            if (careerHudRects_.homeHubJobsBtn.contains(x, y)) {
                europeMapReturnMode_ = CareerScreenMode::HOME_HUB;
                career_.screenMode = CareerScreenMode::PICKUP_JOB_BOARD;
                return;
            }
            if (careerHudRects_.homeHubSettingsBtn.contains(x, y)) {
                showNativeSettings_ = true;
                confirmResetArmed_ = false;
                return;
            }
            if (careerHudRects_.homeHubGoogleBtn.contains(x, y)) {
                if (!career_.googleSignedIn) {
                    enqueueCareerAction("GOOGLE_SIGNIN");
                } else {
                    showNativeSettings_ = true;
                    settingsTab_ = 3;
                    confirmResetArmed_ = false;
                }
                return;
            }
            if (!touchOrbitActive_) {
                touchOrbitActive_ = true;
                touchOrbitPointerId_ = pointerId;
                touchLastOrbitX_ = x;
                touchLastOrbitY_ = y;
                touchOrbitStartX_ = x;
                touchOrbitStartY_ = y;
                touchOrbitDragged_ = false;
            }
            return;
        }

        if (career_.screenMode == CareerScreenMode::SHOWROOM) {
            for (int c = 0; c < 7; ++c) {
                if (careerHudRects_.showroomCatBtn[c].contains(x, y)) {
                    career_.setShowroomFilter(static_cast<ShowroomFilterTab>(c));
                    return;
                }
            }
            const auto& cat = career_.catalog();
            const int count = static_cast<int>(cat.size());
            if (count > 0 && careerHudRects_.showroomPrevBtn.contains(x, y)) {
                career_.cycleShowroom(-1);
                return;
            }
            if (count > 0 && careerHudRects_.showroomNextBtn.contains(x, y)) {
                career_.cycleShowroom(+1);
                return;
            }
            if (careerHudRects_.showroomBackBtn.contains(x, y)) {
                FleetVehicleClass chosen = activeVehicleClass_;
                if (!career_.isVehicleOwned(chosen)) {
                    for (const auto& item : cat) {
                        if (career_.isVehicleOwned(item.vehicleClass)) {
                            chosen = item.vehicleClass;
                            break;
                        }
                    }
                    if (!career_.isVehicleOwned(chosen)) {
                        chosen = FleetVehicleClass::SEMI_TRUCK;
                        career_.markVehicleOwned(chosen);
                    }
                }
                activeVehicleClass_ = chosen;
                syncShowroomIndexToClass(chosen);
                showroomPreviewClass_ = static_cast<FleetVehicleClass>(-1);
                career_.screenMode = CareerScreenMode::HOME_HUB;
                return;
            }
            if (count > 0 && careerHudRects_.showroomActionBtn.contains(x, y)) {
                const auto& item = cat[std::clamp(career_.showroomIndex, 0, count - 1)];
                const bool owned = career_.isVehicleOwned(item.vehicleClass);
                if (!owned && career_.balanceEur >= item.priceEur) {
                    career_.balanceEur -= item.priceEur;
                    career_.markVehicleOwned(item.vehicleClass);
                    enqueueCareerSave();
                }
                if (career_.isVehicleOwned(item.vehicleClass)) {
                    spawnInWorldAtCity(career_.startingCityIndex, item.vehicleClass);
                    career_.screenMode = CareerScreenMode::IN_WORLD;
                    enqueueCareerSave();
                }
                return;
            }
            if (!touchOrbitActive_) {
                touchOrbitActive_ = true;
                touchOrbitPointerId_ = pointerId;
                touchLastOrbitX_ = x;
                touchLastOrbitY_ = y;
                touchOrbitStartX_ = x;
                touchOrbitStartY_ = y;
                touchOrbitDragged_ = false;
            }
            return;
        }

        if (career_.screenMode == CareerScreenMode::EUROPE_MAP_MODAL) {
            if (careerHudRects_.europeMapCloseBtn.contains(x, y)) {
                career_.screenMode = europeMapReturnMode_;
                return;
            }
            for (int i = 0; i < GwtsCareerSystem::kEuropeCityCount; ++i) {
                if (careerHudRects_.europeMapCityBtn[i].contains(x, y)) {
                    career_.selectedMapCityIndex = i;
                    return;
                }
            }
            if (careerHudRects_.europeMapTravelBtn.contains(x, y)) {
                FleetVehicleClass chosen = activeVehicleClass_;
                if (!career_.isVehicleOwned(chosen)) {
                    chosen = FleetVehicleClass::SEMI_TRUCK;
                    career_.markVehicleOwned(chosen);
                }
                spawnInWorldAtCity(career_.selectedMapCityIndex, chosen);
                career_.screenMode = CareerScreenMode::IN_WORLD;
                enqueueCareerSave();
                return;
            }
            return;
        }

        if (career_.screenMode == CareerScreenMode::PICKUP_JOB_BOARD) {
            if (careerHudRects_.jobCloseBtn.contains(x, y)) {
                career_.screenMode = (europeMapReturnMode_ == CareerScreenMode::HOME_HUB)
                    ? CareerScreenMode::HOME_HUB
                    : CareerScreenMode::IN_WORLD;
                return;
            }
            const auto& offers = career_.jobOffers();
            for (int i = 0; i < 5 && i < static_cast<int>(offers.size()); ++i) {
                if (careerHudRects_.jobCardBtn[i].contains(x, y)) {
                    career_.activeJob = offers[i];
                    career_.hasActiveJob = true;
                    if (europeMapReturnMode_ == CareerScreenMode::HOME_HUB) {
                        spawnInWorldAtCity(career_.startingCityIndex, activeVehicleClass_);
                    } else {
                        syncVehicleMassAndSuspension();
                    }
                    career_.screenMode = CareerScreenMode::IN_WORLD;
                    enqueueCareerSave();
                    return;
                }
            }
            return;
        }

        if (career_.screenMode == CareerScreenMode::IN_WORLD) {
            if (showNativeSettings_) {
                if (hudLayout_.settingsPanel.contains(x, y)) {
                    handleSettingsPanelTouch(x, y);
                    return;
                }
                if (!hudLayout_.settingsBtn.contains(x, y)) {
                    showNativeSettings_ = false;
                    confirmResetArmed_ = false;
                    return;
                }
            }
            if (careerHudRects_.showroomQuickBtn.contains(x, y)) {
                syncShowroomIndexToClass(activeVehicleClass_);
                showroomPreviewClass_ = static_cast<FleetVehicleClass>(-1);
                career_.screenMode = CareerScreenMode::HOME_HUB;
                showNativeProfiler_ = false;
                showNativeFastTravel_ = false;
                showNativeEnvPanel_ = false;
                showNativeSettings_ = false;
                confirmResetArmed_ = false;
                return;
            }
            if (!career_.hasActiveJob && careerHudRects_.pickupPromptBtn.contains(x, y)) {
                europeMapReturnMode_ = CareerScreenMode::IN_WORLD;
                career_.screenMode = CareerScreenMode::PICKUP_JOB_BOARD;
                return;
            }
            if (careerHudRects_.blinkerLeftBtn.contains(x, y)) {
                career_.leftBlinkerOn = !career_.leftBlinkerOn;
                if (career_.leftBlinkerOn) career_.rightBlinkerOn = false;
                return;
            }
            if (careerHudRects_.hazardBtn.contains(x, y)) {
                career_.hazardOn = !career_.hazardOn;
                return;
            }
            if (careerHudRects_.blinkerRightBtn.contains(x, y)) {
                career_.rightBlinkerOn = !career_.rightBlinkerOn;
                if (career_.rightBlinkerOn) career_.leftBlinkerOn = false;
                return;
            }
            if (careerHudRects_.engineStartBtn.contains(x, y)) {
                if (!engineStarterCranking_) {
                    if (engineIgnitionOn_) {
                        engineIgnitionOn_ = false;
                        engineStarterCranking_ = false;
                        engineCrankTimer_ = 0.0f;
                        if (activeVehicleClass_ == FleetVehicleClass::SEMI_TRUCK) {
                            truckCtrl_.setColdStart();
                        }
                    } else {
                        engineStarterCranking_ = true;
                        engineCrankTimer_ = 0.65f;
                        audioEngine_.triggerStarterCatch();
                        if (activeVehicleClass_ == FleetVehicleClass::SEMI_TRUCK) {
                            truckCtrl_.ignitionStage = TruckIgnitionStage::CRANKING;
                            truckCtrl_.starterSwitchHeld = true;
                            truckCtrl_.crankTimerSec = 0.0;
                        }
                    }
                }
                return;
            }
            if (careerHudRects_.wiperQuickBtn.contains(x, y)) {
                const int nxt = (static_cast<int>(wetnessFx_.wiperMode()) + 1) % 4;
                wetnessFx_.setWiperMode(static_cast<WiperMode>(nxt));
                return;
            }
            if (careerHudRects_.lightsQuickBtn.contains(x, y)) {
                if (!headlightsOn_) { headlightsOn_ = true; highBeamOn_ = false; }
                else if (!highBeamOn_) { highBeamOn_ = true; }
                else { headlightsOn_ = false; highBeamOn_ = false; }
                return;
            }
            if (careerHudRects_.hornBtn.contains(x, y)) {
                career_.hornHeld = true;
                return;
            }
        }
    }

    // 1. Top-Right Action Bar (Game-first: Pause, Cam, Settings, World Map visible; Dev tools gated behind showDevToolbarInHud_)
    if (hudLayout_.pauseBtn.contains(x, y)) {
        if (engineLoop_.isPaused) engineLoop_.resume(nowNanos());
        else engineLoop_.pause();
        return;
    }
    if (showDevToolbarInHud_ && hudLayout_.fpsBtn.contains(x, y)) {
        targetFpsMode_ = (targetFpsMode_ + 1) % 3;
        effectiveFpsMode_ = targetFpsMode_;
        return;
    }
    if (hudLayout_.camBtn.contains(x, y)) {
        if (entryExit_.isOnFoot()) {
            onFootCamView_ = (onFootCamView_ + 1) % 3;
        } else {
            drivingCamView_ = (drivingCamView_ + 1) % 6;
        }
        return;
    }
    if (hudLayout_.settingsBtn.contains(x, y)) {
        showNativeSettings_ = !showNativeSettings_;
        confirmResetArmed_ = false;
        if (showNativeSettings_) {
            showNativeProfiler_ = false;
            showNativeFastTravel_ = false;
            showNativeEnvPanel_ = false;
        }
        return;
    }
    if (showDevToolbarInHud_ && hudLayout_.envBtn.contains(x, y)) {
        showNativeEnvPanel_ = !showNativeEnvPanel_;
        if (showNativeEnvPanel_) {
            showNativeProfiler_ = false;
            showNativeFastTravel_ = false;
            showNativeSettings_ = false;
        }
        return;
    }
    if (showDevToolbarInHud_ && hudLayout_.statsBtn.contains(x, y)) {
        showNativeProfiler_ = !showNativeProfiler_;
        if (showNativeProfiler_) {
            showNativeFastTravel_ = false;
            showNativeEnvPanel_ = false;
            showNativeSettings_ = false;
        }
        return;
    }
    if (hudLayout_.mapBtn.contains(x, y)) {
        if (worldPostInitApplied_) {
            europeMapReturnMode_ = CareerScreenMode::IN_WORLD;
            career_.screenMode = CareerScreenMode::EUROPE_MAP_MODAL;
            showNativeProfiler_ = false;
            showNativeFastTravel_ = false;
            showNativeEnvPanel_ = false;
            showNativeSettings_ = false;
        }
        return;
    }

    // 1b. Upper-Left Fleet Switcher (cycles ONLY purchased vehicles, or opens Showroom if <= 1 owned)
    if (hudLayout_.fleetSwitchBtn.contains(x, y)) {
        if (!worldPostInitApplied_) return;
        static constexpr FleetVehicleClass kDrivable[9] = {
            FleetVehicleClass::SEMI_TRUCK,
            FleetVehicleClass::DELIVERY_VAN,
            FleetVehicleClass::MINIVAN,
            FleetVehicleClass::EXECUTIVE_SEDAN,
            FleetVehicleClass::CITY_BUS,
            FleetVehicleClass::MOTORCYCLE,
            FleetVehicleClass::RAIL_TRAIN,
            FleetVehicleClass::FERRY_SHIP,
            FleetVehicleClass::AIRPLANE
        };
        int curIdx = 0;
        for (int i = 0; i < 9; ++i) {
            if (kDrivable[i] == activeVehicleClass_) { curIdx = i; break; }
        }
        for (int step = 1; step <= 9; ++step) {
            const FleetVehicleClass cand = kDrivable[(curIdx + step) % 9];
            if (career_.isVehicleOwned(cand) && cand != activeVehicleClass_) {
                switchFleetClass(cand, true);
                syncShowroomIndexToClass(cand);
                return;
            }
        }
        career_.setShowroomFilter(ShowroomFilterTab::ALL_ROAD);
        career_.screenMode = CareerScreenMode::SHOWROOM;
        showroomPreviewClass_ = static_cast<FleetVehicleClass>(-1);
        return;
    }
    if (hudLayout_.enterExitBtn.contains(x, y)) {
        if (!worldPostInitApplied_) return;
        if (entryExit_.isSeated()) {
            if (activeVehicleClass_ == FleetVehicleClass::MOTORCYCLE) {
                motoCtrl_.setMounted(false);
            }
            entryExit_.beginDisembark(
                activeVehicleClass_, playerBody_, doorAnimator_, world_,
                [this](double wx, double wy, double wz, double r) {
                    double px = 0.0, pz = 0.0;
                    return urbanBuilder_.checkBuildingCollision(wx, wy, wz, r, px, pz);
                }
            );
        } else if (entryExit_.isOnFoot()) {
            entryExit_.beginClimbIn(
                activeVehicleClass_, playerBody_, doorAnimator_,
                targetX_, targetY_, targetZ_
            );
            if (activeVehicleClass_ == FleetVehicleClass::MOTORCYCLE) {
                motoCtrl_.setMounted(true);
            }
        }
        return;
    }
    if (hudLayout_.doorToggleBtn.contains(x, y)) {
        audioEngine_.triggerDoorLatch(!doorAnimator_.isDoorOpen("door_fl", 0.2));
        switch (activeVehicleClass_) {
            case FleetVehicleClass::DELIVERY_VAN:
            case FleetVehicleClass::MINIVAN:
                vanCtrl_.toggleSlidingSideDoor(doorAnimator_);
                break;
            case FleetVehicleClass::CITY_BUS:
                busCtrl_.toggleFrontDoor(doorAnimator_);
                break;
            case FleetVehicleClass::MOTORCYCLE:
                motoCtrl_.toggleKickstand(speedMps_);
                break;
            case FleetVehicleClass::FERRY_SHIP:
                ferryCtrl_.requestSternRampLower(!ferryCtrl_.rampLowered, playerHydro_.waterDepthM, doorAnimator_);
                break;
            case FleetVehicleClass::AIRPLANE:
                planeCtrl_.toggleAirstair(doorAnimator_, playerBody_);
                break;
            default:
                doorAnimator_.toggleDoor("door_fl");
                break;
        }
        return;
    }

    // 2. Phase 06 ETS2 4-Tab Settings Modal (CTRL / GFX / WORLD / CLOUD)
    if (showNativeSettings_ && hudLayout_.settingsPanel.contains(x, y)) {
        handleSettingsPanelTouch(x, y);
        return;
    }

    // 2b. Environment & Shader Control Panel
    if (showNativeEnvPanel_ && hudLayout_.envPanel.contains(x, y)) {
        if (hudLayout_.envTimeMinusBtn.contains(x, y)) { worldClock_.advanceHours(-2.0); return; }
        if (hudLayout_.envTimePlusBtn.contains(x, y))  { worldClock_.advanceHours( 2.0); return; }
        if (hudLayout_.envWeatherBtn.contains(x, y)) {
            weatherPreset_ = static_cast<WeatherPreset>((static_cast<int>(weatherPreset_) + 1) % 6);
            return;
        }
        if (hudLayout_.envLightsBtn.contains(x, y)) {
            if (!headlightsOn_) { headlightsOn_ = true; highBeamOn_ = false; }
            else if (!highBeamOn_) { highBeamOn_ = true; }
            else { headlightsOn_ = false; highBeamOn_ = false; }
            return;
        }
        if (hudLayout_.envMirrorBtn.contains(x, y)) {
            sideMirrorRenderer_.setQualityMode((sideMirrorRenderer_.qualityMode() + 1) % 3);
            return;
        }
        if (hudLayout_.envWiperBtn.contains(x, y)) {
            const int nxt = (static_cast<int>(wetnessFx_.wiperMode()) + 1) % 4;
            wetnessFx_.setWiperMode(static_cast<WiperMode>(nxt));
            return;
        }
        for (int g = 0; g < 4; ++g) {
            const float step = hudLayout_.envGradePlusBtn[g].contains(x, y) ? 1.0f :
                               (hudLayout_.envGradeMinusBtn[g].contains(x, y) ? -1.0f : 0.0f);
            if (step != 0.0f) {
                if (g == 0) postColorParams_.exposureEv += step * 0.25f;
                else if (g == 1) postColorParams_.contrast += step * 0.08f;
                else if (g == 2) postColorParams_.saturation += step * 0.10f;
                else if (g == 3) postColorParams_.gamma += step * 0.10f;
                postColorParams_.clamp();
                return;
            }
        }
        return;
    }

    // 3. Fast Travel drawer (7 real-world locations)
    if (showNativeFastTravel_ && hudLayout_.fastTravelPanel.contains(x, y)) {
        struct Dest { double x, y, z, yaw; };
        static constexpr Dest kDests[SlateHudLayout::kFastTravelCount] = {
            {  -525.0,   14.0,   210.0, kPi  },  // 0: Company HQ Yard
            { 14200.0,  280.0, 12800.0, 0.85 },  // 1: Zurich Piedmont (E50)
            { -5200.0,   42.0,-14200.0, 0.00 },  // 2: Lille Plains (M1 North)
            {  4515.0,  420.0,  6200.0, kPi  },  // 3: Alpine Tunnel W
            {  3920.0,  235.0,  3920.0, 2.35 },  // 4: Strasbourg Gorge
            { -2400.0,   18.0, -3560.0, 0.25 },  // 5: Regional Airport
            { -6050.0,    2.4,   -50.0, 1.57 }   // 6: Calais Seaport
        };
        for (int i = 0; i < SlateHudLayout::kFastTravelCount; ++i) {
            if (hudLayout_.fastTravelItems[i].contains(x, y)) {
                orbitYawRad_ = kDests[i].yaw;
                orbitPitchRad_ = (i == 3) ? 0.16 : 0.26;
                pushInput(InputActionType::TELEPORT, kDests[i].x, kDests[i].y, kDests[i].z, 0);
                showNativeFastTravel_ = false;
                return;
            }
        }
        return;
    }

    // 3b. Submerged Tow Recovery button (only visible when vehicle sunk deep into water / seabed)
    if (playerHydro_.needsTowRecovery && hudLayout_.towRecoveryBtn.contains(x, y)) {
        recoverSubmergedPlayerVehicle();
        return;
    }

    // 3c. Dismiss Walkaround Inspection Clipboard when open
    if (entryExit_.isOnFoot() && walkaround_.inspection.open) {
        const float cw = hudLayout_.scale * 240.0f;
        const float ch = hudLayout_.scale * 138.0f;
        const float cx = (hudLayout_.vpW - cw) * 0.5f;
        const float cy = (hudLayout_.vpH - ch) * 0.44f;
        if (x >= cx && x <= cx + cw && y >= cy && y <= cy + ch) {
            walkaround_.inspection.open = false;
            return;
        }
    }

    // 4. On-Foot Sprint / Interact Controls vs Seated Driving Pedals
    if (entryExit_.isOnFoot()) {
        if (hudLayout_.sprintBtn.contains(x, y)) {
            sprintToggled_ = !sprintToggled_;
            return;
        }
        if (hudLayout_.interactBtn.contains(x, y)) {
            interactBtnHeld_ = true;
            interactBtnPtrId_ = pointerId;
            if (walkaround_.fuel.stage == FuelHoseStage::BREAKAWAY_FINE) {
                walkaround_.replaceNozzleOnPump();
                return;
            }
            if (currentInteractTarget_.hasTarget) {
                switch (currentInteractTarget_.kind) {
                    case InteractableTargetKind::CAB_DOOR:
                        if (walkaround_.fuel.stage == FuelHoseStage::HOLDING_NOZZLE) {
                            walkaround_.plugNozzleIntoTank(playerBody_.pos.x, playerBody_.pos.y + 0.85, playerBody_.pos.z);
                        } else if (currentInteractTarget_.actionVariant == 0) {
                            audioEngine_.triggerDoorLatch(!doorAnimator_.isDoorOpen("door_fl", 0.2));
                            doorAnimator_.toggleDoor("door_fl");
                            interactionRay_.cycleActionVariant();
                        } else if (currentInteractTarget_.actionVariant == 1) {
                            entryExit_.beginClimbIn(activeVehicleClass_, playerBody_, doorAnimator_, targetX_, targetY_, targetZ_);
                            if (activeVehicleClass_ == FleetVehicleClass::MOTORCYCLE) {
                                motoCtrl_.setMounted(true);
                            }
                        } else {
                            walkaround_.inspectTire(playerDamage_.tiresHealth, playerDamage_.engineHealth, playerBrakes_.airPressureBar);
                            interactionRay_.cycleActionVariant();
                        }
                        break;
                    case InteractableTargetKind::FUEL_NOZZLE:
                        if (walkaround_.fuel.stage == FuelHoseStage::IDLE) {
                            walkaround_.grabFuelNozzle(currentInteractTarget_.hitX, currentInteractTarget_.hitY - 1.1,
                                                       currentInteractTarget_.hitZ, static_cast<float>(playerFuelLevel01_), 800.0f);
                        } else if (walkaround_.fuel.stage == FuelHoseStage::HOLDING_NOZZLE) {
                            if (std::hypot(playerBody_.pos.x - walkaround_.fuel.dispenserX,
                                           playerBody_.pos.z - walkaround_.fuel.dispenserZ) <= GwtsWalkaroundSystem::kMaxHoseReachM) {
                                walkaround_.plugNozzleIntoTank(playerBody_.pos.x, playerBody_.pos.y + 0.85, playerBody_.pos.z);
                            } else {
                                walkaround_.replaceNozzleOnPump();
                            }
                        }
                        break;
                    case InteractableTargetKind::TIRE_INSPECT:
                    case InteractableTargetKind::TRAILER_HITCH:
                        walkaround_.inspectTire(playerDamage_.tiresHealth, playerDamage_.engineHealth, playerBrakes_.airPressureBar);
                        break;
                    case InteractableTargetKind::CARGO_PALLET:
                        walkaround_.interactPallet();
                        break;
                    case InteractableTargetKind::RAIL_SWITCH:
                        if (worldPostInitApplied_) {
                            trainCtrl_.toggleTurnoutSwitch(world_.railNetwork);
                        }
                        break;
                    case InteractableTargetKind::DISPATCH_TERMINAL:
                        europeMapReturnMode_ = CareerScreenMode::IN_WORLD;
                        career_.screenMode = CareerScreenMode::PICKUP_JOB_BOARD;
                        break;
                    default:
                        break;
                }
            } else if (walkaround_.fuel.stage == FuelHoseStage::HOLDING_NOZZLE &&
                       std::hypot(playerBody_.pos.x - targetX_, playerBody_.pos.z - targetZ_) <= 3.8) {
                walkaround_.plugNozzleIntoTank(playerBody_.pos.x, playerBody_.pos.y + 0.85, playerBody_.pos.z);
            }
            return;
        }
    }
    if (!entryExit_.isOnFoot()) {
        if (hudLayout_.accelPedalBtn.contains(x, y)) {
            accelPedalHeld_ = true;
            accelPedalPtrId_ = pointerId;
            rawInput_.accelPedalHeld = true;
            return;
        }
        if (hudLayout_.brakePedalBtn.contains(x, y)) {
            brakePedalHeld_ = true;
            brakePedalPtrId_ = pointerId;
            rawInput_.brakePedalHeld = true;
            return;
        }
        if (hudLayout_.gearBtn.contains(x, y)) {
            if (activeVehicleClass_ == FleetVehicleClass::RAIL_TRAIN) {
                if (trainCtrl_.reverser == TrainReverser::FORWARD) trainCtrl_.setReverser(TrainReverser::NEUTRAL);
                else if (trainCtrl_.reverser == TrainReverser::NEUTRAL) trainCtrl_.setReverser(TrainReverser::REVERSE);
                else trainCtrl_.setReverser(TrainReverser::FORWARD);
            } else if (activeVehicleClass_ == FleetVehicleClass::FERRY_SHIP) {
                if (ferryCtrl_.telegraph == ShipTelegraph::STOP) ferryCtrl_.telegraph = ShipTelegraph::FULL_AHEAD;
                else if (ferryCtrl_.telegraph == ShipTelegraph::FULL_AHEAD || ferryCtrl_.telegraph == ShipTelegraph::HALF_AHEAD) ferryCtrl_.telegraph = ShipTelegraph::HALF_ASTERN;
                else ferryCtrl_.telegraph = ShipTelegraph::STOP;
            } else if (activeVehicleClass_ == FleetVehicleClass::AIRPLANE) {
                if (planeCtrl_.flightState.weightOnWheels) {
                    planeCtrl_.controlInput.reverseThrust = !planeCtrl_.controlInput.reverseThrust;
                } else {
                    planeCtrl_.toggleGear();
                }
            } else {
                const double absV = std::abs(speedMps_);
                if (playerPowertrain_.selector == GearSelector::DRIVE) {
                    if (!PowertrainSystem::requestSelector(playerPowertrain_, GearSelector::REVERSE, absV)) {
                        PowertrainSystem::requestSelector(playerPowertrain_, GearSelector::NEUTRAL, absV);
                    }
                } else if (playerPowertrain_.selector == GearSelector::NEUTRAL) {
                    if (absV < 1.0) {
                        PowertrainSystem::requestSelector(playerPowertrain_, GearSelector::REVERSE, absV);
                    } else {
                        PowertrainSystem::requestSelector(playerPowertrain_, GearSelector::DRIVE, absV);
                    }
                } else {
                    PowertrainSystem::requestSelector(playerPowertrain_, GearSelector::DRIVE, absV);
                }
            }
            return;
        }
        if (hudLayout_.transModeBtn.contains(x, y)) {
            if (activeVehicleClass_ != FleetVehicleClass::RAIL_TRAIN &&
                activeVehicleClass_ != FleetVehicleClass::FERRY_SHIP &&
                activeVehicleClass_ != FleetVehicleClass::AIRPLANE) {
                preferredTransMode_ = PowertrainSystem::cycleModeForClass(
                    playerPowertrainProf_.klass, preferredTransMode_);
                playerPowertrain_.mode = preferredTransMode_;
                enqueueCareerSave();
            }
            return;
        }
        if (hudLayout_.gearUpBtn.contains(x, y)) {
            if (activeVehicleClass_ == FleetVehicleClass::RAIL_TRAIN) {
                trainCtrl_.notchUp();
            } else if (activeVehicleClass_ == FleetVehicleClass::FERRY_SHIP) {
                ferryCtrl_.stepTelegraphUp();
            } else if (activeVehicleClass_ == FleetVehicleClass::AIRPLANE) {
                planeCtrl_.cycleFlaps();
            } else {
                PowertrainSystem::shiftUp(playerPowertrain_, playerPowertrainProf_);
            }
            return;
        }
        if (hudLayout_.gearDownBtn.contains(x, y)) {
            if (activeVehicleClass_ == FleetVehicleClass::RAIL_TRAIN) {
                trainCtrl_.notchDown();
            } else if (activeVehicleClass_ == FleetVehicleClass::FERRY_SHIP) {
                ferryCtrl_.stepTelegraphDown();
            } else if (activeVehicleClass_ == FleetVehicleClass::AIRPLANE) {
                if (planeCtrl_.flightState.weightOnWheels) {
                    planeCtrl_.controlInput.reverseThrust = !planeCtrl_.controlInput.reverseThrust;
                }
            } else {
                PowertrainSystem::shiftDown(playerPowertrain_, playerPowertrainProf_);
            }
            return;
        }
        if (hudLayout_.parkingBrakeBtn.contains(x, y)) {
            audioEngine_.triggerAirBrakeRelease(0.85f);
            if (activeVehicleClass_ == FleetVehicleClass::AIRPLANE) {
                planeCtrl_.parkingBrake = !planeCtrl_.parkingBrake;
            } else if (activeVehicleClass_ == FleetVehicleClass::RAIL_TRAIN) {
                trainCtrl_.autoAirBrake = (trainCtrl_.autoAirBrake == TrainAirBrakeNotch::RELEASE)
                    ? TrainAirBrakeNotch::SERVICE : TrainAirBrakeNotch::RELEASE;
            } else {
                playerBrakes_.parkingBrake = !playerBrakes_.parkingBrake;
            }
            return;
        }
        if (hudLayout_.retarderBtn.contains(x, y)) {
            if (activeVehicleClass_ == FleetVehicleClass::AIRPLANE) {
                planeCtrl_.toggleGear();
            } else if (activeVehicleClass_ == FleetVehicleClass::RAIL_TRAIN) {
                if (worldPostInitApplied_) trainCtrl_.toggleTurnoutSwitch(world_.railNetwork);
            } else {
                BrakingSystem::setRetarderStage(playerBrakes_, (playerBrakes_.retarderStage + 1) % 4);
            }
            return;
        }
        if (hudLayout_.auxContextBtn1.contains(x, y)) {
            switch (activeVehicleClass_) {
                case FleetVehicleClass::SEMI_TRUCK:
                    if (truckCtrl_.cruiseActive) truckCtrl_.cruiseActive = false;
                    else truckCtrl_.pressCruiseSetOrPlus(speedMps_ * 3.6);
                    break;
                case FleetVehicleClass::DELIVERY_VAN:
                case FleetVehicleClass::MINIVAN:
                    vanCtrl_.toggleRearDoors(doorAnimator_);
                    break;
                case FleetVehicleClass::EXECUTIVE_SEDAN:
                    carCtrl_.cycleDriveMode();
                    break;
                case FleetVehicleClass::CITY_BUS:
                    busCtrl_.toggleKneel(speedMps_);
                    break;
                case FleetVehicleClass::MOTORCYCLE:
                    motoCtrl_.triggerVisorWipe();
                    break;
                case FleetVehicleClass::RAIL_TRAIN:
                    trainCtrl_.togglePantograph();
                    break;
                case FleetVehicleClass::FERRY_SHIP:
                    ferryCtrl_.setAnchorDropped(!ferryCtrl_.anchorDropped);
                    break;
                case FleetVehicleClass::AIRPLANE:
                    planeCtrl_.cycleFlaps();
                    break;
                default:
                    break;
            }
            return;
        }
    }

    if (hudLayout_.zoomBtn.contains(x, y)) {
        if (orbitDistM_ < 36.0) orbitDistM_ = 58.0;
        else if (orbitDistM_ < 85.0) orbitDistM_ = 125.0;
        else orbitDistM_ = 26.0;
        return;
    }

    // 4b. Mode-Specific Steering Controls when Seated: BUTTONS or TILT calibration
    const SteeringInputMode steerMode = inputMapper_.settings().steeringInputMode;
    if (!entryExit_.isOnFoot()) {
        if (steerMode == SteeringInputMode::BUTTONS) {
            if (hudLayout_.steerLeftBtn.contains(x, y)) {
                turnLeftHeld_ = true;
                turnLeftPtrId_ = pointerId;
                rawInput_.leftSteerBtnHeld = true;
                return;
            }
            if (hudLayout_.steerRightBtn.contains(x, y)) {
                turnRightHeld_ = true;
                turnRightPtrId_ = pointerId;
                rawInput_.rightSteerBtnHeld = true;
                return;
            }
        } else if (steerMode == SteeringInputMode::TILT) {
            if (hudLayout_.tiltCalibBtn.contains(x, y)) {
                inputMapper_.calibrateTiltZero(latestTiltRollRad_);
                return;
            }
        }
    }

    // 5. Floating-Origin Virtual Analog Joystick (active in JOYSTICK mode or when Walking ON_FOOT)
    const bool useStick = entryExit_.isOnFoot() || (steerMode == SteeringInputMode::JOYSTICK);
    if (useStick && x >= hudLayout_.stickCaptureMinX && x <= hudLayout_.stickCaptureMaxX) {
        if (!touchStickActive_) {
            const float pad = hudLayout_.stickOuterRadius;
            const float minC = std::min(hudLayout_.stickCaptureMinX + pad * 0.65f, hudLayout_.stickCaptureMaxX);
            const float maxC = std::max(minC, hudLayout_.stickCaptureMaxX - pad * 0.25f);
            const float clampedX = std::clamp(x, minC, maxC);
            const float clampedY = std::clamp(
                y,
                hudLayout_.fleetSwitchBtn.y + hudLayout_.fleetSwitchBtn.h + hudLayout_.stickOuterRadius,
                hudLayout_.vpH - hudLayout_.safeBottom - hudLayout_.stickOuterRadius
            );
            touchStickActive_ = true;
            touchStickPointerId_ = pointerId;
            touchStickOriginX_ = clampedX;
            touchStickOriginY_ = clampedY;
            touchStickKnobX_ = clampedX;
            touchStickKnobY_ = clampedY;
            moveStrafe_ = 0.0;
            moveForward_ = 0.0;
            rawInput_.joystickX = 0.0;
            rawInput_.joystickY = 0.0;
        }
        return;
    }

    // 6. Viewport Camera Orbit & Pitch Drag
    if (!touchOrbitActive_) {
        touchOrbitActive_ = true;
        touchOrbitPointerId_ = pointerId;
        touchLastOrbitX_ = x;
        touchLastOrbitY_ = y;
        touchOrbitStartX_ = x;
        touchOrbitStartY_ = y;
        touchOrbitDragged_ = false;
    }
}

bool GwtsNativeEngine::handleSettingsPanelTouch(float x, float y) {
    if (!hudLayout_.settingsPanel.contains(x, y)) return false;

    if (hudLayout_.settingsCloseBtn.contains(x, y)) {
        showNativeSettings_ = false;
        confirmResetArmed_ = false;
        return true;
    }

    for (int t = 0; t < 4; ++t) {
        if (hudLayout_.settingsTabBtn[t].contains(x, y)) {
            settingsTab_ = t;
            confirmResetArmed_ = false;
            return true;
        }
    }

    if (settingsTab_ == 0) {
        if (hudLayout_.settingsSteerTiltBtn.contains(x, y)) {
            inputMapper_.setSteeringMode(SteeringInputMode::TILT);
            inputMapper_.calibrateTiltZero(latestTiltRollRad_);
            refreshHudLayout();
            return true;
        }
        if (hudLayout_.settingsSteerBtnsBtn.contains(x, y)) {
            inputMapper_.setSteeringMode(SteeringInputMode::BUTTONS);
            refreshHudLayout();
            return true;
        }
        if (hudLayout_.settingsSteerJoyBtn.contains(x, y)) {
            inputMapper_.setSteeringMode(SteeringInputMode::JOYSTICK);
            refreshHudLayout();
            return true;
        }
        if (hudLayout_.settingsPedalSwapBtn.contains(x, y)) {
            inputMapper_.settingsMutable().pedalSwapLeftRight = !inputMapper_.settings().pedalSwapLeftRight;
            refreshHudLayout();
            return true;
        }
        if (hudLayout_.settingsInvertYBtn.contains(x, y)) {
            inputMapper_.settingsMutable().invertYAxis = !inputMapper_.settings().invertYAxis;
            return true;
        }
        for (int k = 0; k < 4; ++k) {
            const double dir = hudLayout_.settingsPlusBtn[k].contains(x, y) ? 1.0 :
                               (hudLayout_.settingsMinusBtn[k].contains(x, y) ? -1.0 : 0.0);
            if (dir != 0.0) {
                ControlSettings& cs = inputMapper_.settingsMutable();
                if (k == 0) cs.steeringSensitivity += dir * 0.15;
                else if (k == 1) cs.steeringNonLinearity += dir * 0.15;
                else if (k == 2) cs.deadzone += dir * 0.02;
                else if (k == 3) cs.autoCenterSpeed += dir * 0.25;
                cs.clamp();
                return true;
            }
        }
        return true;
    }

    if (settingsTab_ == 1) {
        if (hudLayout_.settingsSteerTiltBtn.contains(x, y)) { targetFpsMode_ = 0; effectiveFpsMode_ = 0; return true; }
        if (hudLayout_.settingsSteerBtnsBtn.contains(x, y)) { targetFpsMode_ = 1; effectiveFpsMode_ = 1; return true; }
        if (hudLayout_.settingsSteerJoyBtn.contains(x, y))  { targetFpsMode_ = 2; effectiveFpsMode_ = 2; return true; }
        if (hudLayout_.settingsPedalSwapBtn.contains(x, y)) {
            sideMirrorRenderer_.setQualityMode((sideMirrorRenderer_.qualityMode() + 1) % 3);
            return true;
        }
        if (hudLayout_.settingsInvertYBtn.contains(x, y)) {
            showNativeProfiler_ = !showNativeProfiler_;
            showDevToolbarInHud_ = !showDevToolbarInHud_;
            return true;
        }
        for (int k = 0; k < 4; ++k) {
            const float step = hudLayout_.settingsPlusBtn[k].contains(x, y) ? 1.0f :
                               (hudLayout_.settingsMinusBtn[k].contains(x, y) ? -1.0f : 0.0f);
            if (step != 0.0f) {
                if (k == 0) {
                    cameraPassMode_ = ((cameraPassMode_ + (step > 0 ? 1 : 2)) % 3);
                } else if (k == 1) {
                    postColorParams_.exposureEv += step * 0.25f;
                } else if (k == 2) {
                    postColorParams_.contrast += step * 0.08f;
                } else if (k == 3) {
                    postColorParams_.saturation += step * 0.10f;
                }
                postColorParams_.clamp();
                return true;
            }
        }
        return true;
    }

    if (settingsTab_ == 2) {
        if (hudLayout_.settingsSteerTiltBtn.contains(x, y)) { headlightsOn_ = false; highBeamOn_ = false; return true; }
        if (hudLayout_.settingsSteerBtnsBtn.contains(x, y)) { headlightsOn_ = true;  highBeamOn_ = false; return true; }
        if (hudLayout_.settingsSteerJoyBtn.contains(x, y))  { headlightsOn_ = true;  highBeamOn_ = true;  return true; }
        if (hudLayout_.settingsPedalSwapBtn.contains(x, y)) {
            const int nxt = (static_cast<int>(wetnessFx_.wiperMode()) + 1) % 4;
            wetnessFx_.setWiperMode(static_cast<WiperMode>(nxt));
            return true;
        }
        if (hudLayout_.settingsInvertYBtn.contains(x, y)) {
            crosswindsEnabled_ = !crosswindsEnabled_;
            return true;
        }
        for (int k = 0; k < 4; ++k) {
            const float step = hudLayout_.settingsPlusBtn[k].contains(x, y) ? 1.0f :
                               (hudLayout_.settingsMinusBtn[k].contains(x, y) ? -1.0f : 0.0f);
            if (step != 0.0f) {
                if (k == 0) {
                    worldClock_.advanceHours(step > 0 ? 2.0 : -2.0);
                } else if (k == 1) {
                    const int nxtW = (static_cast<int>(weatherPreset_) + (step > 0 ? 1 : 5)) % 6;
                    weatherPreset_ = static_cast<WeatherPreset>(nxtW);
                } else if (k == 2) {
                    trafficDensitySetting_ = std::clamp(trafficDensitySetting_ + step * 0.15f, 0.50f, 1.50f);
                } else if (k == 3) {
                    lodBias_ = std::clamp(lodBias_ + step * 0.15f, 0.65f, 1.50f);
                }
                return true;
            }
        }
        return true;
    }

    // Tab 3: CLOUD (Google Sign-In/Out, Sync Save Now, Traffic Offenses Toggle, 2-Tap Reset Career)
    if (hudLayout_.settingsCloudSignInBtn.contains(x, y)) {
        confirmResetArmed_ = false;
        enqueueCareerAction(career_.googleSignedIn ? "SIGN_OUT" : "GOOGLE_SIGNIN");
        return true;
    }
    if (hudLayout_.settingsCloudSyncBtn.contains(x, y)) {
        confirmResetArmed_ = false;
        enqueueCareerSave();
        return true;
    }
    if (hudLayout_.settingsOffensesBtn.contains(x, y)) {
        confirmResetArmed_ = false;
        trafficLaw_.trafficOffensesEnabled = !trafficLaw_.trafficOffensesEnabled;
        return true;
    }
    if (hudLayout_.settingsResetBtn.contains(x, y)) {
        if (!confirmResetArmed_) {
            confirmResetArmed_ = true;
        } else {
            confirmResetArmed_ = false;
            showNativeSettings_ = false;
            career_.resetProgress();
            activeVehicleClass_ = FleetVehicleClass::SEMI_TRUCK;
            showroomPreviewClass_ = static_cast<FleetVehicleClass>(-1);
            refreshCareerJsonCache();
            enqueueCareerAction("RESET_CAREER");
        }
        return true;
    }
    return true;
}

void GwtsNativeEngine::handleTouchMove(int32_t pointerId, float x, float y) {
    if (touchStickActive_ && pointerId == touchStickPointerId_) {
        const float dx = x - touchStickOriginX_;
        const float dy = y - touchStickOriginY_;
        const float maxR = std::max(24.0f, hudLayout_.stickTravelRadius);
        const float dist = std::sqrt(dx * dx + dy * dy);
        if (dist > maxR && dist > 1e-4f) {
            touchStickKnobX_ = touchStickOriginX_ + (dx / dist) * maxR;
            touchStickKnobY_ = touchStickOriginY_ + (dy / dist) * maxR;
        } else {
            touchStickKnobX_ = x;
            touchStickKnobY_ = y;
        }
        moveStrafe_ = std::clamp(static_cast<double>((touchStickKnobX_ - touchStickOriginX_) / maxR), -1.0, 1.0);
        moveForward_ = std::clamp(static_cast<double>(-(touchStickKnobY_ - touchStickOriginY_) / maxR), -1.0, 1.0);
        rawInput_.joystickX = moveStrafe_;
        rawInput_.joystickY = moveForward_;
        playerHasInteracted_ = true;
    } else if (touchOrbitActive_ && pointerId == touchOrbitPointerId_) {
        if (!touchOrbitDragged_) {
            const float thresh = 4.0f * std::max(1.0f, hudLayout_.scale);
            if (std::hypot(x - touchOrbitStartX_, y - touchOrbitStartY_) <= thresh) {
                return;
            }
            touchOrbitDragged_ = true;
            touchLastOrbitX_ = x;
            touchLastOrbitY_ = y;
            return;
        }
        const float dx = x - touchLastOrbitX_;
        const float dy = y - touchLastOrbitY_;
        const float invScale = 2.75f / std::max(1.0f, hudLayout_.scale);
        const double lookSens = inputMapper_.settings().walkCamLookSensitivity;
        const double invYSign = inputMapper_.settings().invertYAxis ? -1.0 : 1.0;
        orbitYawRad_ += dx * 0.0045 * invScale * lookSens;
        orbitPitchRad_ = std::clamp(orbitPitchRad_ + dy * 0.0038 * invScale * lookSens * invYSign, 0.05, 1.32);
        touchLastOrbitX_ = x;
        touchLastOrbitY_ = y;
        playerHasInteracted_ = true;
        manualOrbitCooldownSec_ = 2.2;
    }
}

void GwtsNativeEngine::handleTouchUp(int32_t pointerId, float /*x*/, float /*y*/) {
    career_.hornHeld = false;
    if (interactBtnHeld_ && (pointerId == interactBtnPtrId_ || pointerId == -1)) {
        interactBtnHeld_ = false;
        interactBtnPtrId_ = -1;
    }
    if (accelPedalHeld_ && (pointerId == accelPedalPtrId_ || pointerId == -1)) {
        accelPedalHeld_ = false;
        accelPedalPtrId_ = -1;
        rawInput_.accelPedalHeld = false;
    }
    if (brakePedalHeld_ && (pointerId == brakePedalPtrId_ || pointerId == -1)) {
        brakePedalHeld_ = false;
        brakePedalPtrId_ = -1;
        rawInput_.brakePedalHeld = false;
    }
    if (turnLeftHeld_ && (pointerId == turnLeftPtrId_ || pointerId == -1)) {
        turnLeftHeld_ = false;
        turnLeftPtrId_ = -1;
        rawInput_.leftSteerBtnHeld = false;
    }
    if (turnRightHeld_ && (pointerId == turnRightPtrId_ || pointerId == -1)) {
        turnRightHeld_ = false;
        turnRightPtrId_ = -1;
        rawInput_.rightSteerBtnHeld = false;
    }
    if (touchStickActive_ && (pointerId == touchStickPointerId_ || pointerId == -1)) {
        touchStickActive_ = false;
        touchStickPointerId_ = -1;
        touchStickOriginX_ = hudLayout_.stickRestX;
        touchStickOriginY_ = hudLayout_.stickRestY;
        touchStickKnobX_ = touchStickOriginX_;
        touchStickKnobY_ = touchStickOriginY_;
        moveStrafe_ = 0.0;
        moveForward_ = 0.0;
        rawInput_.joystickX = 0.0;
        rawInput_.joystickY = 0.0;
    }
    if (touchOrbitActive_ && (pointerId == touchOrbitPointerId_ || pointerId == -1)) {
        touchOrbitActive_ = false;
        touchOrbitPointerId_ = -1;
    }
}

void GwtsNativeEngine::renderCockpitCabinOverlay() {
    const float vpW = hudLayout_.vpW;
    const float vpH = hudLayout_.vpH;
    const float s = hudLayout_.scale;
    auto dp = [s](float v) { return v * s; };

    if (activeVehicleClass_ == FleetVehicleClass::MOTORCYCLE) {
        // Rider Helmet Visor Rim + Handlebar Windscreen Frame
        slateBatcher_.addRect(0.0f, 0.0f, vpW, vpH * 0.07f, 0.03f, 0.04f, 0.06f, 0.72f);
        slateBatcher_.addRect(0.0f, vpH * 0.84f, vpW, vpH * 0.16f, 0.03f, 0.04f, 0.06f, 0.65f);
        slateBatcher_.addLine(vpW * 0.18f, vpH * 0.86f, vpW * 0.34f, vpH * 0.68f, dp(3.0f), 0.18f, 0.24f, 0.32f, 0.68f);
        slateBatcher_.addLine(vpW * 0.82f, vpH * 0.86f, vpW * 0.66f, vpH * 0.68f, dp(3.0f), 0.18f, 0.24f, 0.32f, 0.68f);
        slateBatcher_.addArc(vpW * 0.50f, vpH * 0.72f, vpW * 0.24f, dp(2.4f), -2.45f, -0.69f, 16, 0.30f, 0.42f, 0.56f, 0.55f);
        return;
    }

    const float rain = weatherEngine_.state().rainIntensity;
    if (rain > 0.05f) {
        slateBatcher_.addRect(0.0f, 0.0f, vpW, vpH * 0.76f, 0.08f, 0.14f, 0.22f, std::min(0.14f, rain * 0.12f));
    }

    // Cab Headliner Sun-Visor & Windshield A-Pillars
    const float browH = dp(18.0f);
    slateBatcher_.addRect(0.0f, 0.0f, vpW, browH, 0.04f, 0.05f, 0.07f, 0.86f);
    slateBatcher_.addRect(0.0f, browH, vpW, dp(2.0f), 0.14f, 0.22f, 0.32f, 0.72f);

    const float cowlY = vpH * 0.77f;
    const float pillarTopX_L = vpW * 0.08f;
    const float pillarBotX_L = vpW * 0.02f;
    const float pillarTopX_R = vpW * 0.92f;
    const float pillarBotX_R = vpW * 0.98f;
    slateBatcher_.addLine(pillarTopX_L, browH, pillarBotX_L, cowlY, dp(16.0f), 0.05f, 0.06f, 0.08f, 0.92f);
    slateBatcher_.addLine(pillarTopX_R, browH, pillarBotX_R, cowlY, dp(16.0f), 0.05f, 0.06f, 0.08f, 0.92f);
    slateBatcher_.addLine(pillarTopX_L + dp(8.0f), browH, pillarBotX_L + dp(8.0f), cowlY, dp(2.0f), 0.24f, 0.34f, 0.46f, 0.65f);
    slateBatcher_.addLine(pillarTopX_R - dp(8.0f), browH, pillarBotX_R - dp(8.0f), cowlY, dp(2.0f), 0.24f, 0.34f, 0.46f, 0.65f);

    if (activeVehicleClass_ == FleetVehicleClass::RAIL_TRAIN ||
        activeVehicleClass_ == FleetVehicleClass::AIRPLANE ||
        activeVehicleClass_ == FleetVehicleClass::FERRY_SHIP) {
        // Center windshield mullion for Locomotive / Aircraft / Ship Bridge
        slateBatcher_.addRect(vpW * 0.5f - dp(6.0f), browH, dp(12.0f), cowlY - browH, 0.05f, 0.06f, 0.09f, 0.88f);
    }

    // Dashboard Cowl Silhouette along bottom
    slateBatcher_.addGradientRect(0.0f, cowlY, vpW, vpH - cowlY, 0.05f, 0.06f, 0.08f, 0.88f, 0.02f, 0.03f, 0.05f, 0.94f, true);
    slateBatcher_.addRect(0.0f, cowlY, vpW, dp(2.5f), 0.20f, 0.44f, 0.68f, 0.55f);

    // Twin Animated Pantograph Windshield Wipers (driven by WetnessAndWiperSystem::wiperAngleRad)
    const float sweepRad = wetnessFx_.wiperAngleRad(); // 0.08 (rest) .. 1.63 rad
    const float bladeLen = std::min(vpW * 0.24f, vpH * 0.44f);
    const float armLen = bladeLen * 0.44f;
    const float pivotsX[2] = {vpW * 0.26f, vpW * 0.64f};
    const float pivotY = cowlY + dp(4.0f);
    const float dirX = std::cos(sweepRad);
    const float dirY = -std::sin(sweepRad);
    const float perpX = -dirY;
    const float perpY = dirX;

    for (int w = 0; w < 2; ++w) {
        const float px = pivotsX[w];
        const float elbowX = px + dirX * armLen;
        const float elbowY = pivotY + dirY * armLen;
        const float tipX = px + dirX * bladeLen;
        const float tipY = pivotY + dirY * bladeLen;
        // Pivot mount & wiper arm
        slateBatcher_.addCircle(px, pivotY, dp(5.5f), 0.14f, 0.17f, 0.22f, 0.96f, 0.0f);
        slateBatcher_.addLine(px, pivotY, elbowX, elbowY, dp(4.5f), 0.10f, 0.12f, 0.16f, 0.96f);
        // Rubber wiper blade bar
        slateBatcher_.addLine(elbowX - dirX * dp(12.0f) + perpX * dp(1.5f),
                              elbowY - dirY * dp(12.0f) + perpY * dp(1.5f),
                              tipX + perpX * dp(1.5f),
                              tipY + perpY * dp(1.5f),
                              dp(5.5f), 0.04f, 0.05f, 0.07f, 0.98f);
        slateBatcher_.addLine(elbowX - dirX * dp(10.0f), elbowY - dirY * dp(10.0f),
                              tipX, tipY, dp(1.6f), 0.36f, 0.46f, 0.58f, 0.78f);
    }
}

void GwtsNativeEngine::renderHudSpeedTachCluster() {
    const HudRect& gc = hudLayout_.gaugeClusterRect;
    if (gc.w < 40.0f || gc.h < 30.0f) return;

    const float s = hudLayout_.scale;
    auto dp = [s](float v) { return v * s; };
    const float microH = dp(6.8f);
    const float smallH = dp(8.4f);
    char buf[48];

    const bool engLive = engineIgnitionOn_ && !engineStarterCranking_;
    slateBatcher_.addEtsCard(gc.x, gc.y, gc.w, gc.h, dp(10.0f), false,
                             engLive ? 0.22f : 0.78f, engLive ? 0.72f : 0.32f, engLive ? 1.00f : 0.24f);

    const float r = std::min(gc.h * 0.44f, gc.w * 0.20f);
    const float cy = gc.y + gc.h * 0.52f;
    const float cxSpd = gc.x + r + dp(10.0f);
    const float cxRpm = gc.x + gc.w - r - dp(10.0f);

    // Gauge arc span: 240 deg clockwise (-210 deg = -3.6652 rad to +30 deg = +0.5236 rad)
    constexpr float kArcStart = -3.6651914f;
    constexpr float kArcEnd   =  0.5235988f;
    constexpr float kArcSpan  = kArcEnd - kArcStart;

    auto drawDialTicks = [&](float cx, float rad, float warnStartNorm) {
        slateBatcher_.addCircle(cx, cy, rad, 0.04f, 0.06f, 0.10f, 0.94f, 0.0f);
        slateBatcher_.addCircle(cx, cy, rad, 0.24f, 0.38f, 0.54f, 0.75f, rad - dp(1.5f));
        slateBatcher_.addArc(cx, cy, rad - dp(3.0f), dp(2.4f), kArcStart, kArcEnd, 20, 0.14f, 0.20f, 0.30f, 0.90f);
        if (warnStartNorm < 0.99f) {
            slateBatcher_.addArc(cx, cy, rad - dp(3.0f), dp(2.8f),
                                 kArcStart + kArcSpan * warnStartNorm, kArcEnd, 8,
                                 0.94f, 0.24f, 0.22f, 0.88f);
        }
        for (int t = 0; t <= 6; ++t) {
            const float frac = static_cast<float>(t) / 6.0f;
            const float a = kArcStart + frac * kArcSpan;
            const float inR = (t % 2 == 0) ? (rad - dp(7.0f)) : (rad - dp(5.2f));
            const float outR = rad - dp(1.8f);
            const bool redTick = (frac >= warnStartNorm);
            slateBatcher_.addLine(cx + std::cos(a) * inR, cy + std::sin(a) * inR,
                                  cx + std::cos(a) * outR, cy + std::sin(a) * outR,
                                  dp(1.3f), redTick ? 0.98f : 0.72f, redTick ? 0.34f : 0.84f, redTick ? 0.30f : 0.96f, 0.88f);
        }
    };

    // 1. Left Dial: Speedometer
    drawDialTicks(cxSpd, r, 0.86f);
    float spdVal = static_cast<float>(speedMps_ * 3.6);
    float spdMax = 120.0f;
    const char* spdUnit = "KMH";
    if (activeVehicleClass_ == FleetVehicleClass::AIRPLANE) {
        spdVal = static_cast<float>(planeCtrl_.pfd.airspeedKnots);
        spdMax = 260.0f;
        spdUnit = "KT";
    } else if (activeVehicleClass_ == FleetVehicleClass::FERRY_SHIP) {
        spdVal = static_cast<float>(speedMps_ * 1.94384);
        spdMax = 40.0f;
        spdUnit = "KT";
    } else if (activeVehicleClass_ == FleetVehicleClass::EXECUTIVE_SEDAN ||
               activeVehicleClass_ == FleetVehicleClass::MOTORCYCLE) {
        spdMax = 180.0f;
    }
    const float spdNorm = std::clamp(spdVal / std::max(1.0f, spdMax), 0.0f, 1.0f);
    const float spdAng = kArcStart + spdNorm * kArcSpan;
    if (spdNorm > 0.01f) {
        slateBatcher_.addArc(cxSpd, cy, r - dp(3.0f), dp(2.8f), kArcStart, spdAng, 16, 0.24f, 0.82f, 1.00f, 0.95f);
    }
    slateBatcher_.addLine(cxSpd, cy, cxSpd + std::cos(spdAng) * (r - dp(4.5f)), cy + std::sin(spdAng) * (r - dp(4.5f)),
                          dp(2.0f), 0.98f, 0.62f, 0.18f, 1.0f);
    slateBatcher_.addCircle(cxSpd, cy, dp(3.4f), 0.90f, 0.95f, 1.00f, 1.0f, 0.0f);
    std::snprintf(buf, sizeof(buf), "%.0f", spdVal);
    slateBatcher_.addText(cxSpd - r, cy + r * 0.18f, dp(9.5f), buf, 0.96f, 0.99f, 1.00f, 1.0f, true, r * 2.0f);
    slateBatcher_.addText(cxSpd - r, cy + r * 0.56f, microH * 0.78f, spdUnit, 0.52f, 0.78f, 0.96f, 0.92f, true, r * 2.0f);

    // 2. Right Dial: Tachometer
    drawDialTicks(cxRpm, r, 0.80f);
    const float maxRpm = (activeVehicleClass_ == FleetVehicleClass::RAIL_TRAIN ||
                          activeVehicleClass_ == FleetVehicleClass::FERRY_SHIP ||
                          activeVehicleClass_ == FleetVehicleClass::AIRPLANE)
        ? 2400.0f
        : static_cast<float>(std::max(1500.0, playerPowertrainProf_.redlineRpm));
    const float rpmVal = static_cast<float>(std::max(0.0, playerPowertrain_.engineRpm));
    const float rpmNorm = std::clamp(rpmVal / maxRpm, 0.0f, 1.0f);
    const float rpmAng = kArcStart + rpmNorm * kArcSpan;
    if (rpmNorm > 0.01f) {
        const bool redZone = rpmNorm >= 0.80f;
        slateBatcher_.addArc(cxRpm, cy, r - dp(3.0f), dp(2.8f), kArcStart, rpmAng, 16,
                             redZone ? 0.98f : 0.26f, redZone ? 0.30f : 0.88f, redZone ? 0.24f : 0.52f, 0.95f);
    }
    slateBatcher_.addLine(cxRpm, cy, cxRpm + std::cos(rpmAng) * (r - dp(4.5f)), cy + std::sin(rpmAng) * (r - dp(4.5f)),
                          dp(2.0f), 0.98f, 0.36f, 0.24f, 1.0f);
    slateBatcher_.addCircle(cxRpm, cy, dp(3.4f), 0.90f, 0.95f, 1.00f, 1.0f, 0.0f);
    if (!engineIgnitionOn_ && !engineStarterCranking_) {
        slateBatcher_.addText(cxRpm - r, cy + r * 0.20f, microH * 0.90f, "OFF", 0.96f, 0.38f, 0.32f, 1.0f, true, r * 2.0f);
    } else {
        if (maxRpm >= 5000.0f) {
            std::snprintf(buf, sizeof(buf), "%.1fK", rpmVal / 1000.0f);
        } else {
            std::snprintf(buf, sizeof(buf), "%.0f", rpmVal);
        }
        slateBatcher_.addText(cxRpm - r, cy + r * 0.18f, microH * 0.95f, buf, 0.96f, 0.99f, 1.00f, 1.0f, true, r * 2.0f);
    }
    slateBatcher_.addText(cxRpm - r, cy + r * 0.56f, microH * 0.78f, "RPM", 0.52f, 0.78f, 0.96f, 0.92f, true, r * 2.0f);

    // 3. Center Digital Gear, Fuel Bar & Ignition / Air Status
    const float midLeft = cxSpd + r + dp(4.0f);
    const float midRight = cxRpm - r - dp(4.0f);
    const float midW = std::max(dp(24.0f), midRight - midLeft);
    if (midW >= dp(32.0f)) {
        if (activeVehicleClass_ == FleetVehicleClass::RAIL_TRAIN) {
            std::snprintf(buf, sizeof(buf), "N%d", trainCtrl_.masterNotch);
        } else if (activeVehicleClass_ == FleetVehicleClass::FERRY_SHIP) {
            const int tg = static_cast<int>(ferryCtrl_.telegraph);
            std::snprintf(buf, sizeof(buf), "%s", tg == 2 ? "FA" : (tg == 1 ? "HA" : (tg == 0 ? "ST" : "AS")));
        } else if (activeVehicleClass_ == FleetVehicleClass::AIRPLANE) {
            std::snprintf(buf, sizeof(buf), "F%d", planeCtrl_.pfd.flapsDeg);
        } else if (playerPowertrain_.selector == GearSelector::REVERSE) {
            std::snprintf(buf, sizeof(buf), "R");
        } else if (playerPowertrain_.selector == GearSelector::NEUTRAL) {
            std::snprintf(buf, sizeof(buf), "N");
        } else {
            const char pfx = (playerPowertrain_.mode == TransmissionMode::MANUAL_12_SPLITTER) ? 'M' :
                             (playerPowertrain_.mode == TransmissionMode::SEQUENTIAL ? 'S' : 'D');
            std::snprintf(buf, sizeof(buf), "%c%d", pfx, std::max(1, playerPowertrain_.currentGear));
        }
        slateBatcher_.addRoundedRect(midLeft + dp(4.0f), gc.y + dp(8.0f), midW - dp(8.0f), dp(22.0f), dp(5.0f),
                                     0.10f, 0.16f, 0.24f, 0.95f);
        slateBatcher_.addText(midLeft, gc.y + dp(13.0f), smallH * 1.05f, buf, 0.36f, 0.92f, 1.00f, 1.0f, true, midW);

        // Fuel Bar
        const float fuel01 = std::clamp(truckCtrl_.needles.fuelLevel01, 0.0f, 1.0f);
        const float fBarW = midW - dp(10.0f);
        const float fBarX = midLeft + dp(5.0f);
        const float fBarY = gc.y + dp(38.0f);
        slateBatcher_.addRoundedRect(fBarX, fBarY, fBarW, dp(5.5f), dp(2.0f), 0.12f, 0.16f, 0.22f, 0.92f);
        slateBatcher_.addRoundedRect(fBarX, fBarY, fBarW * fuel01, dp(5.5f), dp(2.0f),
                                     fuel01 < 0.2f ? 0.98f : 0.94f, fuel01 < 0.2f ? 0.30f : 0.72f, 0.20f, 0.96f);
        std::snprintf(buf, sizeof(buf), "FL %.0f%%", fuel01 * 100.0f);
        slateBatcher_.addText(midLeft, gc.y + dp(47.0f), microH * 0.78f, buf, 0.76f, 0.86f, 0.96f, 0.92f, true, midW);

        // Ignition status footer
        const char* ignLbl = engineStarterCranking_ ? "CRANK" : (engineIgnitionOn_ ? "IGN ON" : "ENG OFF");
        slateBatcher_.addText(midLeft, gc.y + gc.h - dp(14.0f), microH * 0.80f, ignLbl,
                              engineStarterCranking_ ? 0.98f : (engineIgnitionOn_ ? 0.34f : 0.96f),
                              engineStarterCranking_ ? 0.74f : (engineIgnitionOn_ ? 0.94f : 0.32f),
                              engineStarterCranking_ ? 0.18f : (engineIgnitionOn_ ? 0.56f : 0.28f),
                              0.98f, true, midW);
    }
}

void GwtsNativeEngine::renderHudGpsMiniMap() {
    if (!worldPostInitApplied_) return;
    if (career_.screenMode != CareerScreenMode::IN_WORLD) return;
    if (showNativeFastTravel_ || showNativeEnvPanel_ || showNativeSettings_) return;

    const HudRect& mm = hudLayout_.gpsMiniMapRect;
    if (mm.w < 48.0f || mm.h < 36.0f) return;

    const float s = hudLayout_.scale;
    auto dp = [s](float v) { return v * s; };
    const float microH = dp(6.6f);
    char buf[64];

    slateBatcher_.addEtsCard(mm.x, mm.y, mm.w, mm.h, dp(9.0f), false, 0.18f, 0.74f, 1.00f);

    const float pad = dp(4.0f);
    const float mapX = mm.x + pad;
    const float mapY = mm.y + pad;
    const float mapW = mm.w - pad * 2.0f;
    const float mapH = mm.h - pad * 2.0f - dp(13.0f);
    const float mapMaxX = mapX + mapW;
    const float mapMaxY = mapY + mapH;

    slateBatcher_.addRoundedRect(mapX, mapY, mapW, mapH, dp(5.0f), 0.03f, 0.06f, 0.11f, 0.95f);

    const float mcx = mapX + mapW * 0.5f;
    const float playerPy = mapY + mapH * 0.68f;
    const float pxPerM = mapW / std::clamp(320.0f + static_cast<float>(speedMps_) * 5.0f, 320.0f, 680.0f);

    const double fwdX = std::cos(playerYawRad_);
    const double fwdZ = -std::sin(playerYawRad_);
    const double rgtX = -fwdZ;
    const double rgtZ = fwdX;

    auto projectPt = [&](double wx, double wz, float& ox, float& oy) {
        const double dx = wx - targetX_;
        const double dz = wz - targetZ_;
        const double locR = dx * rgtX + dz * rgtZ;
        const double locF = dx * fwdX + dz * fwdZ;
        ox = mcx + static_cast<float>(locR) * pxPerM;
        oy = playerPy - static_cast<float>(locF) * pxPerM;
    };

    // Liang-Barsky 2D segment clipper against inner minimap bounds
    auto drawClippedSeg = [&](float x0, float y0, float x1, float y1,
                              float thick, float r, float g, float b, float a) {
        float t0 = 0.0f, t1 = 1.0f;
        const float dx = x1 - x0;
        const float dy = y1 - y0;
        auto clipEdge = [&](float p, float q) -> bool {
            if (std::abs(p) < 1e-6f) return q >= 0.0f;
            const float t = q / p;
            if (p < 0.0f) {
                if (t > t1) return false;
                if (t > t0) t0 = t;
            } else {
                if (t < t0) return false;
                if (t < t1) t1 = t;
            }
            return true;
        };
        if (clipEdge(-dx, x0 - mapX) && clipEdge(dx, mapMaxX - x0) &&
            clipEdge(-dy, y0 - mapY) && clipEdge(dy, mapMaxY - y0)) {
            if (t1 >= t0) {
                slateBatcher_.addLine(x0 + t0 * dx, y0 + t0 * dy,
                                      x0 + t1 * dx, y0 + t1 * dy,
                                      thick, r, g, b, a);
            }
        }
    };

    // Nearby European Road Network
    world_.roadNetwork.querySegmentsInRadius(targetX_, targetZ_, 480.0, gpsSegScratch_);
    for (int32_t segIdx : gpsSegScratch_) {
        if (segIdx < 0 || segIdx >= static_cast<int32_t>(world_.roadNetwork.segments.size())) continue;
        const RoadPolySegment& seg = world_.roadNetwork.segments[segIdx];
        float sx0 = 0.0f, sy0 = 0.0f, sx1 = 0.0f, sy1 = 0.0f;
        projectPt(seg.x0, seg.z0, sx0, sy0);
        projectPt(seg.x1, seg.z1, sx1, sy1);
        float rr = 0.42f, rg = 0.52f, rb = 0.64f, thick = dp(1.5f);
        if (seg.tier == RoadTier::MOTORWAY) {
            rr = 0.88f; rg = 0.62f; rb = 0.22f; thick = dp(2.6f);
        } else if (seg.tier == RoadTier::ARTERIAL) {
            rr = 0.56f; rg = 0.70f; rb = 0.86f; thick = dp(2.0f);
        }
        drawClippedSeg(sx0, sy0, sx1, sy1, thick, rr, rg, rb, 0.90f);
    }

    // Active Rail tracks when driving Rail Train
    if (activeVehicleClass_ == FleetVehicleClass::RAIL_TRAIN) {
        for (const auto& rs : world_.railNetwork.segments) {
            if (std::abs(rs.x0 - targetX_) > 550.0 && std::abs(rs.x1 - targetX_) > 550.0) continue;
            if (std::abs(rs.z0 - targetZ_) > 550.0 && std::abs(rs.z1 - targetZ_) > 550.0) continue;
            float sx0 = 0.0f, sy0 = 0.0f, sx1 = 0.0f, sy1 = 0.0f;
            projectPt(rs.x0, rs.z0, sx0, sy0);
            projectPt(rs.x1, rs.z1, sx1, sy1);
            drawClippedSeg(sx0, sy0, sx1, sy1, dp(2.0f), 0.95f, 0.78f, 0.24f, 0.92f);
        }
    }

    // Active Navigation Destination & A* Road-Following Polyline Route
    double destX = 0.0, destZ = 0.0;
    if (career_.hasActiveJob) {
        destX = career_.activeJob.destX;
        destZ = career_.activeJob.destZ;
    } else if (!career_.insidePickupBay &&
               std::hypot(career_.activePickupBayX() - targetX_, career_.activePickupBayZ() - targetZ_) < 2500.0) {
        destX = career_.activePickupBayX();
        destZ = career_.activePickupBayZ();
    } else {
        const auto& cities = GwtsCareerSystem::europeCities();
        const int cIdx = std::clamp(career_.selectedMapCityIndex, 0, GwtsCareerSystem::kEuropeCityCount - 1);
        destX = cities[cIdx].worldX;
        destZ = cities[cIdx].worldZ;
    }

    const bool useDirectCorridor =
        (activeVehicleClass_ == FleetVehicleClass::FERRY_SHIP ||
         activeVehicleClass_ == FleetVehicleClass::AIRPLANE ||
         activeVehicleClass_ == FleetVehicleClass::RAIL_TRAIN);

    if (!useDirectCorridor) {
        const bool movedFar = std::hypot(targetX_ - cachedRouteStartX_, targetZ_ - cachedRouteStartZ_) > 30.0;
        const bool destChanged = std::hypot(destX - cachedRouteDestX_, destZ - cachedRouteDestZ_) > 15.0;
        if (!cachedRouteValid_ || movedFar || destChanged) {
            cachedRoutePts_.clear();
            cachedRouteDistM_ = 0.0;
            cachedRouteValid_ = world_.roadNetwork.computeRoutePath(
                targetX_, targetY_, targetZ_, destX, targetY_, destZ, cachedRoutePts_, cachedRouteDistM_);
            cachedRouteStartX_ = targetX_;
            cachedRouteStartZ_ = targetZ_;
            cachedRouteDestX_ = destX;
            cachedRouteDestZ_ = destZ;
        }
    } else {
        cachedRouteValid_ = false;
    }

    double cueTargetX = destX, cueTargetZ = destZ;
    if (cachedRouteValid_ && cachedRoutePts_.size() >= 2) {
        float prevX = 0.0f, prevY = 0.0f;
        projectPt(cachedRoutePts_[0][0], cachedRoutePts_[0][1], prevX, prevY);
        for (size_t wi = 1; wi < cachedRoutePts_.size(); ++wi) {
            float nx = 0.0f, ny = 0.0f;
            projectPt(cachedRoutePts_[wi][0], cachedRoutePts_[wi][1], nx, ny);
            drawClippedSeg(prevX, prevY, nx, ny, dp(2.5f), 0.24f, 0.92f, 1.00f, 0.95f);
            prevX = nx;
            prevY = ny;
        }
        // Choose lookahead turn cue waypoint 35..120m along route
        for (size_t wi = 1; wi < cachedRoutePts_.size(); ++wi) {
            const double d = std::hypot(cachedRoutePts_[wi][0] - targetX_, cachedRoutePts_[wi][1] - targetZ_);
            if (d >= 35.0 || wi + 1 == cachedRoutePts_.size()) {
                cueTargetX = cachedRoutePts_[wi][0];
                cueTargetZ = cachedRoutePts_[wi][1];
                break;
            }
        }
    } else {
        float dxPx = 0.0f, dyPx = 0.0f;
        projectPt(destX, destZ, dxPx, dyPx);
        drawClippedSeg(mcx, playerPy, dxPx, dyPx, dp(2.2f), 0.24f, 0.92f, 1.00f, 0.92f);
    }

    float dxPx = 0.0f, dyPx = 0.0f;
    projectPt(destX, destZ, dxPx, dyPx);
    if (dxPx >= mapX + dp(4.0f) && dxPx <= mapMaxX - dp(4.0f) &&
        dyPx >= mapY + dp(4.0f) && dyPx <= mapMaxY - dp(4.0f)) {
        slateBatcher_.addCircle(dxPx, dyPx, dp(4.2f), 0.26f, 0.94f, 0.56f, 1.0f, 0.0f);
    } else {
        const float clX = std::clamp(dxPx, mapX + dp(4.0f), mapMaxX - dp(4.0f));
        const float clY = std::clamp(dyPx, mapY + dp(4.0f), mapMaxY - dp(4.0f));
        slateBatcher_.addCircle(clX, clY, dp(3.4f), 0.24f, 0.90f, 1.00f, 0.96f, 0.0f);
    }

    // Player ETS2 Navigation Arrow Chevron
    slateBatcher_.addTri(mcx, playerPy - dp(5.6f),
                         mcx - dp(4.2f), playerPy + dp(4.0f),
                         mcx + dp(4.2f), playerPy + dp(4.0f),
                         0.98f, 0.99f, 1.00f, 1.0f);
    slateBatcher_.addCircle(mcx, playerPy + dp(1.5f), dp(1.8f), 0.22f, 0.76f, 1.00f, 1.0f, 0.0f);

    // Distance & Turn Cue Footer (using Road-Following Distance + Lookahead Turn Cue)
    const double distM = (cachedRouteValid_ && cachedRouteDistM_ > 1.0)
        ? cachedRouteDistM_
        : std::hypot(destX - targetX_, destZ - targetZ_);
    const double targetYaw = std::atan2(-(cueTargetZ - targetZ_), cueTargetX - targetX_);
    double relAng = std::fmod(targetYaw - playerYawRad_ + kPi, 2.0 * kPi);
    if (relAng < 0.0) relAng += 2.0 * kPi;
    relAng -= kPi;
    const double relDeg = relAng * (180.0 / kPi);
    const char* turnCue = (std::abs(relDeg) < 18.0) ? "STR" : (relDeg > 0.0 ? "LEFT" : "RIGHT");
    if (distM >= 1000.0) {
        std::snprintf(buf, sizeof(buf), "%.1f KM | %s", distM / 1000.0, turnCue);
    } else {
        std::snprintf(buf, sizeof(buf), "%.0f M | %s", distM, turnCue);
    }
    slateBatcher_.addText(mapX, mapMaxY + dp(2.0f), microH * 0.86f, buf, 0.72f, 0.90f, 1.00f, 0.98f, true, mapW);
}

void GwtsNativeEngine::renderNativeSlateHud() {
    slateBatcher_.begin(viewportWidth_, viewportHeight_);
    const float s = hudLayout_.scale;
    auto dp = [s](float v) { return v * s; };

    const float textH  = dp(11.0f);
    const float smallH = dp(9.0f);
    const float microH = dp(7.2f);
    char buf[96];

    const double todH = worldClock_.timeOfDayHours();
    const int hh = static_cast<int>(todH) % 24;
    const int mm = static_cast<int>((todH - std::floor(todH)) * 60.0) % 60;

    if (!worldPostInitApplied_) {
        const HudRect& b = hudLayout_.topLeftBadge;
        slateBatcher_.addEtsCard(b.x, b.y, b.w, b.h, dp(10.0f), false, 0.22f, 0.68f, 1.00f);
        slateBatcher_.addText(b.x + dp(12.0f), b.y + dp(9.0f), smallH, "GWTS EUROPE 64KM", 0.96f, 0.98f, 1.00f, 1.0f);
        slateBatcher_.addText(b.x + dp(12.0f), b.y + dp(24.0f), microH, "LOADING EU DEM...", 0.35f, 0.84f, 1.00f, 0.95f);
        const float barW = b.w - dp(24.0f);
        const float phase = 0.5f + 0.5f * std::sin(static_cast<float>(frameCounter_) * 0.16f);
        slateBatcher_.addRoundedRect(b.x + dp(12.0f), b.y + b.h - dp(10.0f), barW, dp(4.0f), dp(2.0f), 0.14f, 0.20f, 0.28f, 0.85f);
        slateBatcher_.addRoundedRect(b.x + dp(12.0f), b.y + b.h - dp(10.0f), barW * (0.28f + 0.68f * phase), dp(4.0f), dp(2.0f), 0.24f, 0.78f, 1.00f, 0.96f);

        const GLuint slateProg = shaderCache_.getIfCompiled(ShaderFeatures::NATIVE_SLATE_UI);
        if (slateProg) {
            if (locSlateViewport_ < 0) {
                locSlateViewport_ = glGetUniformLocation(slateProg, "uViewportSize");
                locSlateFontTex_  = glGetUniformLocation(slateProg, "uFontTex");
            }
            slateBatcher_.flush(slateProg, locSlateViewport_, locSlateFontTex_);
        }
        return;
    }

    if (career_.screenMode == CareerScreenMode::SPLASH_HOME ||
        career_.screenMode == CareerScreenMode::COMPANY_SETUP ||
        career_.screenMode == CareerScreenMode::SHOWROOM ||
        career_.screenMode == CareerScreenMode::HOME_HUB ||
        career_.screenMode == CareerScreenMode::EUROPE_MAP_MODAL) {
        career_.renderCareerOverlay(slateBatcher_, hudLayout_, careerHudRects_,
                                    engineLoop_.totalSimTimeSec, targetX_, targetZ_,
                                    static_cast<float>(playerYawRad_), activeVehicleClass_,
                                    headlightsOn_, highBeamOn_,
                                    engineIgnitionOn_, engineStarterCranking_,
                                    static_cast<int32_t>(wetnessFx_.wiperMode()));
        if (career_.screenMode == CareerScreenMode::HOME_HUB && showNativeSettings_) {
            renderSettingsModalOverlay();
        }
        const GLuint slateProg = shaderCache_.getIfCompiled(ShaderFeatures::NATIVE_SLATE_UI);
        if (slateProg) {
            if (locSlateViewport_ < 0) {
                locSlateViewport_ = glGetUniformLocation(slateProg, "uViewportSize");
                locSlateFontTex_  = glGetUniformLocation(slateProg, "uFontTex");
            }
            slateBatcher_.flush(slateProg, locSlateViewport_, locSlateFontTex_);
        }
        return;
    }

    // 0. Interior Cabin Pillars, Dashboard Hood & Animated Windshield Wipers (C3 CABIN)
    if (!entryExit_.isOnFoot() && drivingCamView_ == 2) {
        renderCockpitCabinOverlay();
    }

    // 1. Top-Left ETS2 1.58 Modular Route Advisor / Speed & Dashboard Widget
    {
        const HudRect& b = hudLayout_.topLeftBadge;
        slateBatcher_.addEtsCard(b.x, b.y, b.w, b.h, dp(10.0f), false, 0.22f, 0.68f, 1.00f);

        {
            RoadContextInfo rinfo{};
            world_.roadNetwork.findNearestRoadInfo(targetX_, targetZ_, rinfo, 85.0);
            const int kmhInt = static_cast<int>(std::round(speedMps_ * 3.6));
            const bool overLimit = rinfo.found && (kmhInt > rinfo.speedLimitKmh + 5);

            // European Circular Speed Limit Sign on left side of Route Advisor widget
            const float signCx = b.x + dp(21.0f);
            const float signCy = b.y + dp(19.5f);
            const float signR  = dp(13.5f);
            slateBatcher_.addCircle(signCx, signCy, signR, 0.86f, overLimit ? 0.30f : 0.14f, 0.14f, 0.98f, 0.0f);
            slateBatcher_.addCircle(signCx, signCy, signR - dp(2.8f), 0.96f, 0.97f, 0.99f, 1.0f, 0.0f);
            std::snprintf(buf, sizeof(buf), "%d", rinfo.speedLimitKmh);
            const float limH = (rinfo.speedLimitKmh >= 100) ? dp(7.6f) : dp(9.0f);
            slateBatcher_.addText(signCx - signR, signCy - limH * 0.5f, limH, buf, 0.06f, 0.08f, 0.11f, 1.0f, true, signR * 2.0f);

            // Active Route Code Pill underneath speed sign
            const char* rte = rinfo.found ? rinfo.routeShort : "OFF";
            slateBatcher_.addRoundedRect(b.x + dp(6.0f), b.y + b.h - dp(15.5f), dp(30.0f), dp(11.5f), dp(3.0f),
                                         rinfo.found ? 0.14f : 0.16f, rinfo.found ? 0.42f : 0.22f, rinfo.found ? 0.72f : 0.30f, 0.92f);
            slateBatcher_.addText(b.x + dp(6.0f), b.y + b.h - dp(13.3f), microH * 0.92f, rte, 0.96f, 0.98f, 1.00f, 1.0f, true, dp(30.0f));

            // Right Cluster: Speedometer, Gear Pill, Segmented RPM & Telltales
            const float rx = b.x + dp(41.0f);
            const float rw = std::max(dp(40.0f), b.w - dp(48.0f));
            if (entryExit_.isOnFoot()) {
                slateBatcher_.addText(rx, b.y + dp(8.0f), smallH, "WALKING", 0.95f, 0.98f, 1.00f, 1.0f);
                std::snprintf(buf, sizeof(buf), "%.1f m/s", speedMps_);
                slateBatcher_.addText(rx, b.y + dp(23.0f), smallH, buf, 0.42f, 0.88f, 0.98f, 0.98f);
            } else if (activeVehicleClass_ == FleetVehicleClass::AIRPLANE) {
                std::snprintf(buf, sizeof(buf), "%.0f KT", planeCtrl_.pfd.airspeedKnots);
                slateBatcher_.addText(rx, b.y + dp(7.0f), dp(13.0f), buf, 0.96f, 0.98f, 1.00f, 1.0f);
                std::snprintf(buf, sizeof(buf), "ALT %.0fm FLP%d", planeCtrl_.pfd.altitudeM, planeCtrl_.pfd.flapsDeg);
                slateBatcher_.addText(rx, b.y + dp(25.0f), microH, buf, 0.56f, 0.86f, 1.00f, 0.96f);
            } else if (activeVehicleClass_ == FleetVehicleClass::RAIL_TRAIN) {
                std::snprintf(buf, sizeof(buf), "%d KMH", kmhInt);
                slateBatcher_.addText(rx, b.y + dp(7.0f), dp(13.0f), buf, 0.96f, 0.98f, 1.00f, 1.0f);
                const char* rv = (trainCtrl_.reverser == TrainReverser::FORWARD) ? "F" :
                                 (trainCtrl_.reverser == TrainReverser::REVERSE ? "R" : "N");
                std::snprintf(buf, sizeof(buf), "%s N%d %s", rv, trainCtrl_.masterNotch,
                              trainCtrl_.etcsPenaltyActive ? "ETCS!" : "RAIL");
                slateBatcher_.addText(rx, b.y + dp(25.0f), microH, buf, trainCtrl_.etcsPenaltyActive ? 0.98f : 0.62f,
                                      trainCtrl_.etcsPenaltyActive ? 0.34f : 0.88f, trainCtrl_.etcsPenaltyActive ? 0.28f : 1.00f, 0.96f);
            } else if (activeVehicleClass_ == FleetVehicleClass::FERRY_SHIP) {
                std::snprintf(buf, sizeof(buf), "%.1f KT", speedMps_ * 1.94384);
                slateBatcher_.addText(rx, b.y + dp(7.0f), dp(13.0f), buf, 0.96f, 0.98f, 1.00f, 1.0f);
                std::snprintf(buf, sizeof(buf), "RUD %+.0f DEP %.0fm", ferryCtrl_.rudderAngleDeg, playerHydro_.waterDepthM);
                slateBatcher_.addText(rx, b.y + dp(25.0f), microH, buf, 0.56f, 0.86f, 1.00f, 0.96f);
            } else {
                // Big Digital Speed + KM/H
                std::snprintf(buf, sizeof(buf), "%3d", kmhInt);
                slateBatcher_.addText(rx, b.y + dp(6.0f), dp(14.5f), buf,
                                      overLimit ? 1.00f : 0.97f, overLimit ? 0.56f : 0.99f, overLimit ? 0.30f : 1.00f, 1.0f);
                slateBatcher_.addText(rx + dp(40.0f), b.y + dp(12.0f), microH * 0.90f, "KMH", 0.62f, 0.76f, 0.90f, 0.90f);

                // Gear Pill on top-right
                char gearCh[8];
                const bool revGear = (playerPowertrain_.selector == GearSelector::REVERSE);
                if (revGear) std::snprintf(gearCh, sizeof(gearCh), "R");
                else if (playerPowertrain_.selector == GearSelector::NEUTRAL) std::snprintf(gearCh, sizeof(gearCh), "N");
                else {
                    const char gPfx = (playerPowertrain_.mode == TransmissionMode::MANUAL_12_SPLITTER) ? 'M' :
                                      (playerPowertrain_.mode == TransmissionMode::SEQUENTIAL ? 'S' : 'A');
                    std::snprintf(gearCh, sizeof(gearCh), "%c%d", gPfx, std::max(1, playerPowertrain_.currentGear));
                }

                const float gpW = dp(32.0f), gpH = dp(15.5f);
                const float gpX = rx + rw - gpW;
                slateBatcher_.addRoundedRect(gpX, b.y + dp(5.5f), gpW, gpH, dp(4.0f),
                                             revGear ? 0.68f : 0.14f, revGear ? 0.28f : 0.24f, revGear ? 0.12f : 0.36f, 0.94f);
                slateBatcher_.addRoundedRectOutline(gpX, b.y + dp(5.5f), gpW, gpH, dp(4.0f), 1.0f,
                                                    0.38f, 0.68f, 0.95f, 0.70f);
                slateBatcher_.addText(gpX, b.y + dp(8.2f), smallH * 0.95f, gearCh, 0.98f, 0.98f, 1.00f, 1.0f, true, gpW);

                // 12-Segment ETS2 RPM Bar
                constexpr int kRpmSegs = 12;
                const float rpmNorm = std::clamp(static_cast<float>((playerPowertrain_.engineRpm - 550.0) / 1850.0), 0.0f, 1.0f);
                const float segGap = dp(1.8f);
                const float segW = (rw - segGap * (kRpmSegs - 1)) / static_cast<float>(kRpmSegs);
                const float barY = b.y + dp(25.0f);
                for (int sg = 0; sg < kRpmSegs; ++sg) {
                    const float frac = static_cast<float>(sg + 1) / static_cast<float>(kRpmSegs);
                    const bool lit = (rpmNorm >= frac - 0.06f);
                    float sr = 0.20f, sgC = 0.28f, sb = 0.38f;
                    if (lit) {
                        if (sg >= 9) { sr = 0.96f; sgC = 0.28f; sb = 0.24f; }
                        else if (sg >= 3 && sg <= 6) { sr = 0.22f; sgC = 0.88f; sb = 0.48f; }
                        else { sr = 0.32f; sgC = 0.78f; sb = 0.98f; }
                    }
                    slateBatcher_.addRect(rx + sg * (segW + segGap), barY, segW, dp(4.5f), sr, sgC, sb, lit ? 0.96f : 0.45f);
                }

                // Micro Telltale Strip: Air Bar + CC / P / RET / ABS LEDs
                std::snprintf(buf, sizeof(buf), "%.1fb", playerBrakes_.airPressureBar);
                slateBatcher_.addText(rx, b.y + dp(34.5f), microH * 0.92f, buf,
                                      playerBrakes_.airPressureBar < 5.2f ? 0.98f : 0.72f,
                                      playerBrakes_.airPressureBar < 5.2f ? 0.34f : 0.84f,
                                      playerBrakes_.airPressureBar < 5.2f ? 0.28f : 0.96f, 0.95f);

                auto drawLed = [&](float lx, const char* lbl, bool on, float lr, float lg, float lb) {
                    slateBatcher_.addRoundedRect(lx, b.y + dp(33.5f), dp(20.0f), dp(10.5f), dp(2.5f),
                                                 on ? lr * 0.38f : 0.10f, on ? lg * 0.38f : 0.14f, on ? lb * 0.38f : 0.20f, 0.92f);
                    slateBatcher_.addText(lx, b.y + dp(35.2f), microH * 0.82f, lbl,
                                          on ? lr : 0.42f, on ? lg : 0.50f, on ? lb : 0.60f, on ? 1.0f : 0.75f, true, dp(20.0f));
                };
                drawLed(rx + rw - dp(66.0f), "CC",  truckCtrl_.cruiseActive, 0.28f, 0.94f, 0.52f);
                drawLed(rx + rw - dp(44.0f), "RET", playerBrakes_.retarderStage > 0, 0.98f, 0.72f, 0.20f);
                drawLed(rx + rw - dp(22.0f), "(P)", playerBrakes_.parkingBrake, 0.98f, 0.30f, 0.26f);
            }
        }
    }

    // 2. Center Top: ETS2 1.58 Compass Tape Ribbon
    {
        const HudRect& c = hudLayout_.compassTape;
        slateBatcher_.addEtsCard(c.x, c.y, c.w, c.h, dp(10.0f), false, 0.30f, 0.80f, 1.00f);
        const double lookX = -std::cos(orbitYawRad_);
        const double lookZ = -std::sin(orbitYawRad_);
        const float deg = static_cast<float>(std::fmod(std::atan2(lookX, -lookZ) * (180.0 / kPi) + 360.0, 360.0));
        static const char* kDirs[8] = {"N", "NE", "E", "SE", "S", "SW", "W", "NW"};
        const int dirIdx = static_cast<int>(std::floor((deg + 22.5f) / 45.0f)) % 8;

        // Top compass ruler ticks + center cyan caret
        const float rulerY = c.y + dp(5.5f);
        const float tickStep = dp(12.0f);
        const float shiftPx = std::fmod(deg, 15.0f) / 15.0f * tickStep;
        const float cx = c.cx();
        for (int k = -3; k <= 3; ++k) {
            const float tx = cx + k * tickStep - shiftPx;
            if (tx > c.x + dp(10.0f) && tx < c.x + c.w - dp(10.0f)) {
                const float th = (k == 0) ? dp(5.0f) : dp(3.0f);
                slateBatcher_.addRect(tx - 0.8f, rulerY, 1.6f, th, 0.48f, 0.70f, 0.90f, 0.68f);
            }
        }
        slateBatcher_.addTri(cx - dp(3.5f), c.y + dp(2.0f), cx + dp(3.5f), c.y + dp(2.0f), cx, c.y + dp(6.5f),
                             0.35f, 0.86f, 1.00f, 1.0f);

        std::snprintf(buf, sizeof(buf), "%s %03.0f", kDirs[dirIdx], deg);
        slateBatcher_.addText(c.x - dp(3.0f), c.y + dp(13.5f), textH, buf, 0.94f, 0.98f, 1.00f, 1.0f, true, c.w);
        const size_t txtLen = std::strlen(buf);
        const float txtW = (txtLen > 0) ? (static_cast<float>(txtLen - 1) * textH * 0.84f + textH) : 0.0f;
        const float degCx = (c.x - dp(3.0f)) + (c.w + txtW) * 0.5f + dp(3.0f);
        const float degCy = c.y + dp(15.2f);
        slateBatcher_.addCircle(degCx, degCy, dp(2.4f), 0.35f, 0.86f, 1.00f, 1.0f, dp(1.2f));

        std::snprintf(buf, sizeof(buf), "%02d:%02d  %s", hh, mm, weatherShortName(weatherPreset_));
        slateBatcher_.addText(c.x, c.y + c.h - dp(12.0f), microH * 0.90f, buf, 0.60f, 0.78f, 0.94f, 0.90f, true, c.w);
    }

    auto drawBtnBase = [&](const HudRect& r, bool active, float ar, float ag, float ab) {
        slateBatcher_.addEtsCard(r.x, r.y, r.w, r.h, dp(10.0f), active, ar, ag, ab);
    };

    // 2b. Upper-Left Fleet / Climb-In / Door Strip with crisp silhouettes
    {
        const HudRect& rF = hudLayout_.fleetSwitchBtn;
        drawBtnBase(rF, false, 0.22f, 0.62f, 0.96f);
        // Compact vector truck/vehicle silhouette on left side
        const float vx = rF.x + dp(10.0f), vy = rF.cy();
        slateBatcher_.addRoundedRect(vx, vy - dp(7.0f), dp(14.0f), dp(10.5f), dp(1.8f), 0.72f, 0.86f, 0.98f, 0.92f);
        slateBatcher_.addRoundedRect(vx + dp(14.5f), vy - dp(5.5f), dp(7.0f), dp(9.0f), dp(1.8f), 0.35f, 0.82f, 1.00f, 0.95f);
        slateBatcher_.addCircle(vx + dp(4.5f),  vy + dp(5.2f), dp(2.8f), 0.14f, 0.18f, 0.24f, 1.0f, 0.0f);
        slateBatcher_.addCircle(vx + dp(18.0f), vy + dp(5.2f), dp(2.8f), 0.14f, 0.18f, 0.24f, 1.0f, 0.0f);
        slateBatcher_.addText(rF.x + dp(34.0f), rF.y + (rF.h - smallH) * 0.5f, smallH,
                              fleetClassShortName(activeVehicleClass_), 0.96f, 0.98f, 1.00f, 1.0f, true, rF.w - dp(38.0f));

        const HudRect& rE = hudLayout_.enterExitBtn;
        drawBtnBase(rE, entryExit_.isOnFoot(), 0.22f, 0.74f, 0.52f);
        const char* eTxt = entryExit_.isBusy() ? "..." : (entryExit_.isOnFoot() ? "ENTER" : "EXIT");
        slateBatcher_.addText(rE.x, rE.y + (rE.h - smallH * 0.90f) * 0.5f, smallH * 0.90f,
                              eTxt, 0.96f, 0.98f, 1.00f, 1.0f, true, rE.w);

        const HudRect& rD = hudLayout_.doorToggleBtn;
        const bool anyDoorOpen = doorAnimator_.isAnyCabDoorOpen(0.08) || doorAnimator_.isInteriorWalkable() || ferryCtrl_.rampLowered;
        drawBtnBase(rD, anyDoorOpen, 0.90f, 0.58f, 0.18f);
        const char* dTxt = (activeVehicleClass_ == FleetVehicleClass::MOTORCYCLE) ? "STAND" :
                           (activeVehicleClass_ == FleetVehicleClass::FERRY_SHIP ? "RAMP" : "DOOR");
        slateBatcher_.addText(rD.x, rD.y + (rD.h - smallH * 0.88f) * 0.5f, smallH * 0.88f,
                              dTxt, 0.96f, 0.98f, 1.00f, 1.0f, true, rD.w);
    }

    // 3. Top-Right Action Strip (ETS2 1.58 modular toolbar icons)
    // Pause / Play icon
    {
        const HudRect& r = hudLayout_.pauseBtn;
        drawBtnBase(r, engineLoop_.isPaused, 0.92f, 0.44f, 0.16f);
        const float cx = r.cx(), cy = r.cy();
        if (engineLoop_.isPaused) {
            slateBatcher_.addTri(cx - dp(5.5f), cy - dp(8.0f),
                                 cx + dp(8.5f), cy,
                                 cx - dp(5.5f), cy + dp(8.0f),
                                 0.96f, 0.98f, 1.00f, 1.0f);
        } else {
            slateBatcher_.addRoundedRect(cx - dp(6.5f), cy - dp(8.0f), dp(4.4f), dp(16.0f), dp(1.5f), 0.94f, 0.97f, 1.00f, 1.0f);
            slateBatcher_.addRoundedRect(cx + dp(2.1f), cy - dp(8.0f), dp(4.4f), dp(16.0f), dp(1.5f), 0.94f, 0.97f, 1.00f, 1.0f);
        }
    }

    // Target FPS Gauge icon (shown only when Dev Toolbar toggled on via Settings->GFX)
    if (showDevToolbarInHud_) {
        const HudRect& r = hudLayout_.fpsBtn;
        drawBtnBase(r, thermalThrottled_, 0.88f, 0.24f, 0.24f);
        const float cx = r.cx(), cy = r.cy() - dp(1.0f);
        slateBatcher_.addArc(cx, cy, dp(9.5f), dp(2.4f), -3.65f, 0.52f, 14, 0.78f, 0.90f, 1.00f, 0.92f);
        const float ang = (effectiveFpsMode_ == 0) ? -2.35f : ((effectiveFpsMode_ == 1) ? -1.57f : -0.78f);
        slateBatcher_.addLine(cx, cy, cx + std::cos(ang) * dp(7.6f), cy + std::sin(ang) * dp(7.6f),
                              dp(2.3f), 0.35f, 0.86f, 1.00f, 1.0f);
        slateBatcher_.addCircle(cx, cy, dp(2.1f), 0.96f, 0.98f, 1.00f, 1.0f, 0.0f);
        for (int p = 0; p < 3; ++p) {
            const bool lit = (p <= effectiveFpsMode_);
            slateBatcher_.addCircle(cx + (p - 1) * dp(5.5f), r.y + r.h - dp(7.5f), dp(1.8f),
                                    0.35f, lit ? 0.90f : 0.44f, lit ? 1.00f : 0.56f, lit ? 1.0f : 0.45f, 0.0f);
        }
    }

    // Camera View Switcher icon (6 driving views C1..C6, 3 on-person views P1..P3 — always visible!)
    {
        const HudRect& r = hudLayout_.camBtn;
        const int camIdx = entryExit_.isOnFoot() ? onFootCamView_ : drivingCamView_;
        drawBtnBase(r, camIdx != 0, 0.22f, 0.58f, 0.94f);
        const float cx = r.cx(), cy = r.cy() - dp(1.5f);
        slateBatcher_.addRoundedRect(cx - dp(5.5f), cy - dp(10.0f), dp(11.0f), dp(4.2f), dp(1.5f), 0.90f, 0.95f, 1.00f, 0.95f);
        slateBatcher_.addRoundedRect(cx - dp(11.0f), cy - dp(6.5f), dp(22.0f), dp(13.5f), dp(3.2f), 0.90f, 0.95f, 1.00f, 0.95f);
        slateBatcher_.addCircle(cx, cy + dp(0.4f), dp(4.8f), 0.08f, 0.14f, 0.22f, 1.0f, 0.0f);
        slateBatcher_.addCircle(cx, cy + dp(0.4f), dp(2.8f), 0.35f, 0.86f, 1.00f, 0.95f, dp(1.6f));
        std::snprintf(buf, sizeof(buf), "%c%d", entryExit_.isOnFoot() ? 'P' : 'C', camIdx + 1);
        slateBatcher_.addText(r.x, r.y + r.h - dp(10.5f), microH * 0.82f, buf, 0.82f, 0.94f, 1.00f, 0.98f, true, r.w);
    }

    // Settings 8-Tooth Symmetrical Cog icon
    {
        const HudRect& r = hudLayout_.settingsBtn;
        drawBtnBase(r, showNativeSettings_, 0.26f, 0.62f, 0.98f);
        const float cx = r.cx(), cy = r.cy();
        for (int t = 0; t < 8; ++t) {
            const float a = static_cast<float>(t) * (static_cast<float>(kPi) / 4.0f);
            slateBatcher_.addLine(cx + std::cos(a) * dp(6.2f), cy + std::sin(a) * dp(6.2f),
                                  cx + std::cos(a) * dp(10.8f), cy + std::sin(a) * dp(10.8f),
                                  dp(2.8f), 0.92f, 0.96f, 1.00f, 1.0f);
        }
        slateBatcher_.addCircle(cx, cy, dp(8.0f), 0.92f, 0.96f, 1.00f, 1.0f, dp(3.8f));
    }

    // Environment / Weather / Sky icon
    if (showDevToolbarInHud_) {
        const HudRect& r = hudLayout_.envBtn;
        drawBtnBase(r, showNativeEnvPanel_, 0.86f, 0.56f, 0.18f);
        const float cx = r.cx() - dp(3.0f), cy = r.cy() - dp(3.2f);
        slateBatcher_.addCircle(cx, cy, dp(5.6f), 0.98f, 0.82f, 0.28f, 1.0f, 0.0f);
        for (int i = 0; i < 6; ++i) {
            const float a = static_cast<float>(i) * (static_cast<float>(kPi) / 3.0f);
            slateBatcher_.addLine(cx + std::cos(a) * dp(7.0f), cy + std::sin(a) * dp(7.0f),
                                  cx + std::cos(a) * dp(9.4f), cy + std::sin(a) * dp(9.4f),
                                  dp(1.6f), 0.98f, 0.85f, 0.36f, 0.95f);
        }
        const float clx = r.cx() + dp(2.8f), cly = r.cy() + dp(4.2f);
        slateBatcher_.addCircle(clx - dp(4.0f), cly, dp(4.5f), 0.94f, 0.97f, 1.00f, 0.96f, 0.0f);
        slateBatcher_.addCircle(clx + dp(3.0f), cly + dp(0.6f), dp(3.9f), 0.94f, 0.97f, 1.00f, 0.96f, 0.0f);
        slateBatcher_.addRoundedRect(clx - dp(8.2f), cly, dp(15.4f), dp(4.8f), dp(2.2f), 0.94f, 0.97f, 1.00f, 0.96f);
    }

    // Profiler / Stats icon
    if (showDevToolbarInHud_) {
        const HudRect& r = hudLayout_.statsBtn;
        drawBtnBase(r, showNativeProfiler_, 0.22f, 0.72f, 0.52f);
        const float cx = r.cx(), base = r.cy() + dp(9.0f);
        slateBatcher_.addRoundedRect(cx - dp(10.0f), base - dp(7.5f),  dp(4.6f), dp(7.5f),  dp(1.2f), 0.45f, 0.84f, 1.00f, 1.0f);
        slateBatcher_.addRoundedRect(cx - dp(2.3f),  base - dp(13.5f), dp(4.6f), dp(13.5f), dp(1.2f), 0.94f, 0.97f, 1.00f, 1.0f);
        slateBatcher_.addRoundedRect(cx + dp(5.4f),  base - dp(18.0f), dp(4.6f), dp(18.0f), dp(1.2f), 0.32f, 0.92f, 0.56f, 1.0f);
        slateBatcher_.addRect(cx - dp(11.5f), base + dp(1.2f),  dp(23.0f), dp(1.8f), 0.74f, 0.84f, 0.94f, 0.72f);
    }

    // World Map / GPS Navigation Pin icon
    {
        const HudRect& r = hudLayout_.mapBtn;
        drawBtnBase(r, career_.screenMode == CareerScreenMode::EUROPE_MAP_MODAL, 0.34f, 0.52f, 0.92f);
        const float cx = r.cx(), cy = r.cy();
        slateBatcher_.addTri(cx - dp(7.0f), cy - dp(1.5f),
                             cx + dp(7.0f), cy - dp(1.5f),
                             cx,            cy + dp(10.5f),
                             0.94f, 0.97f, 1.00f, 1.0f);
        slateBatcher_.addCircle(cx, cy - dp(3.5f), dp(7.4f), 0.94f, 0.97f, 1.00f, 1.0f, 0.0f);
        slateBatcher_.addCircle(cx, cy - dp(3.5f), dp(2.9f), 0.14f, 0.26f, 0.46f, 1.0f, 0.0f);
    }

    // 3b. Aerodynamic ETS2 Wing Mirror Bezels when Mirror PiP overlays are active
    if (gpuWarmupStage_ >= 3 && worldPostInitApplied_ && sideMirrorRenderer_.isActive() &&
        !entryExit_.isOnFoot() && activeVehicleClass_ != FleetVehicleClass::MOTORCYCLE &&
        !showNativeProfiler_ && !showNativeFastTravel_ && !showNativeEnvPanel_ && !showNativeSettings_) {
        const float vpW = std::max(320.0f, static_cast<float>(viewportWidth_));
        const float vpH = std::max(240.0f, static_cast<float>(viewportHeight_));
        const float wPx = hudLayout_.scale * 44.0f;
        const float hPx = hudLayout_.scale * 58.0f;
        const float yNdc = -0.14f;
        const float hNdc = (hPx / vpH) * 2.0f;
        const float mTop = (1.0f - ((yNdc + hNdc) * 0.5f + 0.5f)) * vpH;
        const float mLeftX  = (-0.985f * 0.5f + 0.5f) * vpW;
        const float mRightX = (0.985f * 0.5f + 0.5f) * vpW - wPx;
        slateBatcher_.addRoundedRectOutline(mLeftX, mTop, wPx, hPx, dp(7.0f), dp(2.0f), 0.24f, 0.36f, 0.50f, 0.88f);
        slateBatcher_.addRoundedRectOutline(mRightX, mTop, wPx, hPx, dp(7.0f), dp(2.0f), 0.24f, 0.36f, 0.50f, 0.88f);
    }

    // 4. Subtle Center Reticle
    {
        const float rx = hudLayout_.vpW * 0.5f;
        const float ry = hudLayout_.vpH * 0.5f;
        slateBatcher_.addCircle(rx, ry, dp(4.2f), 1.0f, 1.0f, 1.0f, 0.38f, dp(3.0f));
    }

    // 5. Steering Input Mode UI (ETS2 3-Spoke Wheel for driving JOYSTICK vs ON_FOOT stick vs BUTTONS vs TILT)
    const SteeringInputMode steerMode = inputMapper_.settings().steeringInputMode;
    if (!entryExit_.isOnFoot() && steerMode == SteeringInputMode::JOYSTICK) {
        const float ox = touchStickOriginX_;
        const float oy = touchStickOriginY_;
        const float outerR = hudLayout_.stickOuterRadius;
        const float rimR = outerR * 0.86f;
        const float rimThick = dp(11.5f);
        const float wheelAng = static_cast<float>(mappedInput_.steerNormalized * 1.65);

        // Translucent dark steering housing & outer guide ring
        slateBatcher_.addCircle(ox, oy, outerR, 0.26f, 0.54f, 0.84f, 0.48f, outerR - dp(2.0f));
        slateBatcher_.addCircle(ox, oy, outerR - dp(2.0f), 0.04f, 0.06f, 0.10f, 0.36f, 0.0f);

        // 3 Sculpted ETS2 Truck Steering Wheel Spokes (Left, Right, Bottom rotated by wheelAng)
        const float spokeAngs[3] = {
            wheelAng + 3.14159265f,      // Left spoke
            wheelAng,                    // Right spoke
            wheelAng + 1.57079633f       // Bottom vertical spoke
        };
        for (int k = 0; k < 3; ++k) {
            const float ca = std::cos(spokeAngs[k]);
            const float sa = std::sin(spokeAngs[k]);
            slateBatcher_.addLine(ox + ca * dp(14.0f), oy + sa * dp(14.0f),
                                  ox + ca * (rimR - rimThick * 0.35f), oy + sa * (rimR - rimThick * 0.35f),
                                  dp(10.5f), 0.18f, 0.24f, 0.32f, 0.92f);
            slateBatcher_.addLine(ox + ca * dp(15.0f), oy + sa * dp(15.0f),
                                  ox + ca * (rimR - rimThick * 0.45f), oy + sa * (rimR - rimThick * 0.45f),
                                  dp(3.0f), 0.44f, 0.56f, 0.70f, 0.72f);
        }

        // Contoured outer steering rim + subtle inner highlight
        slateBatcher_.addArc(ox, oy, rimR, rimThick, 0.0f, 6.2831853f, 36, 0.11f, 0.14f, 0.19f, 0.94f);
        slateBatcher_.addArc(ox, oy, rimR, dp(2.2f), 0.0f, 6.2831853f, 36, 0.34f, 0.46f, 0.62f, 0.52f);

        // 12-o'clock top-dead-center amber centering stripe rotated with wheel
        const float topCenterAng = wheelAng - 1.57079633f;
        slateBatcher_.addArc(ox, oy, rimR, rimThick * 0.95f,
                             topCenterAng - 0.14f, topCenterAng + 0.14f, 4,
                             0.98f, 0.62f, 0.14f, 0.96f);

        // Center Horn Hub Badge
        slateBatcher_.addCircle(ox, oy, dp(19.0f), 0.14f, 0.19f, 0.26f, 0.96f, 0.0f);
        slateBatcher_.addCircle(ox, oy, dp(19.0f), 0.40f, 0.66f, 0.92f, 0.85f, dp(16.5f));
        slateBatcher_.addCircle(ox, oy, dp(6.0f), 0.24f, 0.68f, 0.98f, 0.92f, 0.0f);

        // Active finger thumb-knob feedback when dragging
        if (touchStickActive_) {
            slateBatcher_.addCircle(touchStickKnobX_, touchStickKnobY_, dp(18.0f), 0.25f, 0.72f, 1.00f, 0.55f, 0.0f);
            slateBatcher_.addCircle(touchStickKnobX_, touchStickKnobY_, dp(18.0f), 0.82f, 0.94f, 1.00f, 0.92f, dp(15.0f));
        }
    } else if (entryExit_.isOnFoot()) {
        const float ox = touchStickOriginX_;
        const float oy = touchStickOriginY_;
        const float outerR = hudLayout_.stickOuterRadius;
        const float knobR = hudLayout_.stickKnobRadius;
        slateBatcher_.addCircle(ox, oy, outerR, 0.24f, 0.52f, 0.85f, 0.62f, outerR - dp(3.0f));
        slateBatcher_.addCircle(ox, oy, outerR - dp(3.0f), 0.05f, 0.08f, 0.14f, 0.42f, 0.0f);

        const float tipR = outerR * 0.82f;
        const float baseR = outerR * 0.65f;
        const float halfW = dp(6.0f);
        slateBatcher_.addTri(ox, oy - tipR, ox - halfW, oy - baseR, ox + halfW, oy - baseR, 0.58f, 0.82f, 1.00f, 0.82f);
        slateBatcher_.addTri(ox, oy + tipR, ox - halfW, oy + baseR, ox + halfW, oy + baseR, 0.58f, 0.82f, 1.00f, 0.82f);
        slateBatcher_.addTri(ox - tipR, oy, ox - baseR, oy - halfW, ox - baseR, oy + halfW, 0.58f, 0.82f, 1.00f, 0.82f);
        slateBatcher_.addTri(ox + tipR, oy, ox + baseR, oy - halfW, ox + baseR, oy + halfW, 0.58f, 0.82f, 1.00f, 0.82f);

        slateBatcher_.addCircle(touchStickKnobX_, touchStickKnobY_, knobR, 0.20f, 0.56f, 0.94f, touchStickActive_ ? 0.95f : 0.82f, 0.0f);
        slateBatcher_.addCircle(touchStickKnobX_, touchStickKnobY_, knobR, 0.82f, 0.94f, 1.00f, 0.95f, knobR - dp(3.0f));
        slateBatcher_.addCircle(touchStickKnobX_, touchStickKnobY_, dp(6.0f), 0.92f, 0.97f, 1.00f, 0.90f, 0.0f);
    } else if (steerMode == SteeringInputMode::BUTTONS) {
        const HudRect& rL = hudLayout_.steerLeftBtn;
        drawBtnBase(rL, turnLeftHeld_, 0.24f, 0.62f, 0.96f);
        const float lx = rL.cx(), ly = rL.cy() - dp(3.0f);
        slateBatcher_.addArc(lx + dp(4.0f), ly + dp(5.0f), dp(14.0f), dp(4.0f), -2.55f, -0.65f, 10, 0.92f, 0.96f, 1.00f, 0.96f);
        slateBatcher_.addTri(lx - dp(12.0f), ly + dp(2.0f), lx - dp(2.5f), ly - dp(9.5f), lx + dp(1.0f), ly + dp(3.0f),
                             0.96f, 0.98f, 1.00f, 1.0f);
        slateBatcher_.addText(rL.x, rL.y + rL.h - dp(13.5f), microH * 0.95f, "LEFT", 0.78f, 0.90f, 1.00f, 0.95f, true, rL.w);

        const HudRect& rR = hudLayout_.steerRightBtn;
        drawBtnBase(rR, turnRightHeld_, 0.24f, 0.62f, 0.96f);
        const float rx = rR.cx(), ry = rR.cy() - dp(3.0f);
        slateBatcher_.addArc(rx - dp(4.0f), ry + dp(5.0f), dp(14.0f), dp(4.0f), -2.49f, -0.59f, 10, 0.92f, 0.96f, 1.00f, 0.96f);
        slateBatcher_.addTri(rx + dp(12.0f), ry + dp(2.0f), rx + dp(2.5f), ry - dp(9.5f), rx - dp(1.0f), ry + dp(3.0f),
                             0.96f, 0.98f, 1.00f, 1.0f);
        slateBatcher_.addText(rR.x, rR.y + rR.h - dp(13.5f), microH * 0.95f, "RIGHT", 0.78f, 0.90f, 1.00f, 0.95f, true, rR.w);
    } else if (steerMode == SteeringInputMode::TILT) {
        const HudRect& rT = hudLayout_.tiltCalibBtn;
        drawBtnBase(rT, std::abs(mappedInput_.steerNormalized) > 0.08, 0.22f, 0.58f, 0.92f);
        const float barX = rT.x + dp(14.0f);
        const float barW = rT.w - dp(28.0f);
        const float barY = rT.y + dp(13.0f);
        slateBatcher_.addRoundedRect(barX, barY, barW, dp(4.5f), dp(2.0f), 0.14f, 0.22f, 0.32f, 0.92f);
        slateBatcher_.addRect(barX + barW * 0.5f - 1.0f, barY - dp(3.0f), 2.0f, dp(10.5f), 0.62f, 0.78f, 0.94f, 0.80f);
        const float knobX = barX + barW * 0.5f + static_cast<float>(mappedInput_.steerNormalized) * (barW * 0.45f);
        slateBatcher_.addCircle(knobX, barY + dp(2.2f), dp(5.8f), 0.35f, 0.88f, 1.00f, 1.0f, 0.0f);
        slateBatcher_.addText(rT.x, rT.y + rT.h - dp(16.0f), microH, "TILT ZERO", 0.86f, 0.94f, 1.00f, 0.96f, true, rT.w);
    }

    // 6. Sculpted Automotive Pedals & ISO Cab Switch Deck
    if (!entryExit_.isOnFoot()) {
        // Accelerator Pedal (>= 56dp, organ-throttle metallic tread + emerald glow)
        {
            const HudRect& rA = hudLayout_.accelPedalBtn;
            slateBatcher_.addBevelPedal(rA.x, rA.y, rA.w, rA.h, dp(10.0f), accelPedalHeld_, true);
            const float shiftY = accelPedalHeld_ ? dp(2.0f) : 0.0f;
            const float treadX = rA.x + dp(14.0f);
            const float treadW = rA.w - dp(28.0f);
            for (int t = 0; t < 5; ++t) {
                slateBatcher_.addRoundedRect(treadX, rA.y + shiftY + dp(11.0f + t * 8.2f), treadW, dp(3.6f), dp(1.5f),
                                             accelPedalHeld_ ? 0.38f : 0.28f, accelPedalHeld_ ? 0.96f : 0.78f, 0.50f, 0.92f);
            }
            slateBatcher_.addText(rA.x, rA.y + rA.h - dp(14.5f), microH, "GAS", 0.88f, 0.99f, 0.92f, 1.0f, true, rA.w);
        }
        // Brake Pedal (suspended ribbed brake pad, never reverses!)
        {
            const HudRect& rB = hudLayout_.brakePedalBtn;
            slateBatcher_.addBevelPedal(rB.x, rB.y, rB.w, rB.h, dp(10.0f), brakePedalHeld_, false);
            const float shiftY = brakePedalHeld_ ? dp(2.0f) : 0.0f;
            const float treadX = rB.x + dp(12.0f);
            const float treadW = rB.w - dp(24.0f);
            for (int t = 0; t < 3; ++t) {
                slateBatcher_.addRoundedRect(treadX, rB.y + shiftY + dp(12.0f + t * 10.0f), treadW, dp(4.5f), dp(1.6f),
                                             0.98f, brakePedalHeld_ ? 0.42f : 0.30f, 0.30f, 0.94f);
            }
            slateBatcher_.addText(rB.x, rB.y + rB.h - dp(14.5f), microH, "BRK", 1.0f, 0.90f, 0.90f, 1.0f, true, rB.w);
        }
        // Gear D / N / R Selector
        {
            const HudRect& rG = hudLayout_.gearBtn;
            const bool isRev = (playerPowertrain_.selector == GearSelector::REVERSE) ||
                               (activeVehicleClass_ == FleetVehicleClass::RAIL_TRAIN && trainCtrl_.reverser == TrainReverser::REVERSE) ||
                               (activeVehicleClass_ == FleetVehicleClass::FERRY_SHIP && static_cast<int>(ferryCtrl_.telegraph) < 0);
            drawBtnBase(rG, isRev, 0.86f, 0.46f, 0.14f);
            const char* gStr = "D";
            if (activeVehicleClass_ == FleetVehicleClass::RAIL_TRAIN) {
                gStr = (trainCtrl_.reverser == TrainReverser::FORWARD) ? "FWD" :
                       (trainCtrl_.reverser == TrainReverser::REVERSE ? "REV" : "N");
            } else if (activeVehicleClass_ == FleetVehicleClass::FERRY_SHIP) {
                gStr = (static_cast<int>(ferryCtrl_.telegraph) > 0) ? "AHD" :
                       (static_cast<int>(ferryCtrl_.telegraph) < 0 ? "AST" : "STP");
            } else if (activeVehicleClass_ == FleetVehicleClass::AIRPLANE) {
                gStr = planeCtrl_.flightState.weightOnWheels
                    ? (planeCtrl_.controlInput.reverseThrust ? "REV" : "TO")
                    : (planeCtrl_.flightState.gearDown ? "GDN" : "GUP");
            } else {
                gStr = (playerPowertrain_.selector == GearSelector::REVERSE) ? "R" :
                       (playerPowertrain_.selector == GearSelector::NEUTRAL ? "N" : "D");
            }
            slateBatcher_.addText(rG.x, rG.y + (rG.h - dp(13.0f)) * 0.5f, dp(13.0f), gStr, 0.98f, 0.98f, 1.00f, 1.0f, true, rG.w);
        }
        // Parking Brake ISO ( P ) Switch
        {
            const HudRect& rP = hudLayout_.parkingBrakeBtn;
            const bool parkOn = (activeVehicleClass_ == FleetVehicleClass::AIRPLANE)
                ? planeCtrl_.parkingBrake
                : (playerBrakes_.parkingBrake || playerBrakes_.lowAirEmergencyLock);
            drawBtnBase(rP, parkOn, 0.86f, 0.22f, 0.20f);
            const float px = rP.cx(), py = rP.cy();
            slateBatcher_.addCircle(px, py, dp(10.0f), 0.96f, 0.98f, 1.00f, 0.96f, dp(7.8f));
            slateBatcher_.addArc(px, py, dp(13.5f), dp(2.2f), -0.75f, 0.75f, 6, 0.96f, 0.98f, 1.00f, 0.90f);
            slateBatcher_.addArc(px, py, dp(13.5f), dp(2.2f), 2.39f, 3.89f, 6, 0.96f, 0.98f, 1.00f, 0.90f);
            slateBatcher_.addText(rP.x, rP.y + (rP.h - smallH) * 0.5f, smallH, "P", 0.98f, 0.98f, 1.00f, 1.0f, true, rP.w);
        }
        // Retarder / Gear / Turnout
        {
            const HudRect& rRet = hudLayout_.retarderBtn;
            if (activeVehicleClass_ == FleetVehicleClass::AIRPLANE) {
                drawBtnBase(rRet, planeCtrl_.flightState.gearDown, 0.22f, 0.56f, 0.88f);
                slateBatcher_.addText(rRet.x, rRet.y + (rRet.h - smallH * 0.88f) * 0.5f, smallH * 0.88f,
                                      planeCtrl_.flightState.gearDown ? "GR DN" : "GR UP", 0.96f, 0.98f, 1.0f, 1.0f, true, rRet.w);
            } else if (activeVehicleClass_ == FleetVehicleClass::RAIL_TRAIN) {
                drawBtnBase(rRet, trainCtrl_.turnoutBranchSelected, 0.28f, 0.56f, 0.84f);
                slateBatcher_.addText(rRet.x, rRet.y + (rRet.h - smallH * 0.88f) * 0.5f, smallH * 0.88f, "SW", 0.96f, 0.98f, 1.0f, 1.0f, true, rRet.w);
            } else {
                drawBtnBase(rRet, playerBrakes_.retarderStage > 0, 0.88f, 0.54f, 0.14f);
                slateBatcher_.addText(rRet.x, rRet.y + dp(9.0f), smallH * 0.88f, "RET", 0.96f, 0.98f, 1.00f, 1.0f, true, rRet.w);
                for (int st = 0; st < 3; ++st) {
                    const bool lit = (st < playerBrakes_.retarderStage);
                    slateBatcher_.addCircle(rRet.cx() + (st - 1) * dp(6.0f), rRet.y + rRet.h - dp(10.5f), dp(2.4f),
                                            lit ? 0.98f : 0.42f, lit ? 0.74f : 0.52f, lit ? 0.18f : 0.62f, lit ? 1.0f : 0.45f, 0.0f);
                }
            }
        }
        // Class-specific Aux Button
        {
            const HudRect& rAux = hudLayout_.auxContextBtn1;
            const char* auxTxt = "AUX";
            bool auxActive = false;
            switch (activeVehicleClass_) {
                case FleetVehicleClass::SEMI_TRUCK:
                    auxTxt = "CC"; auxActive = truckCtrl_.cruiseActive; break;
                case FleetVehicleClass::DELIVERY_VAN:
                case FleetVehicleClass::MINIVAN:
                    auxTxt = "REAR"; auxActive = doorAnimator_.isDoorOpen("door_rear", 0.1); break;
                case FleetVehicleClass::EXECUTIVE_SEDAN:
                    auxTxt = (carCtrl_.driveMode == CarDriveMode::ECO) ? "ECO" :
                             (carCtrl_.driveMode == CarDriveMode::SPORT ? "SPT" : "NRM");
                    auxActive = (carCtrl_.driveMode == CarDriveMode::SPORT);
                    break;
                case FleetVehicleClass::CITY_BUS:
                    auxTxt = "KNEEL"; auxActive = busCtrl_.kneelEngaged; break;
                case FleetVehicleClass::MOTORCYCLE:
                    auxTxt = "WIPE"; auxActive = motoCtrl_.visorDroplets01 > 0.15f; break;
                case FleetVehicleClass::RAIL_TRAIN:
                    auxTxt = "PANTO"; auxActive = trainCtrl_.pantographRaised; break;
                case FleetVehicleClass::FERRY_SHIP:
                    auxTxt = "ANCHR"; auxActive = ferryCtrl_.anchorDropped; break;
                case FleetVehicleClass::AIRPLANE:
                    auxTxt = "FLAPS"; auxActive = planeCtrl_.flapDetentIdx > 0; break;
                default: break;
            }
            drawBtnBase(rAux, auxActive, 0.22f, 0.78f, 0.52f);
            slateBatcher_.addText(rAux.x, rAux.y + (rAux.h - smallH * 0.88f) * 0.5f, smallH * 0.88f,
                                  auxTxt, 0.96f, 0.98f, 1.00f, 1.0f, true, rAux.w);
        }

        // Twin Speedometer & Tachometer Gauge Cluster + Transmission / Gear +/- Deck
        renderHudSpeedTachCluster();
        {
            const HudRect& rTm = hudLayout_.transModeBtn;
            const HudRect& rGd = hudLayout_.gearDownBtn;
            const HudRect& rGu = hudLayout_.gearUpBtn;
            if (activeVehicleClass_ == FleetVehicleClass::RAIL_TRAIN) {
                drawBtnBase(rTm, false, 0.24f, 0.62f, 0.96f);
                slateBatcher_.addText(rTm.x, rTm.y + (rTm.h - microH) * 0.5f, microH, "NTC", 0.94f, 0.98f, 1.0f, 1.0f, true, rTm.w);
                drawBtnBase(rGd, false, 0.24f, 0.62f, 0.96f);
                slateBatcher_.addText(rGd.x, rGd.y + (rGd.h - smallH) * 0.5f, smallH, "-", 0.96f, 0.98f, 1.0f, 1.0f, true, rGd.w);
                drawBtnBase(rGu, false, 0.24f, 0.62f, 0.96f);
                slateBatcher_.addText(rGu.x, rGu.y + (rGu.h - smallH) * 0.5f, smallH, "+", 0.96f, 0.98f, 1.0f, 1.0f, true, rGu.w);
            } else if (activeVehicleClass_ == FleetVehicleClass::FERRY_SHIP) {
                drawBtnBase(rTm, false, 0.24f, 0.62f, 0.96f);
                slateBatcher_.addText(rTm.x, rTm.y + (rTm.h - microH) * 0.5f, microH, "TLG", 0.94f, 0.98f, 1.0f, 1.0f, true, rTm.w);
                drawBtnBase(rGd, false, 0.24f, 0.62f, 0.96f);
                slateBatcher_.addText(rGd.x, rGd.y + (rGd.h - smallH) * 0.5f, smallH, "-", 0.96f, 0.98f, 1.0f, 1.0f, true, rGd.w);
                drawBtnBase(rGu, false, 0.24f, 0.62f, 0.96f);
                slateBatcher_.addText(rGu.x, rGu.y + (rGu.h - smallH) * 0.5f, smallH, "+", 0.96f, 0.98f, 1.0f, 1.0f, true, rGu.w);
            } else if (activeVehicleClass_ == FleetVehicleClass::AIRPLANE) {
                drawBtnBase(rTm, planeCtrl_.flapDetentIdx > 0, 0.24f, 0.62f, 0.96f);
                slateBatcher_.addText(rTm.x, rTm.y + (rTm.h - microH) * 0.5f, microH, "FLP", 0.94f, 0.98f, 1.0f, 1.0f, true, rTm.w);
                drawBtnBase(rGd, planeCtrl_.controlInput.reverseThrust, 0.88f, 0.44f, 0.18f);
                slateBatcher_.addText(rGd.x, rGd.y + (rGd.h - microH) * 0.5f, microH, "REV", 0.96f, 0.98f, 1.0f, 1.0f, true, rGd.w);
                drawBtnBase(rGu, false, 0.24f, 0.62f, 0.96f);
                slateBatcher_.addText(rGu.x, rGu.y + (rGu.h - microH) * 0.5f, microH, "FLP+", 0.96f, 0.98f, 1.0f, 1.0f, true, rGu.w);
            } else {
                const bool manualLike = (playerPowertrain_.mode == TransmissionMode::SEQUENTIAL ||
                                         playerPowertrain_.mode == TransmissionMode::MANUAL_12_SPLITTER);
                drawBtnBase(rTm, manualLike, 0.22f, 0.72f, 0.96f);
                slateBatcher_.addText(rTm.x, rTm.y + (rTm.h - microH * 0.90f) * 0.5f, microH * 0.90f,
                                      PowertrainSystem::modeShortLabel(playerPowertrain_.mode),
                                      0.96f, 0.98f, 1.00f, 1.0f, true, rTm.w);
                drawBtnBase(rGd, manualLike, 0.22f, 0.72f, 0.96f);
                slateBatcher_.addText(rGd.x, rGd.y + (rGd.h - smallH) * 0.5f, smallH, "-", 0.96f, 0.98f, 1.00f, 1.0f, true, rGd.w);
                drawBtnBase(rGu, manualLike, 0.22f, 0.72f, 0.96f);
                slateBatcher_.addText(rGu.x, rGu.y + (rGu.h - smallH) * 0.5f, smallH, "+", 0.96f, 0.98f, 1.00f, 1.0f, true, rGu.w);
            }
        }
    } else {
        // Phase 07 On-Foot Primary Thumb Controls (SPRINT, INTERACT, Contextual Ray Prompt, Fueling & Clipboard)
        {
            const HudRect& rSp = hudLayout_.sprintBtn;
            drawBtnBase(rSp, sprintToggled_, 0.22f, 0.78f, 0.52f);
            slateBatcher_.addText(rSp.x, rSp.y + (rSp.h - smallH) * 0.5f, smallH,
                                  sprintToggled_ ? "RUN*" : "SPRINT", 0.96f, 0.99f, 1.0f, 1.0f, true, rSp.w);

            const HudRect& rIn = hudLayout_.interactBtn;
            const bool isPumping = (walkaround_.fuel.stage == FuelHoseStage::PLUGGED_IN ||
                                    walkaround_.fuel.stage == FuelHoseStage::PUMPING);
            const char* useLabel = isPumping ? "PUMP" :
                                   (walkaround_.fuel.stage == FuelHoseStage::HOLDING_NOZZLE ? "PLUG" : "USE");
            drawBtnBase(rIn, interactBtnHeld_ || currentInteractTarget_.hasTarget, 0.24f, 0.66f, 0.96f);
            slateBatcher_.addText(rIn.x, rIn.y + (rIn.h - smallH) * 0.5f, smallH, useLabel, 0.96f, 0.99f, 1.0f, 1.0f, true, rIn.w);
        }

        if (currentInteractTarget_.hasTarget) {
            const float pW = std::min(dp(236.0f), hudLayout_.vpW * 0.54f);
            const float pH = dp(32.0f);
            const float pX = (hudLayout_.vpW - pW) * 0.5f;
            const float pY = hudLayout_.vpH - hudLayout_.safeBottom - dp(86.0f);
            slateBatcher_.addEtsCard(pX, pY, pW, pH, dp(8.0f), true, 0.28f, 0.78f, 0.98f);
            slateBatcher_.addText(pX, pY + (pH - smallH) * 0.5f, smallH,
                                  currentInteractTarget_.activePrompt, 0.98f, 0.99f, 1.0f, 1.0f, true, pW);
        }

        if (walkaround_.fuel.stage != FuelHoseStage::IDLE) {
            const float fW = std::min(dp(260.0f), hudLayout_.vpW * 0.60f);
            const float fH = dp(30.0f);
            const float fX = (hudLayout_.vpW - fW) * 0.5f;
            const float fY = hudLayout_.compassTape.y + hudLayout_.compassTape.h + dp(8.0f);
            const bool isFine = (walkaround_.fuel.stage == FuelHoseStage::BREAKAWAY_FINE);
            slateBatcher_.addEtsCard(fX, fY, fW, fH, dp(8.0f), true,
                                     isFine ? 0.94f : 0.22f, isFine ? 0.24f : 0.78f, isFine ? 0.18f : 0.46f);
            if (isFine) {
                std::snprintf(buf, sizeof(buf), "HOSE BREAKAWAY! -EUR %d FINE", walkaround_.fuel.breakawayFineEur);
            } else {
                std::snprintf(buf, sizeof(buf), "DIESEL +%.1fL | EUR %d | %.0f%%",
                              walkaround_.fuel.sessionLitersAdded, walkaround_.fuel.sessionCostEur,
                              playerFuelLevel01_ * 100.0);
            }
            slateBatcher_.addText(fX, fY + (fH - microH) * 0.5f, microH, buf, 0.98f, 0.99f, 1.0f, 1.0f, true, fW);
        }

        if (walkaround_.inspection.open) {
            const float cw = dp(240.0f);
            const float ch = dp(138.0f);
            const float cx = (hudLayout_.vpW - cw) * 0.5f;
            const float cy = (hudLayout_.vpH - ch) * 0.44f;
            slateBatcher_.addEtsCard(cx, cy, cw, ch, dp(12.0f), true, 0.92f, 0.66f, 0.20f);
            slateBatcher_.addText(cx + dp(12.0f), cy + dp(12.0f), smallH, "PRE-TRIP WALKAROUND REPORT", 0.98f, 0.84f, 0.36f, 1.0f);
            std::snprintf(buf, sizeof(buf), "TIRE PRESS: %.1f BAR | TREAD: %.1f MM",
                          walkaround_.inspection.tirePressureBar, walkaround_.inspection.treadDepthMm);
            slateBatcher_.addText(cx + dp(12.0f), cy + dp(38.0f), microH, buf, 0.90f, 0.95f, 1.0f, 1.0f);
            std::snprintf(buf, sizeof(buf), "AIR BRAKE SYS: %.1f BAR | %s",
                          walkaround_.inspection.airSystemBar,
                          walkaround_.inspection.engineFluidOk ? "FLUIDS OK" : "SERVICE REQ");
            slateBatcher_.addText(cx + dp(12.0f), cy + dp(60.0f), microH, buf, 0.72f, 0.94f, 0.72f, 1.0f);
            std::snprintf(buf, sizeof(buf), "POINTS CHECKED: %d | PALLETS: %d",
                          walkaround_.inspection.inspectedPoints, walkaround_.cargo.loadedPalletsCount);
            slateBatcher_.addText(cx + dp(12.0f), cy + dp(82.0f), microH, buf, 0.80f, 0.90f, 1.0f, 1.0f);
            slateBatcher_.addText(cx, cy + ch - dp(22.0f), microH, "TAP CLIPBOARD TO CLOSE", 0.96f, 0.78f, 0.32f, 0.95f, true, cw);
        }
    }

    // Phase 08 Radar Camera Strobe Flash + Non-blocking Traffic Law / ATC / Ferry ETA Banners
    if (phase08Initialized_) {
        if (trafficLaw_.activeFlashTimerSec > 0.0f) {
            const float flashA = std::clamp(trafficLaw_.activeFlashTimerSec * 2.8f, 0.0f, 0.72f);
            slateBatcher_.addRect(0.0f, 0.0f, hudLayout_.vpW, hudLayout_.vpH, 1.0f, 0.99f, 0.96f, flashA);
        }

        float bannerY = hudLayout_.compassTape.y + hudLayout_.compassTape.h + dp(8.0f);
        auto pushTopBanner = [&](const char* msg, float ar, float ag, float ab) {
            const float bW = std::min(dp(276.0f), hudLayout_.vpW * 0.64f);
            const float bH = dp(26.0f);
            const float bX = (hudLayout_.vpW - bW) * 0.5f;
            slateBatcher_.addEtsCard(bX, bannerY, bW, bH, dp(7.0f), true, ar, ag, ab);
            slateBatcher_.addText(bX, bannerY + (bH - microH) * 0.5f, microH, msg, 0.98f, 0.99f, 1.0f, 1.0f, true, bW);
            bannerY += bH + dp(5.0f);
        };
        if (trafficLaw_.bannerTimerSec > 0.0f && trafficLaw_.activeBannerText[0] != '\0') {
            pushTopBanner(trafficLaw_.activeBannerText, 0.94f, 0.24f, 0.20f);
        }
        if (airTraffic_.atcProximityWarning && airTraffic_.atcWarningText[0] != '\0') {
            pushTopBanner(airTraffic_.atcWarningText, 0.96f, 0.62f, 0.16f);
        }
        if (targetX_ < -5500.0 && targetX_ > -6450.0 && std::abs(targetZ_) < 600.0) {
            if (maritimeScheduler_.isAnyFerryRampLowered()) {
                pushTopBanner("RORO FERRY DOCKED - STERN RAMP DOWN", 0.22f, 0.82f, 0.48f);
            } else {
                const int etaSec = std::max(1, static_cast<int>(std::ceil(maritimeScheduler_.nextFerryEtaSec())));
                std::snprintf(buf, sizeof(buf), "NEXT RORO FERRY ETA: %ds", etaSec);
                pushTopBanner(buf, 0.24f, 0.68f, 0.96f);
            }
        }
    }

    // Live GPS Navigation Mini-Map (top-right below action bar)
    renderHudGpsMiniMap();

    // Zoom button (visible both seated & on-foot)
    {
        const HudRect& rZ = hudLayout_.zoomBtn;
        drawBtnBase(rZ, orbitDistM_ < 40.0, 0.24f, 0.62f, 0.96f);
        const float zx = rZ.cx() - dp(2.0f), zy = rZ.cy() - dp(5.0f);
        slateBatcher_.addCircle(zx, zy, dp(8.0f), 0.96f, 0.98f, 1.00f, 1.0f, dp(5.8f));
        slateBatcher_.addLine(zx + dp(5.0f), zy + dp(5.0f), zx + dp(10.8f), zy + dp(10.8f),
                              dp(3.0f), 0.96f, 0.98f, 1.00f, 1.0f);
        slateBatcher_.addRect(zx - dp(3.2f), zy - dp(0.9f), dp(6.4f), dp(1.8f), 0.35f, 0.86f, 1.00f, 1.0f);
        if (orbitDistM_ < 85.0) {
            slateBatcher_.addRect(zx - dp(0.9f), zy - dp(3.2f), dp(1.8f), dp(6.4f), 0.35f, 0.86f, 1.00f, 1.0f);
        }
        slateBatcher_.addText(rZ.x, rZ.y + rZ.h - dp(13.5f), microH * 0.92f, "ZOOM", 0.78f, 0.90f, 1.00f, 0.95f, true, rZ.w);
    }

    // Call Tow Recovery banner when road vehicle sank into deep water / ocean abyss
    if (playerHydro_.needsTowRecovery && activeVehicleClass_ != FleetVehicleClass::FERRY_SHIP) {
        const HudRect& rT = hudLayout_.towRecoveryBtn;
        slateBatcher_.addEtsCard(rT.x, rT.y, rT.w, rT.h, dp(10.0f), true, 0.94f, 0.26f, 0.16f);
        slateBatcher_.addText(rT.x, rT.y + (rT.h - smallH) * 0.5f, smallH, "CALL TOW RECOVERY", 1.0f, 0.96f, 0.90f, 1.0f, true, rT.w);
    }

    // 7. Profiler Telemetry Overlay Card
    if (showNativeProfiler_) {
        const HudRect& p = hudLayout_.profilerCard;
        slateBatcher_.addEtsCard(p.x, p.y, p.w, p.h, dp(12.0f), false, 0.24f, 0.76f, 0.56f);
        const NativeTelemetrySnapshot snap = readTelemetry();

        std::snprintf(buf, sizeof(buf), "%.1f FPS | P50 %.1f P95 %.1f P99 %.1f", snap.fps, snap.p50Ms, snap.p95Ms, snap.p99Ms);
        slateBatcher_.addText(p.x + dp(12.0f), p.y + dp(12.0f), smallH, buf, 0.35f, 0.90f, 0.55f, 1.0f);

        std::snprintf(buf, sizeof(buf), "PHYS %.2fms | CULL %.2fms | GPU %.2fms", snap.physicsMs, snap.cullMs, snap.renderCpuMs);
        slateBatcher_.addText(p.x + dp(12.0f), p.y + dp(31.0f), smallH, buf, 0.85f, 0.90f, 0.96f, 1.0f);

        std::snprintf(buf, sizeof(buf), "DRAWS %d | TRIS %dk | SCALE %.0f%%", snap.drawCalls, snap.activeTriangles / 1000, snap.renderScale * 100.0f);
        slateBatcher_.addText(p.x + dp(12.0f), p.y + dp(50.0f), smallH, buf, 0.50f, 0.80f, 1.00f, 1.0f);

        std::snprintf(buf, sizeof(buf), "LOD0-3: %d/%d/%d/%d | CULLED %d", snap.lod0Count, snap.lod1Count, snap.lod2Count, snap.lod3Count, snap.coneCulledCount + snap.frustumCulledCount);
        slateBatcher_.addText(p.x + dp(12.0f), p.y + dp(69.0f), smallH, buf, 0.96f, 0.78f, 0.36f, 1.0f);

        std::snprintf(buf, sizeof(buf), "%02d:%02d %s | STEER %s | LTS %d",
                      hh, mm, weatherShortName(weatherPreset_),
                      steeringModeShortLabel(inputMapper_.settings().steeringInputMode),
                      lightCluster_.activeLightCount());
        slateBatcher_.addText(p.x + dp(12.0f), p.y + dp(88.0f), smallH, buf, 0.76f, 0.92f, 0.98f, 1.0f);

        std::snprintf(buf, sizeof(buf), "POS: %.0f, %.0f, %.0f | %s", targetX_, targetY_, targetZ_, snap.surfaceName);
        slateBatcher_.addText(p.x + dp(12.0f), p.y + dp(107.0f), smallH, buf, 0.65f, 0.75f, 0.88f, 1.0f);

        std::snprintf(buf, sizeof(buf), "AI %d | OT %d | DL %d",
                      trafficMass_.ring0ActiveCount, trafficOvertake_.overtakesCompleted, trafficWatchdog_.deadlocksResolved);
        slateBatcher_.addText(p.x + dp(12.0f), p.y + dp(126.0f), smallH, buf, 0.42f, 0.92f, 0.72f, 1.0f);
    }

    // 8. Phase 06 ETS2 Tabbed Settings Modal
    if (showNativeSettings_) {
        renderSettingsModalOverlay();
    }

    // 8b. Environment & Live Shader Control Panel
    if (showNativeEnvPanel_) {
        const HudRect& ep = hudLayout_.envPanel;
        slateBatcher_.addEtsCard(ep.x, ep.y, ep.w, ep.h, dp(12.0f), false, 0.88f, 0.58f, 0.18f);

        auto drawPill = [&](const HudRect& r, const char* txt, bool activePill, float ar, float ag, float ab) {
            slateBatcher_.addRoundedRect(r.x, r.y, r.w, r.h, dp(7.0f), ar, ag, ab, 0.92f);
            slateBatcher_.addRoundedRectOutline(r.x, r.y, r.w, r.h, dp(7.0f), 1.0f,
                                                activePill ? 0.96f : 0.28f, activePill ? 0.74f : 0.38f, activePill ? 0.30f : 0.52f, 0.65f);
            slateBatcher_.addText(r.x, r.y + (r.h - smallH) * 0.5f, smallH, txt, 0.96f, 0.98f, 1.00f, 1.0f, true, r.w);
        };

        drawPill(hudLayout_.envTimeMinusBtn, "-2H", false, 0.14f, 0.22f, 0.34f);
        drawPill(hudLayout_.envTimePlusBtn,  "+2H", false, 0.14f, 0.22f, 0.34f);
        std::snprintf(buf, sizeof(buf), "TIME %02d:%02d", hh, mm);
        const float timeMidX = hudLayout_.envTimeMinusBtn.x + hudLayout_.envTimeMinusBtn.w;
        const float timeMidW = hudLayout_.envTimePlusBtn.x - timeMidX;
        slateBatcher_.addText(timeMidX, hudLayout_.envTimeMinusBtn.y + (hudLayout_.envTimeMinusBtn.h - smallH) * 0.5f,
                              smallH, buf, 0.98f, 0.86f, 0.42f, 1.0f, true, timeMidW);

        drawPill(hudLayout_.envWeatherBtn, weatherShortName(weatherPreset_), true, 0.16f, 0.34f, 0.56f);
        const char* ltsTxt = !headlightsOn_ ? "LTS OFF" : (highBeamOn_ ? "HIGH BM" : "LOW BM");
        drawPill(hudLayout_.envLightsBtn, ltsTxt, headlightsOn_, headlightsOn_ ? 0.42f : 0.16f, headlightsOn_ ? 0.38f : 0.20f, 0.18f);

        const int mq = sideMirrorRenderer_.qualityMode();
        const char* mirTxt = (mq == 0) ? "MIR OFF" : (mq == 1 ? "MIR 30" : "MIR 60");
        drawPill(hudLayout_.envMirrorBtn, mirTxt, mq > 0, mq > 0 ? 0.18f : 0.14f, mq > 0 ? 0.44f : 0.18f, 0.36f);
        const WiperMode wm = wetnessFx_.wiperMode();
        const char* wipTxt = (wm == WiperMode::OFF) ? "WIP OFF" :
                             (wm == WiperMode::INTERMITTENT ? "WIP INT" : (wm == WiperMode::SLOW ? "WIP SLW" : "WIP FST"));
        drawPill(hudLayout_.envWiperBtn, wipTxt, wm != WiperMode::OFF, wm != WiperMode::OFF ? 0.18f : 0.14f, 0.28f, 0.48f);

        const float vals[4] = {postColorParams_.exposureEv, postColorParams_.contrast, postColorParams_.saturation, postColorParams_.gamma};
        static const char* kLabels[4] = {"EV", "CNT", "SAT", "GAM"};
        for (int g = 0; g < 4; ++g) {
            const HudRect& mBtn = hudLayout_.envGradeMinusBtn[g];
            const HudRect& pBtn = hudLayout_.envGradePlusBtn[g];
            std::snprintf(buf, sizeof(buf), "%s %+.2f", kLabels[g], vals[g]);
            slateBatcher_.addText(ep.x + dp(10.0f), mBtn.y + (mBtn.h - smallH) * 0.5f, smallH, buf, 0.85f, 0.92f, 0.99f, 1.0f);
            drawPill(mBtn, "-", false, 0.16f, 0.22f, 0.32f);
            drawPill(pBtn, "+", false, 0.20f, 0.34f, 0.52f);
        }
    }

    // 9. Fast Travel Overlay Modal (7 labeled destinations)
    if (showNativeFastTravel_) {
        const HudRect& fp = hudLayout_.fastTravelPanel;
        slateBatcher_.addEtsCard(fp.x, fp.y, fp.w, fp.h, dp(12.0f), false, 0.34f, 0.54f, 0.94f);
        static const char* kNames[SlateHudLayout::kFastTravelCount] = {
            "Company HQ Yard",
            "Zurich Piedmont",
            "Lille Plains",
            "Alpine Tunnel W",
            "Strasbourg Gorge",
            "Regional Airport",
            "Calais Seaport"
        };
        static const float kColors[SlateHudLayout::kFastTravelCount][3] = {
            {0.25f, 0.65f, 1.00f},
            {0.96f, 0.56f, 0.22f},
            {0.90f, 0.95f, 1.00f},
            {0.25f, 0.85f, 0.80f},
            {0.28f, 0.85f, 0.45f},
            {0.98f, 0.72f, 0.22f},
            {0.22f, 0.48f, 0.92f}
        };
        for (int i = 0; i < SlateHudLayout::kFastTravelCount; ++i) {
            const HudRect& item = hudLayout_.fastTravelItems[i];
            slateBatcher_.addRoundedRect(item.x, item.y, item.w, item.h, dp(8.0f), 0.10f, 0.16f, 0.25f, 0.90f);
            slateBatcher_.addRoundedRectOutline(item.x, item.y, item.w, item.h, dp(8.0f), 1.0f, 0.26f, 0.38f, 0.54f, 0.52f);
            slateBatcher_.addCircle(item.x + dp(16.0f), item.cy(), dp(5.5f), kColors[i][0], kColors[i][1], kColors[i][2], 1.0f, 0.0f);
            slateBatcher_.addText(item.x + dp(30.0f), item.y + (item.h - smallH) * 0.5f, smallH, kNames[i], 0.95f, 0.97f, 1.00f, 1.0f);
        }
    }

    career_.renderCareerOverlay(slateBatcher_, hudLayout_, careerHudRects_,
                                engineLoop_.totalSimTimeSec, targetX_, targetZ_,
                                static_cast<float>(playerYawRad_), activeVehicleClass_,
                                headlightsOn_, highBeamOn_,
                                engineIgnitionOn_, engineStarterCranking_,
                                static_cast<int32_t>(wetnessFx_.wiperMode()));

    const GLuint slateProg = shaderCache_.getIfCompiled(ShaderFeatures::NATIVE_SLATE_UI);
    if (slateProg) {
        if (locSlateViewport_ < 0) {
            locSlateViewport_ = glGetUniformLocation(slateProg, "uViewportSize");
            locSlateFontTex_  = glGetUniformLocation(slateProg, "uFontTex");
        }
    slateBatcher_.flush(slateProg, locSlateViewport_, locSlateFontTex_);
    }
}

void GwtsNativeEngine::renderSettingsModalOverlay() {
    const float s = hudLayout_.scale;
    auto dp = [s](float v) { return v * s; };
    const float smallH = dp(8.5f);
    const float microH = dp(7.0f);
    char buf[96];

    const double todH = worldClock_.timeOfDayHours();
    const int hh = static_cast<int>(todH) % 24;
    const int mm = static_cast<int>((todH - std::floor(todH)) * 60.0) % 60;

    slateBatcher_.addRect(0.0f, 0.0f, hudLayout_.vpW, hudLayout_.vpH, 0.02f, 0.04f, 0.07f, 0.52f);
    const HudRect& sp = hudLayout_.settingsPanel;
    slateBatcher_.addEtsCard(sp.x, sp.y, sp.w, sp.h, dp(12.0f), false, 0.26f, 0.64f, 0.98f);
    slateBatcher_.addText(sp.x + dp(12.0f), sp.y + dp(12.0f), smallH, "SIMULATOR SETTINGS", 0.96f, 0.98f, 1.00f, 1.0f);

    const HudRect& closeBtn = hudLayout_.settingsCloseBtn;
    slateBatcher_.addEtsCard(closeBtn.x, closeBtn.y, closeBtn.w, closeBtn.h, dp(6.0f), true, 0.88f, 0.24f, 0.22f);
    slateBatcher_.addText(closeBtn.x, closeBtn.y + (closeBtn.h - microH) * 0.5f, microH, "X",
                          0.98f, 0.98f, 1.00f, 1.0f, true, closeBtn.w);

    auto drawPill = [&](const HudRect& r, const char* txt, bool activePill, float ar, float ag, float ab) {
        slateBatcher_.addRoundedRect(r.x, r.y, r.w, r.h, dp(7.0f), ar, ag, ab, 0.94f);
        slateBatcher_.addRoundedRectOutline(r.x, r.y, r.w, r.h, dp(7.0f), 1.0f,
                                            activePill ? 0.45f : 0.28f, activePill ? 0.82f : 0.38f, activePill ? 1.00f : 0.52f, 0.72f);
        slateBatcher_.addText(r.x, r.y + (r.h - microH) * 0.5f, microH, txt, 0.96f, 0.98f, 1.00f, 1.0f, true, r.w);
    };

    static const char* kTabNames[4] = {"CTRL", "GFX", "WORLD", "CLOUD"};
    for (int t = 0; t < 4; ++t) {
        const bool act = (settingsTab_ == t);
        drawPill(hudLayout_.settingsTabBtn[t], kTabNames[t], act,
                 act ? 0.18f : 0.10f, act ? 0.52f : 0.15f, act ? 0.86f : 0.22f);
    }

    if (settingsTab_ == 0) {
        const ControlSettings& cs = inputMapper_.settings();
        drawPill(hudLayout_.settingsSteerTiltBtn, "TILT", cs.steeringInputMode == SteeringInputMode::TILT,
                 cs.steeringInputMode == SteeringInputMode::TILT ? 0.18f : 0.11f,
                 cs.steeringInputMode == SteeringInputMode::TILT ? 0.52f : 0.16f,
                 cs.steeringInputMode == SteeringInputMode::TILT ? 0.84f : 0.24f);
        drawPill(hudLayout_.settingsSteerBtnsBtn, "BTN", cs.steeringInputMode == SteeringInputMode::BUTTONS,
                 cs.steeringInputMode == SteeringInputMode::BUTTONS ? 0.18f : 0.11f,
                 cs.steeringInputMode == SteeringInputMode::BUTTONS ? 0.52f : 0.16f,
                 cs.steeringInputMode == SteeringInputMode::BUTTONS ? 0.84f : 0.24f);
        drawPill(hudLayout_.settingsSteerJoyBtn, "JOY", cs.steeringInputMode == SteeringInputMode::JOYSTICK,
                 cs.steeringInputMode == SteeringInputMode::JOYSTICK ? 0.18f : 0.11f,
                 cs.steeringInputMode == SteeringInputMode::JOYSTICK ? 0.52f : 0.16f,
                 cs.steeringInputMode == SteeringInputMode::JOYSTICK ? 0.84f : 0.24f);

        drawPill(hudLayout_.settingsPedalSwapBtn, cs.pedalSwapLeftRight ? "PEDALS:L" : "PEDALS:R", cs.pedalSwapLeftRight,
                 cs.pedalSwapLeftRight ? 0.20f : 0.14f, 0.36f, 0.56f);
        drawPill(hudLayout_.settingsInvertYBtn, cs.invertYAxis ? "INV Y:ON" : "INV Y:OFF", cs.invertYAxis,
                 cs.invertYAxis ? 0.56f : 0.14f, 0.26f, 0.28f);

        const double cVals[4] = {cs.steeringSensitivity, cs.steeringNonLinearity, cs.deadzone, cs.autoCenterSpeed};
        static const char* kSetLabels[4] = {"SENS", "NLIN", "DEAD", "CNTR"};
        for (int k = 0; k < 4; ++k) {
            const HudRect& mBtn = hudLayout_.settingsMinusBtn[k];
            const HudRect& pBtn = hudLayout_.settingsPlusBtn[k];
            std::snprintf(buf, sizeof(buf), "%s %.2f", kSetLabels[k], cVals[k]);
            slateBatcher_.addText(sp.x + dp(10.0f), mBtn.y + (mBtn.h - smallH) * 0.5f, smallH, buf, 0.88f, 0.94f, 1.00f, 1.0f);
            drawPill(mBtn, "-", false, 0.15f, 0.21f, 0.30f);
            drawPill(pBtn, "+", false, 0.19f, 0.35f, 0.54f);
        }
    } else if (settingsTab_ == 1) {
        drawPill(hudLayout_.settingsSteerTiltBtn, "30 FPS", targetFpsMode_ == 0,
                 targetFpsMode_ == 0 ? 0.18f : 0.11f, targetFpsMode_ == 0 ? 0.52f : 0.16f, targetFpsMode_ == 0 ? 0.84f : 0.24f);
        drawPill(hudLayout_.settingsSteerBtnsBtn, "60 FPS", targetFpsMode_ == 1,
                 targetFpsMode_ == 1 ? 0.18f : 0.11f, targetFpsMode_ == 1 ? 0.52f : 0.16f, targetFpsMode_ == 1 ? 0.84f : 0.24f);
        drawPill(hudLayout_.settingsSteerJoyBtn,  "120 FPS", targetFpsMode_ == 2,
                 targetFpsMode_ == 2 ? 0.18f : 0.11f, targetFpsMode_ == 2 ? 0.52f : 0.16f, targetFpsMode_ == 2 ? 0.84f : 0.24f);

        const int mq = sideMirrorRenderer_.qualityMode();
        const char* mirTxt = (mq == 0) ? "MIR:OFF" : (mq == 1 ? "MIR:30" : "MIR:60");
        drawPill(hudLayout_.settingsPedalSwapBtn, mirTxt, mq > 0, mq > 0 ? 0.18f : 0.14f, mq > 0 ? 0.44f : 0.20f, 0.38f);
        drawPill(hudLayout_.settingsInvertYBtn, showDevToolbarInHud_ ? "DEV HUD:ON" : "DEV HUD:OFF", showDevToolbarInHud_,
                 showDevToolbarInHud_ ? 0.20f : 0.14f, showDevToolbarInHud_ ? 0.48f : 0.20f, 0.34f);

        const char* passStr = (cameraPassMode_ == 0) ? "DUAL" : (cameraPassMode_ == 1 ? "NEAR" : "FAR");
        for (int k = 0; k < 4; ++k) {
            const HudRect& mBtn = hudLayout_.settingsMinusBtn[k];
            const HudRect& pBtn = hudLayout_.settingsPlusBtn[k];
            if (k == 0) std::snprintf(buf, sizeof(buf), "CAM %s", passStr);
            else if (k == 1) std::snprintf(buf, sizeof(buf), "EV %+.2f", postColorParams_.exposureEv);
            else if (k == 2) std::snprintf(buf, sizeof(buf), "CNT %.2f", postColorParams_.contrast);
            else std::snprintf(buf, sizeof(buf), "SAT %.2f", postColorParams_.saturation);
            slateBatcher_.addText(sp.x + dp(10.0f), mBtn.y + (mBtn.h - smallH) * 0.5f, smallH, buf, 0.88f, 0.94f, 1.00f, 1.0f);
            drawPill(mBtn, "-", false, 0.15f, 0.21f, 0.30f);
            drawPill(pBtn, "+", false, 0.19f, 0.35f, 0.54f);
        }
    } else if (settingsTab_ == 2) {
        drawPill(hudLayout_.settingsSteerTiltBtn, "LTS:OFF", !headlightsOn_,
                 !headlightsOn_ ? 0.20f : 0.11f, !headlightsOn_ ? 0.46f : 0.16f, 0.28f);
        drawPill(hudLayout_.settingsSteerBtnsBtn, "LOW BM", headlightsOn_ && !highBeamOn_,
                 (headlightsOn_ && !highBeamOn_) ? 0.20f : 0.11f, (headlightsOn_ && !highBeamOn_) ? 0.52f : 0.16f, 0.36f);
        drawPill(hudLayout_.settingsSteerJoyBtn, "HIGH BM", headlightsOn_ && highBeamOn_,
                 (headlightsOn_ && highBeamOn_) ? 0.20f : 0.11f, (headlightsOn_ && highBeamOn_) ? 0.54f : 0.16f, 0.84f);

        const WiperMode wm = wetnessFx_.wiperMode();
        const char* wipTxt = (wm == WiperMode::OFF) ? "WIP:OFF" :
                             (wm == WiperMode::INTERMITTENT ? "WIP:INT" : (wm == WiperMode::SLOW ? "WIP:SLW" : "WIP:FST"));
        drawPill(hudLayout_.settingsPedalSwapBtn, wipTxt, wm != WiperMode::OFF, wm != WiperMode::OFF ? 0.18f : 0.14f, 0.30f, 0.48f);
        drawPill(hudLayout_.settingsInvertYBtn, crosswindsEnabled_ ? "WIND:ON" : "WIND:OFF", crosswindsEnabled_,
                 crosswindsEnabled_ ? 0.18f : 0.14f, crosswindsEnabled_ ? 0.42f : 0.20f, 0.54f);

        for (int k = 0; k < 4; ++k) {
            const HudRect& mBtn = hudLayout_.settingsMinusBtn[k];
            const HudRect& pBtn = hudLayout_.settingsPlusBtn[k];
            if (k == 0) std::snprintf(buf, sizeof(buf), "TIME %02d:%02d", hh, mm);
            else if (k == 1) std::snprintf(buf, sizeof(buf), "WTH %s", weatherShortName(weatherPreset_));
            else if (k == 2) std::snprintf(buf, sizeof(buf), "TRFC %.2fx", trafficDensitySetting_);
            else std::snprintf(buf, sizeof(buf), "LOD %.2f", lodBias_);
            slateBatcher_.addText(sp.x + dp(10.0f), mBtn.y + (mBtn.h - smallH) * 0.5f, smallH, buf, 0.88f, 0.94f, 1.00f, 1.0f);
            drawPill(mBtn, "-", false, 0.15f, 0.21f, 0.30f);
            drawPill(pBtn, "+", false, 0.19f, 0.35f, 0.54f);
        }
    } else {
        std::snprintf(buf, sizeof(buf), "%s",
                      career_.googleSignedIn
                          ? (career_.googleDisplayName.empty() ? "CLOUD: GOOGLE LINKED" : career_.googleDisplayName.c_str())
                          : "CLOUD: GUEST LOCAL PROFILE");
        slateBatcher_.addText(sp.x + dp(10.0f), hudLayout_.settingsSteerTiltBtn.y + dp(6.0f), microH, buf,
                              career_.googleSignedIn ? 0.38f : 0.96f, career_.googleSignedIn ? 0.94f : 0.78f,
                              career_.googleSignedIn ? 0.56f : 0.34f, 1.0f, true, sp.w - dp(20.0f));

        drawPill(hudLayout_.settingsCloudSignInBtn,
                 career_.googleSignedIn ? "SIGN OUT GOOGLE ACCOUNT" : "SIGN IN WITH GOOGLE",
                 true,
                 career_.googleSignedIn ? 0.36f : 0.18f, career_.googleSignedIn ? 0.24f : 0.52f, career_.googleSignedIn ? 0.44f : 0.88f);
        drawPill(hudLayout_.settingsCloudSyncBtn, "SYNC CAREER SAVE NOW", false, 0.16f, 0.44f, 0.34f);
        drawPill(hudLayout_.settingsOffensesBtn,
                 trafficLaw_.trafficOffensesEnabled ? "TRAFFIC OFFENSES: ON" : "TRAFFIC OFFENSES: OFF",
                 trafficLaw_.trafficOffensesEnabled,
                 trafficLaw_.trafficOffensesEnabled ? 0.18f : 0.14f,
                 trafficLaw_.trafficOffensesEnabled ? 0.50f : 0.22f,
                 trafficLaw_.trafficOffensesEnabled ? 0.36f : 0.32f);
        drawPill(hudLayout_.settingsResetBtn,
                 confirmResetArmed_ ? "TAP AGAIN TO CONFIRM RESET" : "RESET CAREER PROGRESS",
                 confirmResetArmed_,
                 confirmResetArmed_ ? 0.86f : 0.46f, confirmResetArmed_ ? 0.18f : 0.16f, 0.18f);
    }
}

void GwtsNativeEngine::onHostPause() {
    engineLoop_.pause();
    audioEngine_.setPaused(true);
    refreshCareerJsonCache();
}
void GwtsNativeEngine::onHostResume() {
    engineLoop_.resume(nowNanos());
    audioEngine_.setPaused(false);
}

bool GwtsNativeEngine::pushInput(int32_t type, double arg0, double arg1, double arg2, int32_t intArg) {
    return inputRing_.tryPush(type, arg0, arg1, arg2, intArg);
}

NativeTelemetrySnapshot GwtsNativeEngine::readTelemetry() const {
    return telemetryBuffers_[activeTelemetryIdx_.load(std::memory_order_acquire)];
}

double GwtsNativeEngine::computeDesiredVehicleMassKg() const {
    const double jobTons = career_.hasActiveJob ? std::clamp(static_cast<double>(career_.activeJob.massTons), 0.0, 27.5) : 0.0;
    switch (activeVehicleClass_) {
        case FleetVehicleClass::SEMI_TRUCK:
            return std::clamp(16500.0 + jobTons * 1000.0, 16500.0, 44000.0);
        case FleetVehicleClass::DELIVERY_VAN:
            return 2950.0 + (career_.hasActiveJob ? std::min(1900.0, jobTons * 120.0) : 450.0);
        case FleetVehicleClass::MINIVAN:
            return 2150.0 + (career_.hasActiveJob ? std::min(900.0, jobTons * 60.0) : 200.0);
        case FleetVehicleClass::EXECUTIVE_SEDAN:
            return 1850.0;
        case FleetVehicleClass::CITY_BUS:
            return 13800.0 + static_cast<double>(std::clamp(busCtrl_.seatedPassengerCount, 0, 80)) * 75.0;
        case FleetVehicleClass::MOTORCYCLE:
            return 285.0;
        case FleetVehicleClass::RAIL_TRAIN:
            return 180000.0;
        case FleetVehicleClass::FERRY_SHIP:
            return 1200000.0;
        case FleetVehicleClass::AIRPLANE:
            return 19500.0;
    }
    return 18500.0;
}

void GwtsNativeEngine::syncVehicleMassAndSuspension() {
    const double targetMass = computeDesiredVehicleMassKg();
    if (std::abs(playerBody_.mass - targetMass) < 40.0) return;

    const std::vector<WheelState> prevStates = playerSuspension_.states;
    playerBody_.configureBoxMass(targetMass, playerBody_.halfExtents);
    switch (activeVehicleClass_) {
        case FleetVehicleClass::DELIVERY_VAN:
            playerSuspension_.configureDeliveryVan(targetMass);
            break;
        case FleetVehicleClass::MINIVAN:
            playerSuspension_.configureMinivan(targetMass);
            break;
        case FleetVehicleClass::EXECUTIVE_SEDAN:
            playerSuspension_.configureSedan4x4(targetMass);
            break;
        case FleetVehicleClass::CITY_BUS:
            playerSuspension_.configureCityBus(targetMass);
            break;
        case FleetVehicleClass::MOTORCYCLE:
            playerSuspension_.configureMotorcycle(targetMass);
            break;
        case FleetVehicleClass::AIRPLANE:
            playerSuspension_.configureAirplane(targetMass);
            break;
        case FleetVehicleClass::SEMI_TRUCK:
            playerSuspension_.configureSemiTruck4x2(targetMass);
            break;
        case FleetVehicleClass::RAIL_TRAIN:
        case FleetVehicleClass::FERRY_SHIP:
            break;
    }
    if (prevStates.size() == playerSuspension_.states.size()) {
        for (size_t i = 0; i < prevStates.size(); ++i) {
            playerSuspension_.states[i] = prevStates[i];
        }
    }
}

void GwtsNativeEngine::initPlayerPhysicsAt(double x, double groundY, double z, double yawRad) {
    playerBody_ = RigidBody{};
    double halfY = 1.45;
    const double initMass = computeDesiredVehicleMassKg();
    switch (activeVehicleClass_) {
        case FleetVehicleClass::DELIVERY_VAN:
            playerBody_.configureBoxMass(initMass, {2.9, 1.05, 0.98});
            halfY = 1.05;
            playerSuspension_.configureDeliveryVan(initMass);
            playerPowertrainProf_ = PowertrainSystem::getProfile(PowertrainClass::VAN_DIESEL_150HP);
            playerHydroProf_ = BuoyancySystem::getProfile(HydroVesselKind::NON_BUOYANT_ROAD_VEHICLE);
            inputMapper_.setContext(InputContextKind::CAR_VAN);
            vanCtrl_.isMinivan = false;
            vanCtrl_.initParcels(4, false);
            break;
        case FleetVehicleClass::MINIVAN:
            playerBody_.configureBoxMass(initMass, {2.4, 0.92, 0.92});
            halfY = 0.92;
            playerSuspension_.configureMinivan(initMass);
            playerPowertrainProf_ = PowertrainSystem::getProfile(PowertrainClass::VAN_DIESEL_150HP);
            playerHydroProf_ = BuoyancySystem::getProfile(HydroVesselKind::NON_BUOYANT_ROAD_VEHICLE);
            inputMapper_.setContext(InputContextKind::CAR_VAN);
            vanCtrl_.isMinivan = true;
            vanCtrl_.initParcels(3, false);
            break;
        case FleetVehicleClass::EXECUTIVE_SEDAN:
            playerBody_.configureBoxMass(initMass, {2.45, 0.72, 0.90});
            halfY = 0.72;
            playerSuspension_.configureSedan4x4(initMass);
            playerPowertrainProf_ = PowertrainSystem::getProfile(PowertrainClass::SEDAN_TURBO_260HP);
            playerHydroProf_ = BuoyancySystem::getProfile(HydroVesselKind::NON_BUOYANT_ROAD_VEHICLE);
            inputMapper_.setContext(InputContextKind::CAR_VAN);
            break;
        case FleetVehicleClass::CITY_BUS:
            playerBody_.configureBoxMass(initMass, {5.95, 1.55, 1.24});
            halfY = 1.55;
            playerSuspension_.configureCityBus(initMass);
            playerPowertrainProf_ = PowertrainSystem::getProfile(PowertrainClass::BUS_360HP);
            playerHydroProf_ = BuoyancySystem::getProfile(HydroVesselKind::NON_BUOYANT_ROAD_VEHICLE);
            inputMapper_.setContext(InputContextKind::BUS);
            busCtrl_.baseRestCaptured = false;
            busCtrl_.kneelEngaged = false;
            break;
        case FleetVehicleClass::MOTORCYCLE:
            playerBody_.configureBoxMass(initMass, {1.0, 0.65, 0.45});
            halfY = 0.65;
            playerSuspension_.configureMotorcycle(initMass);
            playerPowertrainProf_ = PowertrainSystem::getProfile(PowertrainClass::MOTO_140HP);
            playerHydroProf_ = BuoyancySystem::getProfile(HydroVesselKind::NON_BUOYANT_ROAD_VEHICLE);
            inputMapper_.setContext(InputContextKind::MOTORCYCLE);
            motoCtrl_.setMounted(true);
            break;
        case FleetVehicleClass::RAIL_TRAIN:
            playerBody_.configureBoxMass(180000.0, {9.6, 1.9, 1.46});
            halfY = 1.9;
            playerSuspension_.configureSemiTruck4x2(180000.0);
            playerPowertrainProf_ = PowertrainSystem::getProfile(PowertrainClass::SCANIA_V8_730HP);
            playerHydroProf_ = BuoyancySystem::getProfile(HydroVesselKind::NON_BUOYANT_ROAD_VEHICLE);
            inputMapper_.setContext(InputContextKind::TRAIN);
            break;
        case FleetVehicleClass::FERRY_SHIP:
            playerBody_.configureBoxMass(1200000.0, {38.0, 4.5, 8.5});
            halfY = 2.2;
            playerSuspension_.specs.clear();
            playerSuspension_.states.clear();
            playerPowertrainProf_ = PowertrainSystem::getProfile(PowertrainClass::SCANIA_V8_730HP);
            playerHydroProf_ = BuoyancySystem::getProfile(HydroVesselKind::COASTAL_FERRY_RORO);
            inputMapper_.setContext(InputContextKind::SHIP);
            break;
        case FleetVehicleClass::AIRPLANE:
            playerBody_.configureBoxMass(19500.0, {11.2, 2.2, 1.5});
            halfY = 1.35;
            playerSuspension_.configureAirplane(19500.0);
            playerPowertrainProf_ = PowertrainSystem::getProfile(PowertrainClass::SCANIA_V8_730HP);
            playerHydroProf_ = BuoyancySystem::getProfile(HydroVesselKind::NON_BUOYANT_ROAD_VEHICLE);
            inputMapper_.setContext(InputContextKind::AIRPLANE);
            planeCtrl_.flightState = {};
            planeCtrl_.flightState.weightOnWheels = true;
            planeCtrl_.flightState.gearDown = true;
            planeCtrl_.throttleLever01 = 0.0;
            break;
        case FleetVehicleClass::SEMI_TRUCK:
        default:
            playerBody_.configureBoxMass(initMass, {4.4, 1.45, 1.25});
            halfY = 1.45;
            playerSuspension_.configureSemiTruck4x2(initMass);
            playerPowertrainProf_ = PowertrainSystem::getProfile(PowertrainClass::SCANIA_V8_730HP);
            playerHydroProf_ = BuoyancySystem::getProfile(HydroVesselKind::NON_BUOYANT_ROAD_VEHICLE);
            inputMapper_.setContext(InputContextKind::TRUCK);
            break;
    }

    playerBody_.pos = {x, groundY + halfY, z};
    playerBody_.orientation = Quatd::fromYawPitchRoll(yawRad, 0.0, 0.0);
    playerBody_.vel = {};
    playerBody_.angVel = {};
    playerBody_.forceAccum = {};
    playerBody_.torqueAccum = {};
    playerBody_.sleeping = false;

    playerPowertrain_ = {};
    playerPowertrain_.selector = GearSelector::DRIVE;
    playerPowertrain_.mode = PowertrainSystem::sanitizeModeForClass(playerPowertrainProf_.klass, preferredTransMode_);
    playerPowertrain_.currentGear = 1;
    playerPowertrain_.engineRpm = playerPowertrainProf_.idleRpm;

    playerBrakes_ = {};
    switch (activeVehicleClass_) {
        case FleetVehicleClass::SEMI_TRUCK:
        case FleetVehicleClass::AIRPLANE:
            playerBrakes_.maxServiceTorqueNm = 24000.0;
            playerBrakes_.maxParkingTorqueNm = 34000.0;
            break;
        case FleetVehicleClass::CITY_BUS:
            playerBrakes_.maxServiceTorqueNm = 19500.0;
            playerBrakes_.maxParkingTorqueNm = 28000.0;
            break;
        case FleetVehicleClass::DELIVERY_VAN:
        case FleetVehicleClass::MINIVAN:
            playerBrakes_.maxServiceTorqueNm = 6800.0;
            playerBrakes_.maxParkingTorqueNm = 9500.0;
            break;
        case FleetVehicleClass::EXECUTIVE_SEDAN:
            playerBrakes_.maxServiceTorqueNm = 4800.0;
            playerBrakes_.maxParkingTorqueNm = 7200.0;
            break;
        case FleetVehicleClass::MOTORCYCLE:
            playerBrakes_.maxServiceTorqueNm = 1850.0;
            playerBrakes_.maxParkingTorqueNm = 2600.0;
            break;
        default:
            break;
    }

    engineIgnitionOn_ = true;
    engineStarterCranking_ = false;
    engineCrankTimer_ = 0.0f;
    truckCtrl_.ignitionStage = TruckIgnitionStage::RUNNING;
    truckCtrl_.starterSwitchHeld = false;

    playerHydro_ = {};
    playerDamage_ = {};
    playerCrosswind_ = {};
    simWheelDust_ = 0.0f;
    simWheelSnowSpray_ = 0.0f;
    lastGoodRoadX_ = x;
    lastGoodRoadZ_ = z;
    doorAnimator_.configureForClass(activeVehicleClass_);
    entryExit_.resetSeated(activeVehicleClass_, playerBody_);
    if (!playerSuspension_.specs.empty() && worldPostInitApplied_) {
        playerSuspension_.update(playerBody_, world_, 0.016, 0.0f, true);
        playerBody_.forceAccum = {};
        playerBody_.torqueAccum = {};
    }
    playerPhysicsInitialized_ = true;
}

void GwtsNativeEngine::recoverSubmergedPlayerVehicle() {
    if (!worldPostInitApplied_) return;
    double recX = lastGoodRoadX_;
    double recZ = lastGoodRoadZ_;
    const RoadJunction* junc = world_.roadNetwork.findNearestJunction(targetX_, targetZ_, 2500.0);
    if (junc != nullptr) {
        recX = junc->x;
        recZ = junc->z;
    } else if (targetX_ < -5600.0) {
        recX = -6050.0;
        recZ = -50.0;
    }
    world_.sampleGroundSurface(recX, recZ, ContinentalTerrainWorld::kNoRefY, GroundLayerMask::ALL_SOLID, groundHit_);
    const double recY = std::isfinite(groundHit_.hitY) ? groundHit_.hitY : 14.0;
    targetX_ = recX;
    targetY_ = recY;
    targetZ_ = recZ;
    speedMps_ = 0.0;
    initPlayerPhysicsAt(recX, recY, recZ, playerYawRad_);
    worldPartition_.teleportAndBarrier(recX, recZ, frameCounter_);
}

void GwtsNativeEngine::buildPlayerRigModelMatrix(float offX, float offY, float offZ, float out16[16]) const {
    Mat4f::setIdentity(out16);
    const Vec3d ax = playerBody_.orientation.rotate({1.0, 0.0, 0.0});
    const Vec3d ay = playerBody_.orientation.rotate({0.0, 1.0, 0.0});
    const Vec3d az = playerBody_.orientation.rotate({0.0, 0.0, 1.0});
    out16[0] = static_cast<float>(ax.x); out16[1] = static_cast<float>(ax.y); out16[2]  = static_cast<float>(ax.z);
    out16[4] = static_cast<float>(ay.x); out16[5] = static_cast<float>(ay.y); out16[6]  = static_cast<float>(ay.z);
    out16[8] = static_cast<float>(az.x); out16[9] = static_cast<float>(az.y); out16[10] = static_cast<float>(az.z);

    // Rig mesh origin (y = 0) sits flush at the tire-ground contact baseline (body.pos - up * halfExtents.y)
    const double baseWorldX = playerBody_.pos.x - ay.x * playerBody_.halfExtents.y;
    const double baseWorldY = playerBody_.pos.y - ay.y * playerBody_.halfExtents.y;
    const double baseWorldZ = playerBody_.pos.z - ay.z * playerBody_.halfExtents.y;
    out16[12] = static_cast<float>(baseWorldX - offX);
    out16[13] = static_cast<float>(baseWorldY - offY);
    out16[14] = static_cast<float>(baseWorldZ - offZ);
}

void GwtsNativeEngine::buildWheelModelMatrix(const WheelSpec& sp, const WheelState& ws,
                                             float offX, float offY, float offZ, float out16[16]) const {
    Mat4f::setIdentity(out16);
    const double csSteer = std::cos(ws.steerAngleRad);
    const double snSteer = std::sin(ws.steerAngleRad);
    const Vec3d wFwdLoc{csSteer, 0.0, -snSteer};
    const Vec3d wRgtLoc{snSteer, 0.0,  csSteer};

    const double csSpin = std::cos(ws.spinAngleRad);
    const double snSpin = std::sin(ws.spinAngleRad);
    const Vec3d col0Loc{csSpin * wFwdLoc.x, -snSpin, csSpin * wFwdLoc.z};
    const Vec3d col1Loc{snSpin * wFwdLoc.x,  csSpin, snSpin * wFwdLoc.z};

    const Vec3d ax = playerBody_.orientation.rotate(col0Loc);
    const Vec3d ay = playerBody_.orientation.rotate(col1Loc);
    const Vec3d az = playerBody_.orientation.rotate(wRgtLoc);

    const double r = sp.radiusM;
    const double w = sp.widthM;
    out16[0] = static_cast<float>(ax.x * r); out16[1] = static_cast<float>(ax.y * r); out16[2]  = static_cast<float>(ax.z * r);
    out16[4] = static_cast<float>(ay.x * r); out16[5] = static_cast<float>(ay.y * r); out16[6]  = static_cast<float>(ay.z * r);
    out16[8] = static_cast<float>(az.x * w); out16[9] = static_cast<float>(az.y * w); out16[10] = static_cast<float>(az.z * w);

    out16[12] = static_cast<float>(ws.worldHubX - offX);
    out16[13] = static_cast<float>(ws.worldHubY - offY);
    out16[14] = static_cast<float>(ws.worldHubZ - offZ);
}

void GwtsNativeEngine::buildWorldYawPitchModelMatrix(double wx, double wy, double wz,
                                                     double yawRad, double pitchRad,
                                                     float offX, float offY, float offZ, float out16[16]) {
    Mat4f::setIdentity(out16);
    const Quatd q = Quatd::fromYawPitchRoll(yawRad, pitchRad, 0.0);
    const Vec3d ax = q.rotate({1.0, 0.0, 0.0});
    const Vec3d ay = q.rotate({0.0, 1.0, 0.0});
    const Vec3d az = q.rotate({0.0, 0.0, 1.0});
    out16[0] = static_cast<float>(ax.x); out16[1] = static_cast<float>(ax.y); out16[2]  = static_cast<float>(ax.z);
    out16[4] = static_cast<float>(ay.x); out16[5] = static_cast<float>(ay.y); out16[6]  = static_cast<float>(ay.z);
    out16[8] = static_cast<float>(az.x); out16[9] = static_cast<float>(az.y); out16[10] = static_cast<float>(az.z);
    out16[12] = static_cast<float>(wx - offX);
    out16[13] = static_cast<float>(wy - offY);
    out16[14] = static_cast<float>(wz - offZ);
}

void GwtsNativeEngine::stepPlayerPhysics(double dtSec) {
    if (!playerPhysicsInitialized_) {
        initPlayerPhysicsAt(targetX_, targetY_, targetZ_, playerYawRad_);
    }
    manualOrbitCooldownSec_ = std::max(0.0, manualOrbitCooldownSec_ - dtSec);

    auto wrapAngleDiff = [](double target, double current) {
        double d = std::fmod(target - current + kPi, 2.0 * kPi);
        if (d < 0.0) d += 2.0 * kPi;
        return d - kPi;
    };

    auto contextForClass = [](FleetVehicleClass cls) -> InputContextKind {
        switch (cls) {
            case FleetVehicleClass::DELIVERY_VAN:
            case FleetVehicleClass::MINIVAN:
            case FleetVehicleClass::EXECUTIVE_SEDAN: return InputContextKind::CAR_VAN;
            case FleetVehicleClass::CITY_BUS:        return InputContextKind::BUS;
            case FleetVehicleClass::MOTORCYCLE:      return InputContextKind::MOTORCYCLE;
            case FleetVehicleClass::RAIL_TRAIN:      return InputContextKind::TRAIN;
            case FleetVehicleClass::FERRY_SHIP:      return InputContextKind::SHIP;
            case FleetVehicleClass::AIRPLANE:        return InputContextKind::AIRPLANE;
            case FleetVehicleClass::SEMI_TRUCK:
            default:                                 return InputContextKind::TRUCK;
        }
    };

    // Sync continuous raw channels cleanly into InputMapper
    rawInput_.accelPedalHeld = accelPedalHeld_;
    rawInput_.brakePedalHeld = brakePedalHeld_;
    rawInput_.leftSteerBtnHeld = turnLeftHeld_;
    rawInput_.rightSteerBtnHeld = turnRightHeld_;
    rawInput_.joystickX = moveStrafe_;
    rawInput_.joystickY = moveForward_;
    rawInput_.tiltRollRad = latestTiltRollRad_;
    inputMapper_.setContext(entryExit_.isOnFoot() ? InputContextKind::ON_FOOT : contextForClass(activeVehicleClass_));
    mappedInput_ = inputMapper_.update(rawInput_, dtSec);

    if (std::abs(mappedInput_.steerNormalized) > 0.02 ||
        mappedInput_.throttle01 > 0.02 || mappedInput_.brake01 > 0.02 ||
        std::hypot(mappedInput_.walkForward, mappedInput_.walkStrafe) > 0.02) {
        playerHasInteracted_ = true;
    }

    // Handle Physical On-Foot Locomotion (Mover 2.0 + MovingPlatform + FootIK + Footsteps) & Climb-In / Step-Out Sequences
    if (entryExit_.isOnFoot() || entryExit_.isBusy()) {
        entryExit_.update(dtSec, playerBody_, doorAnimator_);
        doorAnimator_.update(0.0, dtSec);

        if (entryExit_.isOnFoot()) {
            if (!prevAudioOnFoot_ ||
                std::hypot(playerMover_.state.posX - targetX_, playerMover_.state.posZ - targetZ_) > 3.5) {
                playerMover_.resetAt(targetX_, targetY_, targetZ_, playerYawRad_);
                movingPlatform_.reset();
                footstepTracker_.reset();
            }

            const double prevX = playerMover_.state.posX;
            const double prevZ = playerMover_.state.posZ;
            const double wMag = std::hypot(mappedInput_.walkForward, mappedInput_.walkStrafe);
            const PlayerGaitMode gait = sprintToggled_
                ? PlayerGaitMode::SPRINT
                : (wMag > 0.72 ? PlayerGaitMode::JOG : PlayerGaitMode::WALK);

            const MoverObstacleContext obstacles{&urbanBuilder_, &interactiveProps_, &playerBody_};
            playerMover_.step(dtSec, mappedInput_.walkForward, mappedInput_.walkStrafe,
                              orbitYawRad_, gait, false, world_, &obstacles);
            if (phase08Initialized_) {
                terminalMachinery_.checkColliderPushout(
                    playerMover_.state.posX, playerMover_.state.posY, playerMover_.state.posZ,
                    static_cast<double>(GwtsPlayerMover::kCapsuleRadiusM));
            }

            std::vector<WalkablePlatform> platforms;
            if (activeVehicleClass_ == FleetVehicleClass::FERRY_SHIP ||
                activeVehicleClass_ == FleetVehicleClass::CITY_BUS) {
                WalkablePlatform vp{};
                vp.bodyId = 1;
                vp.centerX = playerBody_.pos.x;
                vp.centerY = playerBody_.pos.y - playerBody_.halfExtents.y;
                vp.centerZ = playerBody_.pos.z;
                const Vec3d fwdV = playerBody_.orientation.rotate({1.0, 0.0, 0.0});
                vp.yawRad = std::atan2(-fwdV.z, fwdV.x);
                vp.halfWidthX = static_cast<float>(playerBody_.halfExtents.z);
                vp.halfLengthZ = static_cast<float>(playerBody_.halfExtents.x);
                vp.deckTopOffsetY = (activeVehicleClass_ == FleetVehicleClass::FERRY_SHIP) ? 2.4f : 0.45f;
                platforms.push_back(vp);
            }
            if (phase08Initialized_) {
                maritimeScheduler_.buildWalkableFerryDecks(platforms);
            }
            movingPlatform_.update(playerMover_.state.posX, playerMover_.state.posY, playerMover_.state.posZ,
                                   playerMover_.state.facingYawRad, static_cast<float>(GwtsPlayerMover::kCapsuleRadiusM),
                                   platforms);

            std::vector<MovingVehicleBumper> bumpers;
            if (phase08Initialized_) {
                railScheduler_.appendBumperColliders(bumpers);
                for (int32_t vi = 0; vi < trafficMass_.count; ++vi) {
                    if (trafficMass_.lodTier[vi] != TrafficLodTier::RING0_PHYSICS) continue;
                    MovingVehicleBumper mb{};
                    mb.vehicleId = trafficMass_.vehicleId[vi];
                    mb.centerX = trafficMass_.posX[vi];
                    mb.centerY = trafficMass_.posY[vi] + static_cast<double>(trafficMass_.heightM[vi]) * 0.5;
                    mb.centerZ = trafficMass_.posZ[vi];
                    mb.yawRad = trafficMass_.yawRad[vi];
                    mb.halfWidthX = trafficMass_.halfWidthM[vi];
                    mb.halfHeightY = trafficMass_.heightM[vi] * 0.5f;
                    mb.halfLengthZ = trafficMass_.lengthM[vi] * 0.5f;
                    mb.velX = trafficMass_.velX[vi];
                    mb.velZ = trafficMass_.velZ[vi];
                    bumpers.push_back(mb);
                }
            } else if (ambientTrainInitialized_ && !ambientTrain_.cars.empty()) {
                for (size_t ci = 0; ci < ambientTrain_.cars.size(); ++ci) {
                    const auto& car = ambientTrain_.cars[ci];
                    MovingVehicleBumper mb{};
                    mb.vehicleId = 9000 + static_cast<int32_t>(ci);
                    mb.centerX = car.centerX;
                    mb.centerY = car.centerY + 1.6;
                    mb.centerZ = car.centerZ;
                    mb.yawRad = car.yawRad;
                    mb.halfWidthX = 1.6f;
                    mb.halfHeightY = 1.8f;
                    mb.halfLengthZ = static_cast<float>(car.carLengthM * 0.5);
                    mb.velX = std::cos(car.yawRad) * ambientTrain_.speedMps;
                    mb.velZ = -std::sin(car.yawRad) * ambientTrain_.speedMps;
                    bumpers.push_back(mb);
                }
            }
            depentrateCharacterVsMovingVehicles(
                prevX, prevZ,
                playerMover_.state.posX, playerMover_.state.posY, playerMover_.state.posZ,
                static_cast<float>(GwtsPlayerMover::kCapsuleRadiusM),
                static_cast<float>(GwtsPlayerMover::kCapsuleHeightM), bumpers);

            targetX_ = playerMover_.state.posX;
            targetY_ = playerMover_.state.posY;
            targetZ_ = playerMover_.state.posZ;
            playerYawRad_ = playerMover_.state.facingYawRad;
            speedMps_ = playerMover_.state.horizSpeedMps;
            entryExit_.resetOnFoot(targetX_, targetY_, targetZ_, playerYawRad_);

            GwtsFootIK::solveStandingSlope(targetX_, targetY_, targetZ_, playerYawRad_,
                                           orbitDistM_, world_, playerPoseOverride_);
            handIk_.evaluateNozzleOrHandle(walkaround_.fuel.stage == FuelHoseStage::HOLDING_NOZZLE,
                                           walkaround_.cargo.carryingPallet ? 0.65f : 0.0f,
                                           playerPoseOverride_);

            const FootstepEvent fs = footstepTracker_.update(
                dtSec, playerMover_.state.grounded, playerMover_.state.slidingSlope,
                playerMover_.state.horizSpeedMps, static_cast<float>(playerMover_.state.velY),
                false, playerMover_.state.groundSurface, weatherEngine_.state().wetness);
            if (fs.triggered) {
                audioEngine_.triggerFootstep(fs.surface, fs.intensity01, fs.pitchJitter);
            }

            float fuelF = static_cast<float>(playerFuelLevel01_);
            walkaround_.updateFueling(dtSec, interactBtnHeld_,
                                      playerBody_.pos.x, playerBody_.pos.y - playerBody_.halfExtents.y, playerBody_.pos.z,
                                      fuelF, career_.balanceEur);
            playerFuelLevel01_ = fuelF;
        } else {
            const Vec3d cp = entryExit_.characterWorldPos();
            targetX_ = cp.x;
            targetY_ = cp.y;
            targetZ_ = cp.z;
            speedMps_ = 0.0;
        }
        return;
    }

    doorAnimator_.update(speedMps_, dtSec);

    if (engineStarterCranking_) {
        engineCrankTimer_ -= static_cast<float>(dtSec);
        if (activeVehicleClass_ == FleetVehicleClass::SEMI_TRUCK) {
            truckCtrl_.starterSwitchHeld = true;
        }
        playerPowertrain_.engineRpm = 240.0 + 45.0 * std::sin(engineLoop_.totalSimTimeSec * 28.0);
        if (engineCrankTimer_ <= 0.0f) {
            engineStarterCranking_ = false;
            engineCrankTimer_ = 0.0f;
            engineIgnitionOn_ = true;
            if (activeVehicleClass_ == FleetVehicleClass::SEMI_TRUCK) {
                truckCtrl_.starterSwitchHeld = false;
                truckCtrl_.ignitionStage = TruckIgnitionStage::RUNNING;
            }
            playerPowertrain_.engineRpm = playerPowertrainProf_.idleRpm;
        }
    }
    const bool engOk = engineIgnitionOn_ && !engineStarterCranking_;

    // Non-wheeled / specialized multi-modal dispatches (Train, Ferry Ship, Airplane)
    if (activeVehicleClass_ == FleetVehicleClass::RAIL_TRAIN) {
        if (trainCtrl_.consist.cars.empty()) {
            trainCtrl_.configureOnWorld(world_.railNetwork, 8, 180.0);
        }
        trainCtrl_.stepTrain(world_.railNetwork, engOk ? mappedInput_.throttle01 : 0.0, mappedInput_.brake01, targetX_, targetZ_, dtSec);
        if (engOk) {
            const double targetTrainRpm = 600.0 + std::abs(trainCtrl_.masterNotch) * 180.0;
            playerPowertrain_.engineRpm += (targetTrainRpm - playerPowertrain_.engineRpm) * std::min(1.0, dtSec * 5.0);
        } else if (!engineStarterCranking_) {
            playerPowertrain_.engineRpm = std::max(0.0, playerPowertrain_.engineRpm - 1800.0 * dtSec);
        }
        if (!trainCtrl_.consist.cars.empty()) {
            const auto& loco = trainCtrl_.consist.cars[0];
            playerBody_.pos = {loco.centerX, loco.centerY + playerBody_.halfExtents.y, loco.centerZ};
            playerBody_.orientation = Quatd::fromYawPitchRoll(loco.yawRad, loco.pitchRad, 0.0);
            targetX_ = loco.centerX;
            targetY_ = loco.centerY;
            targetZ_ = loco.centerZ;
            playerYawRad_ = loco.yawRad;
            speedMps_ = std::abs(trainCtrl_.consist.speedMps);
            if (!touchOrbitActive_ && playerHasInteracted_ && manualOrbitCooldownSec_ <= 0.0 && speedMps_ > 1.2) {
                const double camErr = wrapAngleDiff(kPi - playerYawRad_, orbitYawRad_);
                orbitYawRad_ += camErr * std::min(1.0, 1.45 * dtSec);
            }
        }
        return;
    }

    if (activeVehicleClass_ == FleetVehicleClass::FERRY_SHIP) {
        if (!engOk) {
            ferryCtrl_.telegraph = ShipTelegraph::STOP;
        }
        ferryCtrl_.stepShip(
            playerBody_, playerHydroProf_, playerHydro_, world_,
            engineLoop_.totalSimTimeSec,
            engOk ? mappedInput_.throttle01 : 0.0,
            engOk ? mappedInput_.brake01 : 0.0,
            mappedInput_.steerNormalized,
            floatingOrigin_.cameraWorldPos.x, floatingOrigin_.cameraWorldPos.z, dtSec,
            shipCarryingTruck_ ? &shipCarryBackupTruck_ : nullptr
        );
        if (engOk) {
            const double thrFactor = std::max(mappedInput_.throttle01, std::abs(static_cast<int>(ferryCtrl_.telegraph)) * 0.5);
            const double targetShipRpm = 450.0 + std::min(1.0, thrFactor) * 1400.0;
            playerPowertrain_.engineRpm += (targetShipRpm - playerPowertrain_.engineRpm) * std::min(1.0, dtSec * 4.0);
        } else if (!engineStarterCranking_) {
            playerPowertrain_.engineRpm = std::max(0.0, playerPowertrain_.engineRpm - 1600.0 * dtSec);
        }
        targetX_ = playerBody_.pos.x;
        targetY_ = playerBody_.pos.y - playerBody_.halfExtents.y;
        targetZ_ = playerBody_.pos.z;
        const Vec3d shipFwd = playerBody_.orientation.rotate({1.0, 0.0, 0.0});
        playerYawRad_ = std::atan2(-shipFwd.z, shipFwd.x);
        speedMps_ = std::hypot(playerBody_.vel.x, playerBody_.vel.z);
        if (!touchOrbitActive_ && playerHasInteracted_ && manualOrbitCooldownSec_ <= 0.0 && speedMps_ > 1.0) {
            const double camErr = wrapAngleDiff(kPi - playerYawRad_, orbitYawRad_);
            orbitYawRad_ += camErr * std::min(1.0, 1.25 * dtSec);
        }
        return;
    }

    if (activeVehicleClass_ == FleetVehicleClass::AIRPLANE) {
        double yokePitch = 0.0;
        if (touchStickActive_) {
            yokePitch = inputMapper_.settings().invertYAxis ? -rawInput_.joystickY : rawInput_.joystickY; // safe pitch
        } else if (engOk && mappedInput_.throttle01 > 0.65 && planeCtrl_.flightState.airspeedKnots > 115.0) {
            yokePitch = 0.42;
        }
        if (!engOk) {
            planeCtrl_.throttleLever01 = std::max(0.0, planeCtrl_.throttleLever01 - dtSec * 1.2);
        }
        planeCtrl_.stepAirplane(
            playerBody_, world_,
            engOk ? mappedInput_.throttle01 : 0.0, mappedInput_.brake01,
            mappedInput_.steerNormalized, yokePitch, dtSec
        );
        if (planeCtrl_.flightState.weightOnWheels &&
            (planeCtrl_.parkingBrake || mappedInput_.brake01 > 0.15) &&
            std::hypot(playerBody_.vel.x, playerBody_.vel.z) < 0.8 &&
            planeCtrl_.throttleLever01 < 0.15) {
            playerBody_.vel.x = 0.0;
            playerBody_.vel.z = 0.0;
        }
        if (engOk) {
            const double targetPlaneRpm = 950.0 + planeCtrl_.throttleLever01 * 1200.0;
            playerPowertrain_.engineRpm += (targetPlaneRpm - playerPowertrain_.engineRpm) * std::min(1.0, dtSec * 5.0);
        } else if (!engineStarterCranking_) {
            playerPowertrain_.engineRpm = std::max(0.0, playerPowertrain_.engineRpm - 1800.0 * dtSec);
        }
        targetX_ = playerBody_.pos.x;
        targetY_ = playerBody_.pos.y - playerBody_.halfExtents.y;
        targetZ_ = playerBody_.pos.z;
        const Vec3d acFwd = playerBody_.orientation.rotate({1.0, 0.0, 0.0});
        playerYawRad_ = std::atan2(-acFwd.z, acFwd.x);
        speedMps_ = std::hypot(playerBody_.vel.x, playerBody_.vel.z);
        if (!touchOrbitActive_ && playerHasInteracted_ && manualOrbitCooldownSec_ <= 0.0 && speedMps_ > 1.5) {
            const double camErr = wrapAngleDiff(kPi - playerYawRad_, orbitYawRad_);
            orbitYawRad_ += camErr * std::min(1.0, 1.65 * dtSec);
        }
        return;
    }

    // Wheeled Fleet Vehicles (Semi-Truck, Delivery Van, Minivan, Executive Sedan, City Bus, Motorcycle)
    const Vec3d fwdWorld = playerBody_.orientation.rotate({1.0, 0.0, 0.0});
    const double forwardSpeedMps = playerBody_.vel.x * fwdWorld.x + playerBody_.vel.z * fwdWorld.z;
    const double absSpeed = std::abs(forwardSpeedMps);

    if (!touchOrbitActive_ && playerHasInteracted_ && manualOrbitCooldownSec_ <= 0.0 && absSpeed > 1.5) {
        const double camErr = wrapAngleDiff(kPi - playerYawRad_, orbitYawRad_);
        const double followRate = (std::abs(mappedInput_.steerNormalized) > 0.05) ? 2.1 : 1.45;
        orbitYawRad_ += camErr * std::min(1.0, followRate * dtSec);
    }

    // Strict ETS2 separation: Accelerator drives throttle01, Brake pedal strictly applies brake01 (NEVER reverses!)
    double throttle01 = mappedInput_.throttle01;
    double brake01 = mappedInput_.brake01;
    if (brake01 > 0.05) {
        throttle01 *= std::max(0.0, 1.0 - brake01 * 1.4);
    }
    if (!engOk) {
        throttle01 = 0.0;
    }
    double steerCtrl = mappedInput_.steerNormalized; // -1 left .. +1 right
    double escYawDampingNm = 0.0;

    if (activeVehicleClass_ == FleetVehicleClass::SEMI_TRUCK) {
        if (!engOk && !engineStarterCranking_) {
            truckCtrl_.ignitionStage = TruckIgnitionStage::OFF;
            truckCtrl_.cruiseActive = false;
        }
        throttle01 = truckCtrl_.stepSystems(
            throttle01, brake01, steerCtrl, forwardSpeedMps,
            playerPowertrain_, playerBrakes_, FifthWheelState{}, dtSec
        );
    } else if (activeVehicleClass_ == FleetVehicleClass::EXECUTIVE_SEDAN) {
        double adjThrottle = throttle01;
        double adjSteer = steerCtrl;
        carCtrl_.evaluateDrivingAssist(
            throttle01, steerCtrl, forwardSpeedMps, playerBody_.angVel.y, 0.0,
            doorAnimator_, playerPowertrainProf_, adjThrottle, adjSteer, escYawDampingNm
        );
        throttle01 = adjThrottle;
        steerCtrl = adjSteer;
        playerBody_.torqueAccum.y += escYawDampingNm;
    } else if (activeVehicleClass_ == FleetVehicleClass::CITY_BUS) {
        double allowedThr = throttle01;
        const int32_t prevPax = busCtrl_.seatedPassengerCount;
        busCtrl_.stepBusSystems(throttle01, forwardSpeedMps, false, doorAnimator_, playerSuspension_, allowedThr, dtSec);
        if (busCtrl_.seatedPassengerCount != prevPax) {
            syncVehicleMassAndSuspension();
        }
        throttle01 = allowedThr;
    } else if (activeVehicleClass_ == FleetVehicleClass::MOTORCYCLE) {
        motoCtrl_.stepMoto(
            throttle01, brake01, steerCtrl, forwardSpeedMps, playerBody_.angVel.y,
            weatherEngine_.state().rainIntensity, groundHit_.inTunnel, dtSec
        );
    }

    // Class-tuned steering envelope + Ackermann inner/outer geometry + low-speed rear tag-axle assist
    double maxLowSteerRad = 0.66;
    double highSteerFloorRad = 0.24;
    if (activeVehicleClass_ == FleetVehicleClass::SEMI_TRUCK) {
        maxLowSteerRad = 0.68;
        highSteerFloorRad = 0.22;
    } else if (activeVehicleClass_ == FleetVehicleClass::CITY_BUS) {
        maxLowSteerRad = 0.70;
        highSteerFloorRad = 0.22;
    } else if (activeVehicleClass_ == FleetVehicleClass::EXECUTIVE_SEDAN) {
        maxLowSteerRad = 0.64;
        highSteerFloorRad = 0.25;
    } else if (activeVehicleClass_ == FleetVehicleClass::MOTORCYCLE) {
        maxLowSteerRad = 0.62;
        highSteerFloorRad = 0.24;
    }
    const double speedTaper = 1.0 / (1.0 + absSpeed * 0.042);
    const double effMaxSteer = highSteerFloorRad + (maxLowSteerRad - highSteerFloorRad) * speedTaper;
    const double centerSteerRad = std::clamp(-steerCtrl * effMaxSteer, -maxLowSteerRad, maxLowSteerRad);

    double wheelBaseM = 3.2;
    double trackHalfW = 0.9;
    {
        double frontX = 0.0, rearX = 0.0, maxZ = 0.0;
        int fCnt = 0, rCnt = 0;
        for (const auto& sp : playerSuspension_.specs) {
            maxZ = std::max(maxZ, std::abs(sp.localZ));
            if (sp.isSteerable) { frontX += sp.localX; fCnt++; }
            else { rearX += sp.localX; rCnt++; }
        }
        if (fCnt > 0 && rCnt > 0) {
            wheelBaseM = std::max(1.2, (frontX / fCnt) - (rearX / rCnt));
        }
        trackHalfW = maxZ;
    }
    const double absCenterSteer = std::abs(centerSteerRad);
    const double turnRadiusM = (absCenterSteer > 1e-4) ? (wheelBaseM / std::tan(absCenterSteer)) : 1e6;
    const double tagAssistFactor = ((activeVehicleClass_ == FleetVehicleClass::SEMI_TRUCK ||
                                     activeVehicleClass_ == FleetVehicleClass::CITY_BUS) && absSpeed < 14.0)
        ? (-0.16 * (1.0 - absSpeed / 14.0))
        : 0.0;

    // Phase 08 Task 08.06: Ro-Ro Ferry Deck Carry & Stern Ramp Support for Driven Road Vehicles
    bool onFerryDeck = false;
    double ferryDeckTopY = 0.0;
    if (phase08Initialized_) {
        bool foundDeck = false;
        for (const auto& v : maritimeScheduler_.vessels) {
            if (v.kind != MaritimeVesselKind::RORO_FERRY) continue;
            const double vfX = std::cos(v.yawRad);
            const double vfZ = -std::sin(v.yawRad);
            const double vrX = -vfZ;
            const double vrZ = vfX;
            const double dxV = playerBody_.pos.x - v.posX;
            const double dzV = playerBody_.pos.z - v.posZ;
            const double along = dxV * vfX + dzV * vfZ;
            const double lat = dxV * vrX + dzV * vrZ;
            const double halfL = static_cast<double>(v.lengthM) * 0.48;
            const bool insideDeck = (std::abs(along) <= halfL) && (std::abs(lat) <= static_cast<double>(v.halfWidthM) - 0.7);
            const bool onRamp = (v.sternRampOpen01 > 0.6f) && (along < -halfL) && (along >= -(halfL + 14.0)) &&
                                (std::abs(lat) <= static_cast<double>(v.halfWidthM) * 0.72);
            const double baseBottomY = playerBody_.pos.y - playerBody_.halfExtents.y;
            const double candDeckY = v.posY + static_cast<double>(v.deckHeightY);
            if ((insideDeck || onRamp) && baseBottomY >= candDeckY - 1.5 && baseBottomY <= candDeckY + 2.8) {
                foundDeck = true;
                onFerryDeck = true;
                ferryDeckTopY = candDeckY;
                if (insideDeck) {
                    if (attachedFerryVesselId_ == v.vesselId) {
                        const double dYaw = wrapAngleDiff(v.yawRad, prevAttachedFerryYaw_);
                        const double rpx = playerBody_.pos.x - prevAttachedFerryX_;
                        const double rpz = playerBody_.pos.z - prevAttachedFerryZ_;
                        const double cY = std::cos(-dYaw);
                        const double sY = std::sin(-dYaw);
                        playerBody_.pos.x = v.posX + (rpx * cY - rpz * sY);
                        playerBody_.pos.z = v.posZ + (rpx * sY + rpz * cY);
                        if (std::abs(dYaw) > 1e-7) {
                            playerBody_.orientation = (Quatd::fromYawPitchRoll(dYaw, 0.0, 0.0) * playerBody_.orientation).normalized();
                        }
                    }
                    attachedFerryVesselId_ = v.vesselId;
                    prevAttachedFerryX_ = v.posX;
                    prevAttachedFerryZ_ = v.posZ;
                    prevAttachedFerryYaw_ = v.yawRad;
                } else {
                    attachedFerryVesselId_ = -1;
                }
                break;
            }
        }
        if (!foundDeck) {
            attachedFerryVesselId_ = -1;
        }
    }

    // 1. Multi-wheel sphere-cast suspension & zero-sink ground alignment
    playerSuspension_.update(playerBody_, world_, dtSec, weatherEngine_.state().blackIceMask, true);
    if (onFerryDeck) {
        const double totalWheelWeight = playerBody_.mass * RigidBodyWorld::kGravityMps2 /
                                        std::max<size_t>(1, playerSuspension_.states.size());
        for (size_t wi = 0; wi < playerSuspension_.states.size(); ++wi) {
            auto& ws = playerSuspension_.states[wi];
            if (!ws.inContact || ws.groundHitY < ferryDeckTopY) {
                ws.inContact = true;
                ws.groundHitY = ferryDeckTopY;
                ws.surfaceType = SurfaceType::STEEL_DECK;
                ws.tireBottomY = ferryDeckTopY;
                ws.frictionMu = 0.85f;
                const double hubClear = (ws.worldHubY - playerSuspension_.specs[wi].radiusM) - ferryDeckTopY;
                if (hubClear < 0.08) {
                    const double upF = totalWheelWeight * std::clamp(1.0 + (0.04 - hubClear) * 14.0, 0.2, 2.5);
                    playerBody_.applyForceAtWorldPoint({0.0, upF, 0.0}, {ws.worldHubX, ws.groundHitY, ws.worldHubZ});
                }
            }
        }
    }

    double drivenOmegaSum = 0.0;
    int drivenCount = 0;
    bool anyOnBridge = false;
    bool anyInTunnel = false;
    bool anyOnRunway = false;
    bool anyOnRoad = false;
    SurfaceType primarySurf = SurfaceType::ASPHALT_DRY;
    for (size_t i = 0; i < playerSuspension_.specs.size(); ++i) {
        const auto& sp = playerSuspension_.specs[i];
        auto& ws = playerSuspension_.states[i];
        if (sp.isSteerable) {
            if (absCenterSteer > 1e-4 && trackHalfW > 0.25) {
                const bool isLeftWheel = (sp.localZ < 0.0);
                // centerSteerRad > 0 => turning left (toward local -Z), so left wheel is inner
                const bool isInner = (centerSteerRad > 0.0) ? isLeftWheel : !isLeftWheel;
                const double rWheel = isInner
                    ? std::max(0.75, turnRadiusM - trackHalfW)
                    : (turnRadiusM + trackHalfW);
                const double ackAngle = std::atan2(wheelBaseM, rWheel);
                ws.steerAngleRad = (centerSteerRad >= 0.0) ? ackAngle : -ackAngle;
            } else {
                ws.steerAngleRad = centerSteerRad;
            }
        } else if (sp.axlePairIdx == 2 && tagAssistFactor != 0.0) {
            ws.steerAngleRad = centerSteerRad * tagAssistFactor;
        } else {
            ws.steerAngleRad = 0.0;
        }
        if (ws.inContact) {
            primarySurf = ws.surfaceType;
            anyOnBridge = anyOnBridge || ws.onBridge;
            anyInTunnel = anyInTunnel || ws.inTunnel;
            if (ws.surfaceType == SurfaceType::ASPHALT_DRY || ws.surfaceType == SurfaceType::ASPHALT_WET ||
                ws.surfaceType == SurfaceType::CONCRETE || ws.surfaceType == SurfaceType::COBBLESTONE) {
                anyOnRoad = true;
            }
        }
        if (sp.isDriven) {
            drivenOmegaSum += ws.wheelOmegaRadS;
            drivenCount++;
        }
    }
    const double avgDrivenOmega = (drivenCount > 0) ? (drivenOmegaSum / drivenCount) : 0.0;
    if (anyOnRoad && !playerHydro_.inWater && std::abs(playerBody_.pos.x) < 31500.0) {
        lastGoodRoadX_ = playerBody_.pos.x;
        lastGoodRoadZ_ = playerBody_.pos.z;
    }

    // 2. ETS2 Powertrain + Gearbox (grade- & cargo-weight-aware hill climbing)
    const bool engineRunning = engOk && !playerHydro_.engineHydroLocked &&
        (activeVehicleClass_ != FleetVehicleClass::SEMI_TRUCK || truckCtrl_.ignitionStage == TruckIgnitionStage::RUNNING);
    if (engineRunning) {
        PowertrainSystem::update(playerPowertrainProf_, playerPowertrain_,
                                 throttle01, avgDrivenOmega, forwardSpeedMps, dtSec,
                                 fwdWorld.y, playerBody_.mass);
    } else {
        playerPowertrain_.wheelDriveTorqueNm = 0.0;
        playerPowertrain_.engineBrakeTorqueNm = 0.0;
        playerPowertrain_.turboBoostBar = std::max(0.0, playerPowertrain_.turboBoostBar - dtSec * 3.0);
        if (!engineStarterCranking_) {
            playerPowertrain_.engineRpm = std::max(0.0, playerPowertrain_.engineRpm - 1800.0 * dtSec);
        }
    }
    const double effDriveTorqueNm = engineRunning
        ? (playerPowertrain_.wheelDriveTorqueNm * static_cast<double>(playerDamage_.maxPowerMultiplier()))
        : 0.0;
    const double drivePerWheelNm = (drivenCount > 0) ? (effDriveTorqueNm / drivenCount) : 0.0;

    // 3. Pacejka Tire Slip + Strict Brake/ABS/Retarder/Parking + Wheel Dust/Snow Triggers
    bool frameAbs = false;
    float maxDust = 0.0f;
    float maxSnowSpray = 0.0f;
    playerBrakes_.absActive = false;
    const double rollCenterYOffset = playerBody_.halfExtents.y * 0.52;

    for (size_t i = 0; i < playerSuspension_.specs.size(); ++i) {
        const auto& sp = playerSuspension_.specs[i];
        auto& ws = playerSuspension_.states[i];

        const double brakeTq = BrakingSystem::computeWheelOpposingTorqueNm(
            playerBrakes_, sp, ws, brake01, forwardSpeedMps, engineRunning, dtSec, i == 0);
        if (playerBrakes_.absActive) frameAbs = true;

        if (ws.inContact) {
            const double wPsi = ws.steerAngleRad;
            const Vec3d wFwd = playerBody_.orientation.rotate({std::cos(wPsi), 0.0, -std::sin(wPsi)});
            const Vec3d wRgt = playerBody_.orientation.rotate({std::sin(wPsi), 0.0,  std::cos(wPsi)});

            const Vec3d rHub{ws.worldHubX - playerBody_.pos.x, ws.worldHubY - playerBody_.pos.y, ws.worldHubZ - playerBody_.pos.z};
            const Vec3d hubVel{
                playerBody_.vel.x + (playerBody_.angVel.y * rHub.z - playerBody_.angVel.z * rHub.y),
                playerBody_.vel.y + (playerBody_.angVel.z * rHub.x - playerBody_.angVel.x * rHub.z),
                playerBody_.vel.z + (playerBody_.angVel.x * rHub.y - playerBody_.angVel.y * rHub.x)
            };
            const double vLong = hubVel.x * wFwd.x + hubVel.z * wFwd.z;
            const double vLat  = hubVel.x * wRgt.x + hubVel.z * wRgt.z;

            const double axleTorque = (sp.isDriven ? drivePerWheelNm : 0.0) + brakeTq;
            const double groundSyncOmega = vLong / std::max(0.25, sp.radiusM);
            const double wheelInertia = 14.0;
            double nextOmega = ws.wheelOmegaRadS + (axleTorque / wheelInertia) * dtSec;
            nextOmega = nextOmega * 0.35 + groundSyncOmega * 0.65;
            if ((brake01 > 0.05 || playerBrakes_.parkingBrake) && std::abs(vLong) < 0.12 && std::abs(drivePerWheelNm) < 50.0) {
                nextOmega = 0.0;
            }
            ws.wheelOmegaRadS = nextOmega;

            const TireForceResult tf = PacejkaTireModel::evaluateWheel(
                sp, ws, vLong, vLat, weatherEngine_.state().blackIceMask,
                playerBrakes_.parkingBrake || brake01 > 0.25);

            maxDust = std::max(maxDust, tf.dustIntensity);
            maxSnowSpray = std::max(maxSnowSpray, tf.snowSprayIntensity);

            double reqLongForce = (axleTorque / std::max(0.25, sp.radiusM));
            const double maxTractionN = std::max(1.0, ws.normalForceN * static_cast<double>(ws.frictionMu) * 1.15);
            reqLongForce = std::clamp(reqLongForce, -maxTractionN, maxTractionN);

            const Vec3d longWorldForce{wFwd.x * reqLongForce, wFwd.y * reqLongForce, wFwd.z * reqLongForce};
            const Vec3d latWorldForce{wRgt.x * tf.latForceN, wRgt.y * tf.latForceN, wRgt.z * tf.latForceN};
            playerBody_.applyForceAtWorldPoint(longWorldForce, {ws.worldHubX, ws.groundHitY + 0.25, ws.worldHubZ});
            playerBody_.applyForceAtWorldPoint(latWorldForce, {ws.worldHubX, ws.groundHitY + rollCenterYOffset, ws.worldHubZ});
        } else {
            ws.wheelOmegaRadS *= (1.0 - std::min(1.0, dtSec * 3.0));
        }
    }
    playerBrakes_.absActive = frameAbs;
    simWheelDust_ = maxDust;
    simWheelSnowSpray_ = maxSnowSpray;

    // 4. Bridge & Alpine Crosswind Sway Physics (zeroed inside tunnels) + Aerodynamic Drag
    GroundHit envHit = groundHit_;
    envHit.onBridge = anyOnBridge || groundHit_.onBridge;
    envHit.inTunnel = anyInTunnel || groundHit_.inTunnel;
    envHit.onRunwayOrQuay = anyOnRunway || groundHit_.onRunwayOrQuay;
    const bool inUrbanCanyon = (std::abs(playerBody_.pos.x) < 760.0 && std::abs(playerBody_.pos.z) < 760.0 && !envHit.onBridge);
    playerCrosswind_ = CrosswindSystem::evaluateAndApply(
        playerBody_, 26.0, CrosswindSystem::kDefaultCoPHeightM,
        weatherEngine_.state().windX, weatherEngine_.state().windZ,
        weatherEngine_.state().rainIntensity, envHit, inUrbanCanyon,
        engineLoop_.totalSimTimeSec, crosswindsEnabled_);

    const double cdA = (activeVehicleClass_ == FleetVehicleClass::SEMI_TRUCK) ? 4.4 :
                       (activeVehicleClass_ == FleetVehicleClass::CITY_BUS ? 4.2 :
                       (activeVehicleClass_ == FleetVehicleClass::DELIVERY_VAN ? 2.2 :
                       (activeVehicleClass_ == FleetVehicleClass::MINIVAN ? 1.5 :
                       (activeVehicleClass_ == FleetVehicleClass::MOTORCYCLE ? 0.45 : 0.68))));
    const double vHMag = std::hypot(playerBody_.vel.x, playerBody_.vel.z);
    if (vHMag > 0.2) {
        const double dragN = 0.5 * 1.225 * cdA * vHMag;
        playerBody_.forceAccum.x -= playerBody_.vel.x * dragN;
        playerBody_.forceAccum.z -= playerBody_.vel.z * dragN;
    }

    // 5. Buoyancy / Deep River & Ocean Abyss (-250m) Sinking Physics + [Call Tow Recovery]
    if (onFerryDeck) {
        playerHydro_.inWater = false;
        playerHydro_.isSubmergedDeep = false;
        playerHydro_.needsTowRecovery = false;
        playerHydro_.submersionRatio = 0.0;
        playerHydro_.waterDepthM = 0.0;
        playerHydro_.engineHydroLocked = false;
    } else {
        BuoyancySystem::update(playerBody_, playerHydroProf_, playerHydro_, world_,
                               engineLoop_.totalSimTimeSec,
                               floatingOrigin_.cameraWorldPos.x, floatingOrigin_.cameraWorldPos.z, dtSec);
    }

    // 6. Symplectic Euler rigid body integration + anti-pitch/roll stabilizer
    if (!playerBody_.sleeping) {
        playerBody_.vel.x += (playerBody_.forceAccum.x * playerBody_.invMass) * dtSec;
        playerBody_.vel.y += (playerBody_.forceAccum.y * playerBody_.invMass - RigidBodyWorld::kGravityMps2) * dtSec;
        playerBody_.vel.z += (playerBody_.forceAccum.z * playerBody_.invMass) * dtSec;

        playerBody_.vel.x *= std::max(0.0, 1.0 - dtSec * 0.008);
        playerBody_.vel.z *= std::max(0.0, 1.0 - dtSec * 0.008);

        const double spdHoriz = std::hypot(playerBody_.vel.x, playerBody_.vel.z);
        if ((playerBrakes_.parkingBrake || brake01 > 0.08) && spdHoriz < 0.45 && throttle01 < 0.05) {
            playerBody_.vel.x = 0.0;
            playerBody_.vel.z = 0.0;
        }

        double invI[9];
        playerBody_.computeWorldInvInertia(invI);
        playerBody_.angVel.x += (invI[0] * playerBody_.torqueAccum.x + invI[1] * playerBody_.torqueAccum.y + invI[2] * playerBody_.torqueAccum.z) * dtSec;
        playerBody_.angVel.y += (invI[3] * playerBody_.torqueAccum.x + invI[4] * playerBody_.torqueAccum.y + invI[5] * playerBody_.torqueAccum.z) * dtSec;
        playerBody_.angVel.z += (invI[6] * playerBody_.torqueAccum.x + invI[7] * playerBody_.torqueAccum.y + invI[8] * playerBody_.torqueAccum.z) * dtSec;

        // Natural slope alignment via suspension + CoG tip-over / rollover instability beyond critical angle
        const Vec3d upBody = playerBody_.orientation.rotate({0.0, 1.0, 0.0});
        if (upBody.y > 0.72) {
            // Upright operating envelope: damp excess pitch/roll oscillation cleanly so suspension follows road grades & banks
            const double rollPitchDamp = std::max(0.0, 1.0 - dtSec * 4.5);
            playerBody_.angVel.x *= rollPitchDamp;
            playerBody_.angVel.z *= rollPitchDamp;
        } else if (upBody.y > 0.12) {
            // Exceeded CoG rollover stability angle (> ~44 deg): gravity pulls CoG sideways into realistic tip-over
            const double tipSeverity = (0.72 - upBody.y) * 5.2;
            playerBody_.angVel.x += upBody.z * tipSeverity * dtSec;
            playerBody_.angVel.z += (-upBody.x) * tipSeverity * dtSec;
            playerBody_.angVel.x *= std::max(0.0, 1.0 - dtSec * 1.4);
            playerBody_.angVel.z *= std::max(0.0, 1.0 - dtSec * 1.4);
        } else {
            // Fallen on side or roof: heavy surface friction damping (no self-righting bounce)
            const double slideDamp = std::max(0.0, 1.0 - dtSec * 6.5);
            playerBody_.angVel.x *= slideDamp;
            playerBody_.angVel.z *= slideDamp;
            playerBody_.vel.x *= std::max(0.0, 1.0 - dtSec * 2.5);
            playerBody_.vel.z *= std::max(0.0, 1.0 - dtSec * 2.5);
        }
        playerBody_.angVel.y = std::clamp(playerBody_.angVel.y * std::max(0.0, 1.0 - dtSec * 0.16), -1.85, 1.85);

        playerBody_.pos.x = std::clamp(playerBody_.pos.x + playerBody_.vel.x * dtSec, -31800.0, 31800.0);
        playerBody_.pos.y += playerBody_.vel.y * dtSec;
        playerBody_.pos.z = std::clamp(playerBody_.pos.z + playerBody_.vel.z * dtSec, -31800.0, 31800.0);

        const double wx = playerBody_.angVel.x, wy = playerBody_.angVel.y, wz = playerBody_.angVel.z;
        const Quatd q = playerBody_.orientation;
        Quatd nextQ{
            q.x + 0.5 * (wx * q.w + wy * q.z - wz * q.y) * dtSec,
            q.y + 0.5 * (wy * q.w + wz * q.x - wx * q.z) * dtSec,
            q.z + 0.5 * (wz * q.w + wx * q.y - wy * q.x) * dtSec,
            q.w + 0.5 * (-wx * q.x - wy * q.y - wz * q.z) * dtSec
        };
        playerBody_.orientation = nextQ.normalized();

        // Elevated Bridge / Viaduct parapet containment (prevents driving over parapet edges)
        if (anyOnBridge && !playerHydro_.inWater) {
            double bDeckY = 0.0, absLat = 0.0, bHalfW = 14.0, bRx = 0.0, bRz = 1.0, signedLat = 0.0;
            float bNorm[3] = {0.0f, 1.0f, 0.0f};
            if (world_.tunnelBridgeManager.sampleBridgeDeckInfo(
                    playerBody_.pos.x, playerBody_.pos.z, playerBody_.pos.y + 4.0,
                    bDeckY, bNorm, &absLat, &bHalfW, &bRx, &bRz, &signedLat)) {
                const double guardLimit = std::max(2.0, bHalfW - 1.45);
                if (absLat > guardLimit) {
                    const double excess = absLat - guardLimit;
                    const double sign = (signedLat >= 0.0) ? 1.0 : -1.0;
                    playerBody_.pos.x -= bRx * sign * excess;
                    playerBody_.pos.z -= bRz * sign * excess;
                    const double vOut = (playerBody_.vel.x * bRx + playerBody_.vel.z * bRz) * sign;
                    if (vOut > 0.0) {
                        playerBody_.vel.x -= bRx * sign * vOut * 1.15;
                        playerBody_.vel.z -= bRz * sign * vOut * 1.15;
                        if (vOut > 4.5) {
                            MotoAndDamageSystem::registerImpact(playerDamage_, playerBody_.mass * vOut * 0.45, playerBody_.mass);
                        }
                    }
                }
            }
        }

        // Slope-consistent bottom safety clamp (average grounded surface, never max-wheel lifting downhill wheels)
        if (!playerHydro_.inWater) {
            double hitSum = 0.0;
            int hitCnt = 0;
            for (const auto& ws : playerSuspension_.states) {
                if (ws.inContact) {
                    hitSum += ws.groundHitY;
                    hitCnt++;
                }
            }
            GroundHit centerGh{};
            world_.sampleGroundSurface(playerBody_.pos.x, playerBody_.pos.z, playerBody_.pos.y + 3.0, GroundLayerMask::ALL_SOLID, centerGh);
            double supportY = -1e9;
            if (hitCnt > 0) supportY = hitSum / hitCnt;
            if (centerGh.hit) supportY = (supportY > -1e8) ? std::min(supportY, centerGh.hitY) : centerGh.hitY;
            if (onFerryDeck) supportY = (supportY > -1e8) ? std::max(supportY, ferryDeckTopY) : ferryDeckTopY;
            if (supportY > -1e8) {
                const double effHalfH = (upBody.y < 0.35)
                    ? std::max(0.75, playerBody_.halfExtents.z)
                    : (std::abs(upBody.y) * playerBody_.halfExtents.y + 0.12);
                const double minBodyCenterY = supportY + effHalfH - 0.02;
                if (playerBody_.pos.y < minBodyCenterY) {
                    playerBody_.pos.y = minBodyCenterY;
                    if (playerBody_.vel.y < 0.0) playerBody_.vel.y = 0.0;
                }
            }
        }
    }
    playerBody_.forceAccum = {};
    playerBody_.torqueAccum = {};

    // Update Van loose parcel dynamics when applicable
    if (activeVehicleClass_ == FleetVehicleClass::DELIVERY_VAN || activeVehicleClass_ == FleetVehicleClass::MINIVAN) {
        const double longAccel = (forwardSpeedMps - prevSpeedMps_) / std::max(1e-4, dtSec);
        vanCtrl_.stepCargoPhysics(doorAnimator_, longAccel, dtSec);
    }

    // 7. Urban Building / Foliage Trunk / Interactive Barrier collisions + Mechanical Wear
    double pushX = 0.0, pushZ = 0.0;
    const double preCollSpeed = std::hypot(playerBody_.vel.x, playerBody_.vel.z);
    bool hitSolid = false;
    if (urbanBuilder_.checkBuildingCollision(playerBody_.pos.x, playerBody_.pos.y - playerBody_.halfExtents.y, playerBody_.pos.z, 2.2, pushX, pushZ)) {
        playerBody_.pos.x += pushX; playerBody_.pos.z += pushZ;
        playerBody_.vel.x *= 0.25; playerBody_.vel.z *= 0.25;
        hitSolid = true;
    }
    if (foliageSystem_.checkTrunkCollision(playerBody_.pos.x, playerBody_.pos.y - playerBody_.halfExtents.y, playerBody_.pos.z, 1.4, pushX, pushZ)) {
        playerBody_.pos.x += pushX; playerBody_.pos.z += pushZ;
        playerBody_.vel.x *= 0.45; playerBody_.vel.z *= 0.45;
        hitSolid = true;
    }
    if (interactiveProps_.checkBarrierCollision(playerBody_.pos.x, playerBody_.pos.y - playerBody_.halfExtents.y, playerBody_.pos.z, 1.8, pushX, pushZ)) {
        playerBody_.pos.x += pushX; playerBody_.pos.z += pushZ;
        playerBody_.vel.x *= 0.15; playerBody_.vel.z *= 0.15;
        hitSolid = true;
    }
    if (phase08Initialized_) {
        if (terminalMachinery_.checkColliderPushout(playerBody_.pos.x, playerBody_.pos.y - playerBody_.halfExtents.y,
                                                    playerBody_.pos.z, static_cast<double>(playerBody_.halfExtents.z))) {
            playerBody_.vel.x *= 0.20;
            playerBody_.vel.z *= 0.20;
            hitSolid = true;
        }
        // Check Ring0 autonomous AI vehicle OBB collisions & TrafficLaw fault attribution
        for (int32_t vi = 0; vi < trafficMass_.count; ++vi) {
            if (trafficMass_.lodTier[vi] != TrafficLodTier::RING0_PHYSICS || trafficMass_.crashed[vi]) continue;
            const double dxA = playerBody_.pos.x - trafficMass_.posX[vi];
            const double dzA = playerBody_.pos.z - trafficMass_.posZ[vi];
            const double playerR = std::max(1.2, std::min(playerBody_.halfExtents.x, playerBody_.halfExtents.z) * 1.15);
            const double aiR = std::max(0.85, static_cast<double>(trafficMass_.halfWidthM[vi]) * 1.15);
            const double sumR = playerR + aiR + 0.45;
            const double d2 = dxA * dxA + dzA * dzA;
            if (d2 < sumR * sumR && d2 > 1e-6 &&
                std::abs((playerBody_.pos.y - playerBody_.halfExtents.y) - trafficMass_.posY[vi]) < 3.2) {
                const double aFwdX = std::cos(trafficMass_.yawRad[vi]);
                const double aFwdZ = -std::sin(trafficMass_.yawRad[vi]);
                const double along = dxA * aFwdX + dzA * aFwdZ;
                const double lat = -dxA * aFwdZ + dzA * aFwdX;
                const double maxAlong = trafficMass_.lengthM[vi] * 0.5 + playerBody_.halfExtents.x * 0.85;
                const double maxLat = trafficMass_.halfWidthM[vi] + playerBody_.halfExtents.z * 0.85;
                if (std::abs(along) < maxAlong && std::abs(lat) < maxLat) {
                    const double d = std::sqrt(d2);
                    const double nx = dxA / d;
                    const double nz = dzA / d;
                    const double pen = std::min(1.6, sumR - d);
                    playerBody_.pos.x += nx * pen * 0.75;
                    playerBody_.pos.z += nz * pen * 0.75;
                    const double relVx = playerBody_.vel.x - trafficMass_.velX[vi];
                    const double relVz = playerBody_.vel.z - trafficMass_.velZ[vi];
                    const double relClosing = -(relVx * nx + relVz * nz);
                    if (relClosing > 2.2) {
                        trafficLaw_.evaluateCollisionFault(
                            playerBody_.vel.x, playerBody_.vel.z,
                            playerBody_.pos.x, playerBody_.pos.z,
                            trafficMass_.posX[vi], trafficMass_.posZ[vi],
                            trafficMass_.velX[vi], trafficMass_.velZ[vi],
                            &career_.balanceEur);
                        trafficMass_.markCrashed(vi);
                    }
                    playerBody_.vel.x *= 0.35;
                    playerBody_.vel.z *= 0.35;
                    hitSolid = true;
                }
            }
        }
        // Check scheduled continental rail consists bumper collision
        for (const auto& t : railScheduler_.trains) {
            if (t.cars.empty() || t.distanceToPlayerM > 220.0) continue;
            for (const auto& car : t.cars) {
                const double dxT = playerBody_.pos.x - car.centerX;
                const double dzT = playerBody_.pos.z - car.centerZ;
                const double cFwdX = std::cos(car.yawRad);
                const double cFwdZ = -std::sin(car.yawRad);
                const double along = dxT * cFwdX + dzT * cFwdZ;
                const double lat = -dxT * cFwdZ + dzT * cFwdX;
                const double maxAlong = car.carLengthM * 0.5 + playerBody_.halfExtents.x * 0.75;
                const double maxLat = 1.65 + playerBody_.halfExtents.z * 0.85;
                if (std::abs(along) < maxAlong && std::abs(lat) < maxLat &&
                    std::abs((playerBody_.pos.y - playerBody_.halfExtents.y) - car.centerY) < 3.5) {
                    const double sLat = (lat >= 0.0) ? 1.0 : -1.0;
                    const double nX = -cFwdZ * sLat;
                    const double nZ = cFwdX * sLat;
                    playerBody_.pos.x += nX * (maxLat - std::abs(lat) + 0.15);
                    playerBody_.pos.z += nZ * (maxLat - std::abs(lat) + 0.15);
                    playerBody_.vel.x *= 0.25;
                    playerBody_.vel.z *= 0.25;
                    hitSolid = true;
                    break;
                }
            }
        }
    }
    if (hitSolid && preCollSpeed > 4.0) {
        const double jImpulse = playerBody_.mass * preCollSpeed * 0.75;
        MotoAndDamageSystem::registerImpact(playerDamage_, jImpulse, playerBody_.mass);
    }

    // Hard ground safety net beneath chassis
    double minTireGroundY = 0.0;
    int groundedWheels = 0;
    for (const auto& ws : playerSuspension_.states) {
        if (ws.inContact) {
            minTireGroundY += ws.tireBottomY;
            groundedWheels++;
        }
    }
    if (groundedWheels > 0) {
        targetY_ = minTireGroundY / groundedWheels;
    } else {
        targetY_ = playerBody_.pos.y - playerBody_.halfExtents.y;
    }

    targetX_ = playerBody_.pos.x;
    targetZ_ = playerBody_.pos.z;
    const Vec3d finalFwd = playerBody_.orientation.rotate({1.0, 0.0, 0.0});
    playerYawRad_ = std::atan2(-finalFwd.z, finalFwd.x);
    speedMps_ = std::hypot(playerBody_.vel.x, playerBody_.vel.z);
    if (walkaround_.fuel.stage == FuelHoseStage::PLUGGED_IN || walkaround_.fuel.stage == FuelHoseStage::PUMPING) {
        float fuelF = static_cast<float>(playerFuelLevel01_);
        walkaround_.updateFueling(dtSec, false, playerBody_.pos.x, playerBody_.pos.y - playerBody_.halfExtents.y, playerBody_.pos.z,
                                  fuelF, career_.balanceEur);
        playerFuelLevel01_ = fuelF;
    }
    (void)primarySurf;
}

} // namespace gwts
