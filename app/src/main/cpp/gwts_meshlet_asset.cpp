#include "gwts_meshlet_asset.hpp"
#include <algorithm>
#include <cmath>
#include <cstring>

namespace gwts {

size_t MeshletAsset::totalTriangles() const {
    size_t tris = 0;
    for (const auto& m : meshlets) tris += m.triangleCount;
    return tris;
}

void MeshletAsset::sampleImpostorAngles(float viewDirX, float viewDirZ, int& outAngleIndex, float& outBlendFrac) const {
    const float angleRad = std::atan2(viewDirX, viewDirZ);
    float normAngle = angleRad / (2.0f * 3.14159265f);
    if (normAngle < 0.0f) normAngle += 1.0f;
    const float sector = normAngle * 8.0f;
    outAngleIndex = static_cast<int>(std::floor(sector)) % 8;
    outBlendFrac = sector - std::floor(sector);
}

void MeshletAsset::buildFromTriangles(const float* vertices, size_t vertCount, const uint32_t* inds, size_t indexCount) {
    meshlets.clear();
    packedVertices.assign(vertices, vertices + vertCount * 8);
    indices.assign(inds, inds + indexCount);

    if (packedVertices.empty() || indices.empty()) return;

    // Compute overall bounds
    boundingBoxMin[0] = boundingBoxMin[1] = boundingBoxMin[2] = 1e9f;
    boundingBoxMax[0] = boundingBoxMax[1] = boundingBoxMax[2] = -1e9f;
    for (size_t v = 0; v < vertCount; ++v) {
        for (int i = 0; i < 3; ++i) {
            boundingBoxMin[i] = std::min(boundingBoxMin[i], vertices[v * 8 + i]);
            boundingBoxMax[i] = std::max(boundingBoxMax[i], vertices[v * 8 + i]);
        }
    }
    const float cx = 0.5f * (boundingBoxMin[0] + boundingBoxMax[0]);
    const float cy = 0.5f * (boundingBoxMin[1] + boundingBoxMax[1]);
    const float cz = 0.5f * (boundingBoxMin[2] + boundingBoxMax[2]);
    float maxR2 = 0.0f;
    for (size_t v = 0; v < vertCount; ++v) {
        const float dx = vertices[v * 8 + 0] - cx;
        const float dy = vertices[v * 8 + 1] - cy;
        const float dz = vertices[v * 8 + 2] - cz;
        maxR2 = std::max(maxR2, dx * dx + dy * dy + dz * dz);
    }
    boundingSphereRadius = std::sqrt(maxR2);

    // Setup impostor defaults
    impostor.centerElevation = cy;
    impostor.billboardHalfWidth = std::max(boundingBoxMax[0] - boundingBoxMin[0], boundingBoxMax[2] - boundingBoxMin[2]) * 0.5f;
    impostor.billboardHeight = (boundingBoxMax[1] - boundingBoxMin[1]);
    for (int a = 0; a < 8; ++a) {
        impostor.uvOffsets[a][0] = (a % 4) * 0.25f;
        impostor.uvOffsets[a][1] = (a / 4) * 0.50f;
        impostor.uvOffsets[a][2] = 0.25f;
        impostor.uvOffsets[a][3] = 0.50f;
    }

    // Partition triangles into meshlets of <= 64 triangles
    const size_t totalTris = indexCount / 3;
    const size_t meshletCount = (totalTris + kMaxTrianglesPerMeshlet - 1) / kMaxTrianglesPerMeshlet;

    for (size_t m = 0; m < meshletCount; ++m) {
        const size_t triStart = m * kMaxTrianglesPerMeshlet;
        const size_t triEnd = std::min(triStart + kMaxTrianglesPerMeshlet, totalTris);
        const size_t triCount = triEnd - triStart;

        GwtMeshlet meshlet{};
        meshlet.indexOffset = static_cast<uint32_t>(triStart * 3);
        meshlet.triangleCount = static_cast<uint32_t>(triCount);

        // Find min/max vertex used
        uint32_t minV = UINT32_MAX, maxV = 0;
        float mcx = 0.0f, mcy = 0.0f, mcz = 0.0f;
        float avgNx = 0.0f, avgNy = 0.0f, avgNz = 0.0f;

        for (size_t i = meshlet.indexOffset; i < meshlet.indexOffset + triCount * 3; ++i) {
            const uint32_t vi = indices[i];
            minV = std::min(minV, vi);
            maxV = std::max(maxV, vi);
            mcx += vertices[vi * 8 + 0];
            mcy += vertices[vi * 8 + 1];
            mcz += vertices[vi * 8 + 2];
            avgNx += vertices[vi * 8 + 3];
            avgNy += vertices[vi * 8 + 4];
            avgNz += vertices[vi * 8 + 5];
        }

        const float invCount = 1.0f / (triCount * 3);
        mcx *= invCount; mcy *= invCount; mcz *= invCount;
        meshlet.sphereCenter[0] = mcx;
        meshlet.sphereCenter[1] = mcy;
        meshlet.sphereCenter[2] = mcz;

        float r2 = 0.0f;
        for (size_t i = meshlet.indexOffset; i < meshlet.indexOffset + triCount * 3; ++i) {
            const uint32_t vi = indices[i];
            const float dx = vertices[vi * 8 + 0] - mcx;
            const float dy = vertices[vi * 8 + 1] - mcy;
            const float dz = vertices[vi * 8 + 2] - mcz;
            r2 = std::max(r2, dx * dx + dy * dy + dz * dz);
        }
        meshlet.sphereRadius = std::sqrt(r2);

        // Cone axis
        const float nlen = std::sqrt(avgNx * avgNx + avgNy * avgNy + avgNz * avgNz);
        if (nlen > 1e-5f) {
            meshlet.coneAxis[0] = avgNx / nlen;
            meshlet.coneAxis[1] = avgNy / nlen;
            meshlet.coneAxis[2] = avgNz / nlen;
        } else {
            meshlet.coneAxis[0] = 0.0f; meshlet.coneAxis[1] = 1.0f; meshlet.coneAxis[2] = 0.0f;
        }

        float minCos = 1.0f;
        for (size_t i = meshlet.indexOffset; i < meshlet.indexOffset + triCount * 3; i += 3) {
            const uint32_t vi = indices[i];
            const float dot = vertices[vi * 8 + 3] * meshlet.coneAxis[0] +
                              vertices[vi * 8 + 4] * meshlet.coneAxis[1] +
                              vertices[vi * 8 + 5] * meshlet.coneAxis[2];
            minCos = std::min(minCos, dot);
        }
        meshlet.coneCutoff = std::clamp(minCos, -1.0f, 1.0f);

        meshlet.vertexOffset = minV;
        meshlet.vertexCount = (maxV >= minV) ? (maxV - minV + 1) : 0;
        meshlets.push_back(meshlet);
    }
}

bool MeshletAsset::saveToMemory(std::vector<uint8_t>& outData) const {
    const size_t headerSize = 4 * sizeof(uint32_t) + sizeof(OctahedralImpostor) + 7 * sizeof(float);
    const size_t meshletsSize = meshlets.size() * sizeof(GwtMeshlet);
    const size_t vertSize = packedVertices.size() * sizeof(float);
    const size_t indSize = indices.size() * sizeof(uint32_t);

    outData.resize(headerSize + meshletsSize + vertSize + indSize);
    uint8_t* ptr = outData.data();

    // Header
    const uint32_t header[4] = {
        kMagic,
        kVersion,
        static_cast<uint32_t>(meshlets.size()),
        static_cast<uint32_t>(packedVertices.size() / 8)
    };
    std::memcpy(ptr, header, sizeof(header)); ptr += sizeof(header);
    std::memcpy(ptr, &impostor, sizeof(OctahedralImpostor)); ptr += sizeof(OctahedralImpostor);

    float bounds[7] = {
        boundingBoxMin[0], boundingBoxMin[1], boundingBoxMin[2],
        boundingBoxMax[0], boundingBoxMax[1], boundingBoxMax[2],
        boundingSphereRadius
    };
    std::memcpy(ptr, bounds, sizeof(bounds)); ptr += sizeof(bounds);

    // Meshlets
    std::memcpy(ptr, meshlets.data(), meshletsSize); ptr += meshletsSize;

    // Vertices
    std::memcpy(ptr, packedVertices.data(), vertSize); ptr += vertSize;

    // Indices
    std::memcpy(ptr, indices.data(), indSize);

    return true;
}

bool MeshletAsset::loadFromMemory(const uint8_t* data, size_t size) {
    if (!data || size < 64) return false;

    const uint32_t* header = reinterpret_cast<const uint32_t*>(data);
    if (header[0] != kMagic || header[1] != kVersion) return false;

    const uint32_t mCount = header[2];
    const uint32_t vCount = header[3];

    const uint8_t* ptr = data + 16;
    std::memcpy(&impostor, ptr, sizeof(OctahedralImpostor)); ptr += sizeof(OctahedralImpostor);

    const float* bounds = reinterpret_cast<const float*>(ptr);
    boundingBoxMin[0] = bounds[0]; boundingBoxMin[1] = bounds[1]; boundingBoxMin[2] = bounds[2];
    boundingBoxMax[0] = bounds[3]; boundingBoxMax[1] = bounds[4]; boundingBoxMax[2] = bounds[5];
    boundingSphereRadius = bounds[6];
    ptr += 7 * sizeof(float);

    meshlets.resize(mCount);
    std::memcpy(meshlets.data(), ptr, mCount * sizeof(GwtMeshlet)); ptr += mCount * sizeof(GwtMeshlet);

    packedVertices.resize(vCount * 8);
    std::memcpy(packedVertices.data(), ptr, vCount * 8 * sizeof(float)); ptr += vCount * 8 * sizeof(float);

    const size_t remBytes = (data + size) - ptr;
    const size_t indCount = remBytes / sizeof(uint32_t);
    indices.resize(indCount);
    std::memcpy(indices.data(), ptr, indCount * sizeof(uint32_t));

    return true;
}

} // namespace gwts
