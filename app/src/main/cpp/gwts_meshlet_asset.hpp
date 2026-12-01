#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace gwts {

struct GwtMeshlet {
    float sphereCenter[3] = {0.0f, 0.0f, 0.0f};
    float sphereRadius = 1.0f;
    float coneAxis[3] = {0.0f, 1.0f, 0.0f};
    float coneCutoff = 0.0f; // cos(halfAngle)
    uint32_t vertexOffset = 0;
    uint32_t vertexCount = 0;
    uint32_t indexOffset = 0;
    uint32_t triangleCount = 0; // <= 64 triangles
};

struct OctahedralImpostor {
    // 8 viewing angles around horizontal plane (every 45 degrees)
    float uvOffsets[8][4]; // uOffset, vOffset, uScale, vScale
    float centerElevation = 0.0f;
    float billboardHalfWidth = 2.0f;
    float billboardHeight = 5.0f;
};

class MeshletAsset {
public:
    static constexpr uint32_t kMagic = 0x4757544D; // "GWTM"
    static constexpr uint32_t kVersion = 1;
    static constexpr uint32_t kMaxTrianglesPerMeshlet = 64;

    std::string assetId;
    std::vector<GwtMeshlet> meshlets;
    std::vector<float> packedVertices; // 8 floats per vert: pos(3), norm(3), uv(2)
    std::vector<uint32_t> indices;
    OctahedralImpostor impostor{};
    float boundingBoxMin[3] = {-1.0f, -1.0f, -1.0f};
    float boundingBoxMax[3] = {1.0f, 1.0f, 1.0f};
    float boundingSphereRadius = 1.414f;

    bool loadFromMemory(const uint8_t* data, size_t size);
    bool saveToMemory(std::vector<uint8_t>& outData) const;
    void buildFromTriangles(const float* vertices, size_t vertCount, const uint32_t* indices, size_t indexCount);

    size_t meshletCount() const { return meshlets.size(); }
    size_t totalTriangles() const;

    // Evaluates octahedral impostor UV coordinates for a view angle
    void sampleImpostorAngles(float viewDirX, float viewDirZ, int& outAngleIndex, float& outBlendFrac) const;
};

} // namespace gwts
