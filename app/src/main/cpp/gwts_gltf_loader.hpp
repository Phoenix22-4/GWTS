#pragma once

#include "gwts_math.hpp"
#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

namespace gwts {

struct GltfMaterial {
    std::string name;
    float baseColorFactor[4] = {1.0f, 1.0f, 1.0f, 1.0f};
    float metallicFactor = 1.0f;
    float roughnessFactor = 1.0f;
    float emissiveFactor[3] = {0.0f, 0.0f, 0.0f};
    int baseColorTexIndex = -1;
    int normalTexIndex = -1;
    int metallicRoughnessTexIndex = -1;
    bool doubleSided = false;
};

struct GltfVertex {
    float pos[3] = {0.0f, 0.0f, 0.0f};
    float norm[3] = {0.0f, 1.0f, 0.0f};
    float tan[4] = {1.0f, 0.0f, 0.0f, 1.0f}; // xyz = tangent, w = handedness (+1 or -1)
    float uv[2] = {0.0f, 0.0f};
    uint16_t joints[4] = {0, 0, 0, 0};
    float weights[4] = {1.0f, 0.0f, 0.0f, 0.0f};
};

struct GltfPrimitive {
    std::vector<GltfVertex> vertices;
    std::vector<uint32_t> indices;
    int materialIndex = -1;
    float boundingBoxMin[3] = {1e9f, 1e9f, 1e9f};
    float boundingBoxMax[3] = {-1e9f, -1e9f, -1e9f};
    float boundingSphere[4] = {0.0f, 0.0f, 0.0f, 0.0f}; // xyz = center, w = radius

    void computeBounds();
    void generateTangentsIfMissing();
};

struct GltfMesh {
    std::string name;
    std::vector<GltfPrimitive> primitives;
};

struct GltfNode {
    std::string name;
    int meshIndex = -1;
    float translation[3] = {0.0f, 0.0f, 0.0f};
    float rotation[4] = {0.0f, 0.0f, 0.0f, 1.0f}; // x, y, z, w quaternion
    float scale[3] = {1.0f, 1.0f, 1.0f};
    float localMatrix[16]{};
    float worldMatrix[16]{};
    std::vector<int> children;
    int parentIndex = -1;

    void computeLocalMatrix();
};

class GltfModel {
public:
    std::string sourcePath;
    std::vector<GltfNode> nodes;
    std::vector<GltfMesh> meshes;
    std::vector<GltfMaterial> materials;
    std::vector<int> rootNodes;
    std::unordered_map<std::string, int> nodeNameToIndex;

    bool loadFromGlbMemory(const uint8_t* data, size_t size);
    bool loadFromGlbFile(const char* filepath);
    void clear();

    bool isValid() const { return !nodes.empty() || !meshes.empty(); }
    int findNode(const std::string& name) const;
    void updateWorldTransforms();

    // Aggregated stats
    size_t totalVertices() const;
    size_t totalTriangles() const;
    void computeModelBounds(float outMin[3], float outMax[3]) const;

private:
    void traverseWorldMatrix(int nodeIdx, const float parentWorld[16]);
};

} // namespace gwts
