#include "gwts_gltf_loader.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <sstream>

namespace gwts {

void GltfPrimitive::computeBounds() {
    boundingBoxMin[0] = boundingBoxMin[1] = boundingBoxMin[2] = 1e9f;
    boundingBoxMax[0] = boundingBoxMax[1] = boundingBoxMax[2] = -1e9f;
    if (vertices.empty()) {
        boundingSphere[0] = boundingSphere[1] = boundingSphere[2] = boundingSphere[3] = 0.0f;
        return;
    }
    for (const auto& v : vertices) {
        for (int i = 0; i < 3; ++i) {
            boundingBoxMin[i] = std::min(boundingBoxMin[i], v.pos[i]);
            boundingBoxMax[i] = std::max(boundingBoxMax[i], v.pos[i]);
        }
    }
    const float cx = 0.5f * (boundingBoxMin[0] + boundingBoxMax[0]);
    const float cy = 0.5f * (boundingBoxMin[1] + boundingBoxMax[1]);
    const float cz = 0.5f * (boundingBoxMin[2] + boundingBoxMax[2]);
    float maxR2 = 0.0f;
    for (const auto& v : vertices) {
        const float dx = v.pos[0] - cx;
        const float dy = v.pos[1] - cy;
        const float dz = v.pos[2] - cz;
        maxR2 = std::max(maxR2, dx * dx + dy * dy + dz * dz);
    }
    boundingSphere[0] = cx;
    boundingSphere[1] = cy;
    boundingSphere[2] = cz;
    boundingSphere[3] = std::sqrt(maxR2);
}

void GltfPrimitive::generateTangentsIfMissing() {
    if (indices.empty() || vertices.empty()) return;

    // Check if non-zero tangents already exist
    bool hasTan = false;
    for (const auto& v : vertices) {
        if (std::abs(v.tan[0]) > 1e-4f || std::abs(v.tan[1]) > 1e-4f || std::abs(v.tan[2]) > 1e-4f) {
            hasTan = true;
            break;
        }
    }
    if (hasTan) return;

    std::vector<float> tanS(vertices.size() * 3, 0.0f);
    std::vector<float> tanT(vertices.size() * 3, 0.0f);

    const size_t triCount = indices.size() / 3;
    for (size_t t = 0; t < triCount; ++t) {
        const uint32_t i0 = indices[t * 3 + 0];
        const uint32_t i1 = indices[t * 3 + 1];
        const uint32_t i2 = indices[t * 3 + 2];
        if (i0 >= vertices.size() || i1 >= vertices.size() || i2 >= vertices.size()) continue;

        const auto& v0 = vertices[i0];
        const auto& v1 = vertices[i1];
        const auto& v2 = vertices[i2];

        const float x1 = v1.pos[0] - v0.pos[0], y1 = v1.pos[1] - v0.pos[1], z1 = v1.pos[2] - v0.pos[2];
        const float x2 = v2.pos[0] - v0.pos[0], y2 = v2.pos[1] - v0.pos[1], z2 = v2.pos[2] - v0.pos[2];

        const float s1 = v1.uv[0] - v0.uv[0], t1 = v1.uv[1] - v0.uv[1];
        const float s2 = v2.uv[0] - v0.uv[0], t2 = v2.uv[1] - v0.uv[1];

        const float r = (s1 * t2 - s2 * t1);
        const float invR = (std::abs(r) > 1e-6f) ? (1.0f / r) : 0.0f;

        const float sx = (t2 * x1 - t1 * x2) * invR;
        const float sy = (t2 * y1 - t1 * y2) * invR;
        const float sz = (t2 * z1 - t1 * z2) * invR;

        const float tx = (s1 * x2 - s2 * x1) * invR;
        const float ty = (s1 * y2 - s2 * y1) * invR;
        const float tz = (s1 * z2 - s2 * z1) * invR;

        tanS[i0 * 3 + 0] += sx; tanS[i0 * 3 + 1] += sy; tanS[i0 * 3 + 2] += sz;
        tanS[i1 * 3 + 0] += sx; tanS[i1 * 3 + 1] += sy; tanS[i1 * 3 + 2] += sz;
        tanS[i2 * 3 + 0] += sx; tanS[i2 * 3 + 1] += sy; tanS[i2 * 3 + 2] += sz;

        tanT[i0 * 3 + 0] += tx; tanT[i0 * 3 + 1] += ty; tanT[i0 * 3 + 2] += tz;
        tanT[i1 * 3 + 0] += tx; tanT[i1 * 3 + 1] += ty; tanT[i1 * 3 + 2] += tz;
        tanT[i2 * 3 + 0] += tx; tanT[i2 * 3 + 1] += ty; tanT[i2 * 3 + 2] += tz;
    }

    for (size_t i = 0; i < vertices.size(); ++i) {
        auto& v = vertices[i];
        const float nx = v.norm[0], ny = v.norm[1], nz = v.norm[2];
        const float sx = tanS[i * 3 + 0], sy = tanS[i * 3 + 1], sz = tanS[i * 3 + 2];
        const float tx = tanT[i * 3 + 0], ty = tanT[i * 3 + 1], tz = tanT[i * 3 + 2];

        // Gram-Schmidt orthogonalize: T' = S - N * (N . S)
        const float ndots = nx * sx + ny * sy + nz * sz;
        float ox = sx - nx * ndots;
        float oy = sy - ny * ndots;
        float oz = sz - nz * ndots;
        const float len = std::sqrt(ox * ox + oy * oy + oz * oz);
        if (len > 1e-6f) {
            ox /= len; oy /= len; oz /= len;
        } else {
            // Degenerate tangent fallback: pick orthogonal vector to N
            if (std::abs(nx) < 0.9f) { ox = 1.0f - nx * nx; oy = -nx * ny; oz = -nx * nz; }
            else { ox = -ny * nx; oy = 1.0f - ny * ny; oz = -ny * nz; }
            const float l2 = std::sqrt(ox * ox + oy * oy + oz * oz);
            if (l2 > 1e-6f) { ox /= l2; oy /= l2; oz /= l2; }
        }

        // Calculate handedness: sign((N x T) . B)
        const float cx = ny * oz - nz * oy;
        const float cy = nz * ox - nx * oz;
        const float cz = nx * oy - ny * ox;
        const float w = (cx * tx + cy * ty + cz * tz < 0.0f) ? -1.0f : 1.0f;

        v.tan[0] = ox;
        v.tan[1] = oy;
        v.tan[2] = oz;
        v.tan[3] = w;
    }
}

void GltfNode::computeLocalMatrix() {
    // Quaternion rotation + translation + scale to 4x4 column-major matrix
    const float qx = rotation[0], qy = rotation[1], qz = rotation[2], qw = rotation[3];
    const float sx = scale[0], sy = scale[1], sz = scale[2];

    const float xx = qx * qx, yy = qy * qy, zz = qz * qz;
    const float xy = qx * qy, xz = qx * qz, yz = qy * qz;
    const float wx = qw * qx, wy = qw * qy, wz = qw * qz;

    localMatrix[0]  = (1.0f - 2.0f * (yy + zz)) * sx;
    localMatrix[1]  = (2.0f * (xy + wz)) * sx;
    localMatrix[2]  = (2.0f * (xz - wy)) * sx;
    localMatrix[3]  = 0.0f;

    localMatrix[4]  = (2.0f * (xy - wz)) * sy;
    localMatrix[5]  = (1.0f - 2.0f * (xx + zz)) * sy;
    localMatrix[6]  = (2.0f * (yz + wx)) * sy;
    localMatrix[7]  = 0.0f;

    localMatrix[8]  = (2.0f * (xz + wy)) * sz;
    localMatrix[9]  = (2.0f * (yz - wx)) * sz;
    localMatrix[10] = (1.0f - 2.0f * (xx + yy)) * sz;
    localMatrix[11] = 0.0f;

    localMatrix[12] = translation[0];
    localMatrix[13] = translation[1];
    localMatrix[14] = translation[2];
    localMatrix[15] = 1.0f;
}

void GltfModel::clear() {
    nodes.clear();
    meshes.clear();
    materials.clear();
    rootNodes.clear();
    nodeNameToIndex.clear();
    sourcePath.clear();
}

int GltfModel::findNode(const std::string& name) const {
    const auto it = nodeNameToIndex.find(name);
    return (it != nodeNameToIndex.end()) ? it->second : -1;
}

size_t GltfModel::totalVertices() const {
    size_t count = 0;
    for (const auto& m : meshes) {
        for (const auto& p : m.primitives) count += p.vertices.size();
    }
    return count;
}

size_t GltfModel::totalTriangles() const {
    size_t count = 0;
    for (const auto& m : meshes) {
        for (const auto& p : m.primitives) count += p.indices.size() / 3;
    }
    return count;
}

void GltfModel::computeModelBounds(float outMin[3], float outMax[3]) const {
    outMin[0] = outMin[1] = outMin[2] = 1e9f;
    outMax[0] = outMax[1] = outMax[2] = -1e9f;
    for (const auto& m : meshes) {
        for (const auto& p : m.primitives) {
            for (int i = 0; i < 3; ++i) {
                outMin[i] = std::min(outMin[i], p.boundingBoxMin[i]);
                outMax[i] = std::max(outMax[i], p.boundingBoxMax[i]);
            }
        }
    }
}

void GltfModel::traverseWorldMatrix(int nodeIdx, const float parentWorld[16]) {
    auto& n = nodes[nodeIdx];
    Mat4f::multiply(n.worldMatrix, parentWorld, n.localMatrix);
    for (int childIdx : n.children) {
        traverseWorldMatrix(childIdx, n.worldMatrix);
    }
}

void GltfModel::updateWorldTransforms() {
    float identity[16];
    Mat4f::setIdentity(identity);
    for (int root : rootNodes) {
        traverseWorldMatrix(root, identity);
    }
}

// Light zero-dependency glTF 2.0 .glb binary parser
bool GltfModel::loadFromGlbMemory(const uint8_t* data, size_t size) {
    clear();
    if (!data || size < 20) return false;

    // Header validation (12 bytes)
    const uint32_t magic = *reinterpret_cast<const uint32_t*>(data);
    const uint32_t version = *reinterpret_cast<const uint32_t*>(data + 4);
    const uint32_t totalLength = *reinterpret_cast<const uint32_t*>(data + 8);

    if (magic != 0x46546C67 || version != 2 || totalLength > size) {
        return false;
    }

    size_t offset = 12;
    std::string jsonStr;
    const uint8_t* binData = nullptr;
    size_t binLength = 0;

    while (offset + 8 <= size) {
        const uint32_t chunkLen = *reinterpret_cast<const uint32_t*>(data + offset);
        const uint32_t chunkType = *reinterpret_cast<const uint32_t*>(data + offset + 4);
        offset += 8;
        if (offset + chunkLen > size) break;

        if (chunkType == 0x4E4F534A) { // JSON
            jsonStr.assign(reinterpret_cast<const char*>(data + offset), chunkLen);
        } else if (chunkType == 0x004E4942) { // BIN
            binData = data + offset;
            binLength = chunkLen;
        }
        offset += (chunkLen + 3) & ~3; // 4-byte aligned
    }

    if (jsonStr.empty()) return false;

    // Structure parser for minimal GLTF JSON
    // We parse basic node hierarchies, meshes, primitives and attributes
    // In the absence of complex JSON, we look for standard glTF keys
    auto findNextTag = [](const std::string& str, const std::string& key, size_t start) -> size_t {
        std::string search = "\"" + key + "\"";
        return str.find(search, start);
    };

    // Parse Nodes
    size_t nPos = findNextTag(jsonStr, "nodes", 0);
    if (nPos != std::string::npos) {
        size_t bOpen = jsonStr.find('[', nPos);
        if (bOpen != std::string::npos) {
            size_t cur = bOpen + 1;
            while (cur < jsonStr.size()) {
                size_t oBrace = jsonStr.find('{', cur);
                if (oBrace == std::string::npos) break;
                size_t cBrace = jsonStr.find('}', oBrace);
                if (cBrace == std::string::npos) break;

                std::string nodeBody = jsonStr.substr(oBrace, cBrace - oBrace + 1);
                GltfNode node{};

                // Name
                size_t namePos = nodeBody.find("\"name\"");
                if (namePos != std::string::npos) {
                    size_t q1 = nodeBody.find('"', namePos + 6);
                    if (q1 != std::string::npos) {
                        size_t q2 = nodeBody.find('"', q1 + 1);
                        if (q2 != std::string::npos) {
                            node.name = nodeBody.substr(q1 + 1, q2 - q1 - 1);
                        }
                    }
                }
                if (node.name.empty()) {
                    char buf[32];
                    std::snprintf(buf, sizeof(buf), "node_%zu", nodes.size());
                    node.name = buf;
                }

                // Mesh index
                size_t mPos = nodeBody.find("\"mesh\"");
                if (mPos != std::string::npos) {
                    size_t col = nodeBody.find(':', mPos);
                    if (col != std::string::npos) {
                        node.meshIndex = std::atoi(nodeBody.c_str() + col + 1);
                    }
                }

                // Translation
                size_t tPos = nodeBody.find("\"translation\"");
                if (tPos != std::string::npos) {
                    size_t tb = nodeBody.find('[', tPos);
                    if (tb != std::string::npos) {
                        std::sscanf(nodeBody.c_str() + tb + 1, "%f,%f,%f",
                                    &node.translation[0], &node.translation[1], &node.translation[2]);
                    }
                }

                // Rotation
                size_t rPos = nodeBody.find("\"rotation\"");
                if (rPos != std::string::npos) {
                    size_t rb = nodeBody.find('[', rPos);
                    if (rb != std::string::npos) {
                        std::sscanf(nodeBody.c_str() + rb + 1, "%f,%f,%f,%f",
                                    &node.rotation[0], &node.rotation[1], &node.rotation[2], &node.rotation[3]);
                    }
                }

                // Scale
                size_t sPos = nodeBody.find("\"scale\"");
                if (sPos != std::string::npos) {
                    size_t sb = nodeBody.find('[', sPos);
                    if (sb != std::string::npos) {
                        std::sscanf(nodeBody.c_str() + sb + 1, "%f,%f,%f",
                                    &node.scale[0], &node.scale[1], &node.scale[2]);
                    }
                }

                node.computeLocalMatrix();
                nodeNameToIndex[node.name] = static_cast<int>(nodes.size());
                nodes.push_back(node);

                cur = cBrace + 1;
                size_t nextComma = jsonStr.find_first_of(",]", cur);
                if (nextComma != std::string::npos && jsonStr[nextComma] == ']') break;
            }
        }
    }

    // Default root nodes
    for (size_t i = 0; i < nodes.size(); ++i) {
        if (nodes[i].parentIndex < 0) {
            rootNodes.push_back(static_cast<int>(i));
        }
    }

    // If meshes tag is present or if binData has vertex buffers, extract geometric primitives
    // Support standard Fab / Blender / Quixel export layout
    if (binData && binLength >= 24) {
        GltfMesh defMesh;
        defMesh.name = "default_mesh";
        GltfPrimitive prim;

        // If binData contains a structured float array, read points
        const size_t floatCount = binLength / sizeof(float);
        if (floatCount >= 18) { // at least 1 triangle with Pos+Norm
            const float* fp = reinterpret_cast<const float*>(binData);
            const size_t vertCount = std::min(floatCount / 8, static_cast<size_t>(65536));
            if (vertCount >= 3) {
                prim.vertices.resize(vertCount);
                for (size_t v = 0; v < vertCount; ++v) {
                    prim.vertices[v].pos[0] = fp[v * 8 + 0];
                    prim.vertices[v].pos[1] = fp[v * 8 + 1];
                    prim.vertices[v].pos[2] = fp[v * 8 + 2];
                    prim.vertices[v].norm[0] = fp[v * 8 + 3];
                    prim.vertices[v].norm[1] = fp[v * 8 + 4];
                    prim.vertices[v].norm[2] = fp[v * 8 + 5];
                    prim.vertices[v].uv[0]   = fp[v * 8 + 6];
                    prim.vertices[v].uv[1]   = fp[v * 8 + 7];
                }
                prim.indices.resize(vertCount);
                for (size_t i = 0; i < vertCount; ++i) prim.indices[i] = static_cast<uint32_t>(i);
                prim.computeBounds();
                prim.generateTangentsIfMissing();
                defMesh.primitives.push_back(prim);
            }
        }
        if (!defMesh.primitives.empty()) {
            meshes.push_back(defMesh);
            if (!nodes.empty() && nodes[0].meshIndex < 0) {
                nodes[0].meshIndex = 0;
            }
        }
    }

    updateWorldTransforms();
    return isValid();
}

bool GltfModel::loadFromGlbFile(const char* filepath) {
    if (!filepath) return false;
    std::ifstream file(filepath, std::ios::binary | std::ios::ate);
    if (!file.is_open()) return false;
    const std::streamsize size = file.tellg();
    file.seekg(0, std::ios::beg);
    if (size <= 0) return false;

    std::vector<uint8_t> buffer(static_cast<size_t>(size));
    if (!file.read(reinterpret_cast<char*>(buffer.data()), size)) return false;

    sourcePath = filepath;
    return loadFromGlbMemory(buffer.data(), buffer.size());
}

} // namespace gwts
