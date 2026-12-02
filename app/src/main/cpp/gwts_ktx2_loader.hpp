#pragma once

#include <cstdint>
#include <string>
#include <unordered_map>
#include <vector>
#include <GLES3/gl3.h>

namespace gwts {

struct Ktx2Header {
    uint8_t identifier[12];
    uint32_t vkFormat;
    uint32_t typeSize;
    uint32_t pixelWidth;
    uint32_t pixelHeight;
    uint32_t pixelDepth;
    uint32_t layerCount;
    uint32_t faceCount;
    uint32_t levelCount;
    uint32_t supercompressionScheme;
};

struct Ktx2Level {
    uint64_t byteOffset;
    uint64_t byteLength;
    uint64_t uncompressedByteLength;
};

class Ktx2Texture {
public:
    uint32_t width = 0;
    uint32_t height = 0;
    uint32_t levels = 1;
    GLenum glInternalFormat = GL_RGBA8;
    bool isCompressed = false;
    size_t totalGpuBytes = 0;
    GLuint textureId = 0;
    std::string path;

    Ktx2Texture() = default;
    ~Ktx2Texture();

    bool loadFromMemory(const uint8_t* data, size_t size);
    bool loadFromFile(const char* filepath);
    void uploadToGpu();
    void release();

    bool isValid() const { return width > 0 && height > 0; }
};

class Ktx2Streamer {
public:
    static constexpr size_t kMaxVramBudgetBytes = 280 * 1024 * 1024; // 280 MB strict budget

    static Ktx2Streamer& instance() {
        static Ktx2Streamer s;
        return s;
    }

    void registerTexture(const std::string& key, size_t bytes);
    void unregisterTexture(const std::string& key);
    void resetBudget();
    size_t currentVramUsage() const { return currentVramBytes_; }
    bool isWithinBudget() const { return currentVramBytes_ <= kMaxVramBudgetBytes; }

private:
    size_t currentVramBytes_ = 0;
    std::unordered_map<std::string, size_t> trackedBytes_;
};

} // namespace gwts
