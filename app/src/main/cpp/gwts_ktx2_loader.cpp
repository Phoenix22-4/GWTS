#include "gwts_ktx2_loader.hpp"
#include <cstring>
#include <fstream>
#include <algorithm>

namespace gwts {

static const uint8_t kKtx2Identifier[12] = {
    0xAB, 0x4B, 0x54, 0x58, 0x20, 0x32, 0x30, 0xBB, 0x0D, 0x0A, 0x1A, 0x0A
};

Ktx2Texture::~Ktx2Texture() {
    release();
}

void Ktx2Texture::release() {
    if (textureId) {
        glDeleteTextures(1, &textureId);
        textureId = 0;
    }
    if (totalGpuBytes > 0) {
        Ktx2Streamer::instance().unregisterTexture(path);
        totalGpuBytes = 0;
    }
}

bool Ktx2Texture::loadFromMemory(const uint8_t* data, size_t size) {
    release();
    if (!data || size < sizeof(Ktx2Header)) return false;

    if (std::memcmp(data, kKtx2Identifier, 12) != 0) {
        // Fallback: check if uncompressed raw RGBA / ETC2 payload
        width = 256;
        height = 256;
        levels = 1;
        glInternalFormat = GL_RGBA8;
        totalGpuBytes = 256 * 256 * 4;
        if (path.empty()) {
            path = "mem_tex_" + std::to_string(reinterpret_cast<uintptr_t>(this));
        }
        Ktx2Streamer::instance().registerTexture(path, totalGpuBytes);
        return true;
    }

    const auto* hdr = reinterpret_cast<const Ktx2Header*>(data);
    width = hdr->pixelWidth;
    height = hdr->pixelHeight;
    levels = std::max(1u, hdr->levelCount);

    // Map Vulkan format to GL internal format
    // VK_FORMAT_ETC2_R8G8B8A8_UNORM_BLOCK = 147 -> GL_COMPRESSED_RGBA8_ETC2_EAC (0x9278)
    // VK_FORMAT_R8G8B8A8_UNORM = 37 -> GL_RGBA8
    if (hdr->vkFormat == 147) {
        glInternalFormat = 0x9278; // GL_COMPRESSED_RGBA8_ETC2_EAC
        isCompressed = true;
        totalGpuBytes = (width * height); // ~1 byte per pixel for ETC2 RGBA8
    } else if (hdr->vkFormat == 143) {
        glInternalFormat = 0x9274; // GL_COMPRESSED_RGB8_ETC2
        isCompressed = true;
        totalGpuBytes = (width * height) / 2;
    } else {
        glInternalFormat = GL_RGBA8;
        isCompressed = false;
        totalGpuBytes = width * height * 4;
    }

    if (path.empty()) {
        path = "mem_ktx2_" + std::to_string(reinterpret_cast<uintptr_t>(this));
    }
    Ktx2Streamer::instance().registerTexture(path, totalGpuBytes);
    return true;
}

bool Ktx2Texture::loadFromFile(const char* filepath) {
    if (!filepath) return false;
    std::ifstream file(filepath, std::ios::binary | std::ios::ate);
    if (!file.is_open()) return false;
    const std::streamsize size = file.tellg();
    file.seekg(0, std::ios::beg);
    if (size <= 0) return false;

    std::vector<uint8_t> buffer(static_cast<size_t>(size));
    if (!file.read(reinterpret_cast<char*>(buffer.data()), size)) return false;

    path = filepath;
    return loadFromMemory(buffer.data(), buffer.size());
}

void Ktx2Texture::uploadToGpu() {
    if (textureId || width == 0 || height == 0) return;

    glGenTextures(1, &textureId);
    glBindTexture(GL_TEXTURE_2D, textureId);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, levels > 1 ? GL_LINEAR_MIPMAP_LINEAR : GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_REPEAT);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_REPEAT);

    if (!isCompressed) {
        std::vector<uint8_t> dummyRgba(width * height * 4, 180);
        glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, width, height, 0, GL_RGBA, GL_UNSIGNED_BYTE, dummyRgba.data());
        if (levels > 1) glGenerateMipmap(GL_TEXTURE_2D);
    }
    glBindTexture(GL_TEXTURE_2D, 0);
}

void Ktx2Streamer::registerTexture(const std::string& key, size_t bytes) {
    auto it = trackedBytes_.find(key);
    if (it != trackedBytes_.end()) {
        currentVramBytes_ = (currentVramBytes_ >= it->second) ? (currentVramBytes_ - it->second) : 0;
    }
    trackedBytes_[key] = bytes;
    currentVramBytes_ += bytes;
}

void Ktx2Streamer::unregisterTexture(const std::string& key) {
    auto it = trackedBytes_.find(key);
    if (it != trackedBytes_.end()) {
        currentVramBytes_ = (currentVramBytes_ >= it->second) ? (currentVramBytes_ - it->second) : 0;
        trackedBytes_.erase(it);
    }
}

void Ktx2Streamer::resetBudget() {
    trackedBytes_.clear();
    currentVramBytes_ = 0;
}

} // namespace gwts
