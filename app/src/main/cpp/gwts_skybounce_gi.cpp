#include "gwts_skybounce_gi.hpp"
#include "gwts_math.hpp"
#include <algorithm>
#include <cmath>

namespace gwts {

SkyBounceGiSystem::SkyBounceGiSystem() {
    probeRgba_.resize(kProbeX * kProbeY * kProbeZ * 4, 255);
}

SkyBounceGiSystem::~SkyBounceGiSystem() {
    release();
}

void SkyBounceGiSystem::init() {
    release();
    glGenTextures(1, &probeTex3dId_);
    glBindTexture(GL_TEXTURE_3D, probeTex3dId_);
    glTexImage3D(GL_TEXTURE_3D, 0, GL_RGBA8, kProbeX, kProbeY, kProbeZ, 0,
                 GL_RGBA, GL_UNSIGNED_BYTE, probeRgba_.data());
    glTexParameteri(GL_TEXTURE_3D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_3D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_3D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_3D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_3D, GL_TEXTURE_WRAP_R, GL_CLAMP_TO_EDGE);
    glBindTexture(GL_TEXTURE_3D, 0);
    lastBuildCamX_ = 1e9;
}

void SkyBounceGiSystem::release() {
    if (probeTex3dId_) {
        glDeleteTextures(1, &probeTex3dId_);
        probeTex3dId_ = 0;
    }
}

void SkyBounceGiSystem::updateSh9FromSky(const SkyAtmosphereLut& skyLut, const float groundAlbedo[3]) {
    for (auto& c : sh9_) c = {0.0f, 0.0f, 0.0f};

    // Equidistant hemisphere-to-sphere quadrature (32 azimuth x 16 elevation)
    constexpr int kAz = 24;
    constexpr int kEl = 12;
    const float dOmega = (4.0f * static_cast<float>(kPi)) / static_cast<float>(kAz * kEl);

    // SH basis constants
    constexpr float c0 = 0.28209479f;
    constexpr float c1 = 0.48860251f;
    constexpr float c2 = 1.09254843f;
    constexpr float c3 = 0.31539157f;
    constexpr float c4 = 0.54627422f;

    // Cosine lobe convolution (Ramamoorthi & Hanrahan 2001): A0 = pi, A1 = 2pi/3, A2 = pi/4
    float zenith[3] = {0.18f, 0.36f, 0.68f};
    const float upRay[3] = {0.0f, 1.0f, 0.0f};
    skyLut.sampleSkyView(upRay, zenith);

    for (int ie = 0; ie < kEl; ++ie) {
        const float u = (static_cast<float>(ie) + 0.5f) / static_cast<float>(kEl);
        const float y = 1.0f - 2.0f * u; // [-1 .. +1]
        const float rXZ = std::sqrt(std::max(0.0f, 1.0f - y * y));

        for (int ia = 0; ia < kAz; ++ia) {
            const float phi = (static_cast<float>(ia) / static_cast<float>(kAz)) * 2.0f * static_cast<float>(kPi);
            const float x = rXZ * std::cos(phi);
            const float z = rXZ * std::sin(phi);

            float rad[3];
            if (y >= -0.02f) {
                const float dir[3] = {x, std::max(0.0f, y), z};
                skyLut.sampleSkyView(dir, rad);
            } else {
                // Ground bounce proportional to groundAlbedo * upper-hemisphere irradiance
                rad[0] = groundAlbedo[0] * (0.28f + 0.38f * zenith[0]);
                rad[1] = groundAlbedo[1] * (0.28f + 0.38f * zenith[1]);
                rad[2] = groundAlbedo[2] * (0.28f + 0.38f * zenith[2]);
            }

            const float Y[9] = {
                c0,
                c1 * y,
                c1 * z,
                c1 * x,
                c2 * x * y,
                c2 * y * z,
                c3 * (3.0f * z * z - 1.0f),
                c2 * x * z,
                c4 * (x * x - y * y)
            };
            const float conv[9] = {1.0f, 0.6667f, 0.6667f, 0.6667f, 0.25f, 0.25f, 0.25f, 0.25f, 0.25f};

            for (int b = 0; b < 9; ++b) {
                const float w = Y[b] * conv[b] * dOmega;
                sh9_[b][0] += rad[0] * w;
                sh9_[b][1] += rad[1] * w;
                sh9_[b][2] += rad[2] * w;
            }
        }
    }
}

void SkyBounceGiSystem::evaluateSh9Irradiance(float nx, float ny, float nz, float outRgb[3]) const {
    constexpr float c0 = 0.28209479f;
    constexpr float c1 = 0.48860251f;
    constexpr float c2 = 1.09254843f;
    constexpr float c3 = 0.31539157f;
    constexpr float c4 = 0.54627422f;

    const float Y[9] = {
        c0,
        c1 * ny,
        c1 * nz,
        c1 * nx,
        c2 * nx * ny,
        c2 * ny * nz,
        c3 * (3.0f * nz * nz - 1.0f),
        c2 * nx * nz,
        c4 * (nx * nx - ny * ny)
    };
    float r = 0.0f, g = 0.0f, b = 0.0f;
    for (int i = 0; i < 9; ++i) {
        r += sh9_[i][0] * Y[i];
        g += sh9_[i][1] * Y[i];
        b += sh9_[i][2] * Y[i];
    }
    outRgb[0] = std::max(0.02f, r);
    outRgb[1] = std::max(0.02f, g);
    outRgb[2] = std::max(0.03f, b);
}

void SkyBounceGiSystem::updateProbeVolume(double camX, double camZ,
                                          const ContinentalTerrainWorld& world, bool lightsOn) {
    const double dx = camX - lastBuildCamX_;
    const double dz = camZ - lastBuildCamZ_;
    if (dx * dx + dz * dz < 140.0 * 140.0 && lightsOn == lastLightsOn_) {
        return;
    }
    lastBuildCamX_ = camX;
    lastBuildCamZ_ = camZ;
    lastLightsOn_ = lightsOn;

    // Snap grid to 120m sector increments to prevent probe shimmering
    const float snap = (2.0f * kVolumeHalfSpanXZ) / static_cast<float>(kProbeX);
    volOriginX_ = std::floor((static_cast<float>(camX) - kVolumeHalfSpanXZ) / snap) * snap;
    volOriginZ_ = std::floor((static_cast<float>(camZ) - kVolumeHalfSpanXZ) / snap) * snap;

    const float stepXZ = (2.0f * kVolumeHalfSpanXZ) / static_cast<float>(kProbeX - 1);
    const float stepY = kVolumeSpanY / static_cast<float>(kProbeY - 1);

    for (int pz = 0; pz < kProbeZ; ++pz) {
        const double wz = volOriginZ_ + pz * stepXZ;
        for (int py = 0; py < kProbeY; ++py) {
            const double wy = kVolumeMinY + py * stepY;
            for (int px = 0; px < kProbeX; ++px) {
                const double wx = volOriginX_ + px * stepXZ;

                // Default outdoor neutral-blue bounce (R=0.50, G=0.50, B=0.50, skyVis=1.0)
                float bounceR = 0.50f;
                float bounceG = 0.50f;
                float bounceB = 0.50f;
                float skyVis = 1.0f;

                bool inTunnelCell = false;
                for (const auto& t : world.tunnelBridgeManager.tunnels) {
                    const double rx = wx - t.startX, rz = wz - t.startZ;
                    const double along = rx * t.dirX + rz * t.dirZ;
                    if (along < -stepXZ * 0.5 || along > t.lengthM + stepXZ * 0.5) continue;
                    const double lateral = std::abs(rx * (-t.dirZ) + rz * t.dirX);
                    if (lateral > t.halfWidthM + stepXZ * 0.55) continue;
                    const double frac = std::clamp(along / t.lengthM, 0.0, 1.0);
                    const double deckY = t.startY + (t.endY - t.startY) * frac;
                    if (std::abs(wy - (deckY + 4.0)) <= stepY * 0.85) {
                        bounceR = 0.94f;
                        bounceG = 0.62f;
                        bounceB = 0.28f;
                        skyVis = 0.22f;
                        inTunnelCell = true;
                        break;
                    }
                }

                if (!inTunnelCell) {
                    bool underBridgeCell = false;
                    for (const auto& b : world.tunnelBridgeManager.bridges) {
                        const double rx = wx - b.startX, rz = wz - b.startZ;
                        const double along = rx * b.dirX + rz * b.dirZ;
                        if (along < -stepXZ * 0.5 || along > b.lengthM + stepXZ * 0.5) continue;
                        const double lateral = std::abs(rx * (-b.dirZ) + rz * b.dirX);
                        if (lateral > b.halfWidthM + stepXZ * 0.55) continue;
                        const double frac = std::clamp(along / b.lengthM, 0.0, 1.0);
                        const double deckY = b.startY + (b.endY - b.startY) * frac;
                        if (wy < deckY - 0.5) {
                            bounceR = 0.32f;
                            bounceG = 0.40f;
                            bounceB = 0.54f;
                            skyVis = 0.38f;
                            underBridgeCell = true;
                            break;
                        }
                    }

                    if (!underBridgeCell && std::abs(wx) < 950.0 && std::abs(wz) < 950.0 && wy < 45.0) {
                        // Urban canyon warm concrete/neon bounce at night
                        bounceR = lightsOn ? 0.62f : 0.54f;
                        bounceG = lightsOn ? 0.56f : 0.52f;
                        bounceB = lightsOn ? 0.48f : 0.52f;
                        skyVis = 0.78f;
                    }
                }

                const size_t idx = (static_cast<size_t>((pz * kProbeY + py) * kProbeX + px)) * 4;
                probeRgba_[idx + 0] = static_cast<uint8_t>(std::clamp(bounceR * 255.0f, 0.0f, 255.0f));
                probeRgba_[idx + 1] = static_cast<uint8_t>(std::clamp(bounceG * 255.0f, 0.0f, 255.0f));
                probeRgba_[idx + 2] = static_cast<uint8_t>(std::clamp(bounceB * 255.0f, 0.0f, 255.0f));
                probeRgba_[idx + 3] = static_cast<uint8_t>(std::clamp(skyVis * 255.0f, 0.0f, 255.0f));
            }
        }
    }

    if (probeTex3dId_) {
        glBindTexture(GL_TEXTURE_3D, probeTex3dId_);
        glTexSubImage3D(GL_TEXTURE_3D, 0, 0, 0, 0, kProbeX, kProbeY, kProbeZ,
                        GL_RGBA, GL_UNSIGNED_BYTE, probeRgba_.data());
        glBindTexture(GL_TEXTURE_3D, 0);
    }
}

void SkyBounceGiSystem::bindProbeVolume(GLuint textureUnit) const {
    if (!probeTex3dId_) return;
    glActiveTexture(GL_TEXTURE0 + textureUnit);
    glBindTexture(GL_TEXTURE_3D, probeTex3dId_);
}

void SkyBounceGiSystem::sampleProbeAt(double wx, double wy, double wz, float outRgba[4]) const {
    const float u = std::clamp((static_cast<float>(wx) - volOriginX_) / (2.0f * kVolumeHalfSpanXZ), 0.0f, 1.0f);
    const float v = std::clamp((static_cast<float>(wy) - kVolumeMinY) / kVolumeSpanY, 0.0f, 1.0f);
    const float w = std::clamp((static_cast<float>(wz) - volOriginZ_) / (2.0f * kVolumeHalfSpanXZ), 0.0f, 1.0f);
    const int ix = std::clamp(static_cast<int>(u * (kProbeX - 1) + 0.5f), 0, kProbeX - 1);
    const int iy = std::clamp(static_cast<int>(v * (kProbeY - 1) + 0.5f), 0, kProbeY - 1);
    const int iz = std::clamp(static_cast<int>(w * (kProbeZ - 1) + 0.5f), 0, kProbeZ - 1);
    const size_t idx = (static_cast<size_t>((iz * kProbeY + iy) * kProbeX + ix)) * 4;
    outRgba[0] = probeRgba_[idx + 0] / 255.0f;
    outRgba[1] = probeRgba_[idx + 1] / 255.0f;
    outRgba[2] = probeRgba_[idx + 2] / 255.0f;
    outRgba[3] = probeRgba_[idx + 3] / 255.0f;
}

} // namespace gwts
