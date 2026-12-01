#pragma once

#include "gwts_sky_atmosphere.hpp"
#include "gwts_world.hpp"
#include <GLES3/gl3.h>
#include <array>
#include <cstdint>
#include <vector>

namespace gwts {

// GWTS-SkyBounce GI v2: L2 Spherical Harmonics (SH9) + 16x4x16 3D Irradiance Probe Volume
class SkyBounceGiSystem {
public:
    static constexpr int kProbeX = 16;
    static constexpr int kProbeY = 4;
    static constexpr int kProbeZ = 16;
    static constexpr float kVolumeHalfSpanXZ = 900.0f;
    static constexpr float kVolumeMinY = -20.0f;
    static constexpr float kVolumeSpanY = 540.0f;

    SkyBounceGiSystem();
    ~SkyBounceGiSystem();

    void init();
    void release();

    // Updates L2 SH9 coefficients from SkyAtmosphereLut + ground albedo bounce
    void updateSh9FromSky(const SkyAtmosphereLut& skyLut, const float groundAlbedo[3]);

    // Updates sparse 3D irradiance probe volume around camera sector (tunnel/bridge/urban probes)
    void updateProbeVolume(double camX, double camZ, const ContinentalTerrainWorld& world, bool lightsOn);
    void bindProbeVolume(GLuint textureUnit) const;

    // Evaluates diffuse irradiance from SH9 along world normal (zero temporal ghosting)
    void evaluateSh9Irradiance(float nx, float ny, float nz, float outRgb[3]) const;

    // CPU sampling of local 3D probe color/multiplier at world pos
    void sampleProbeAt(double wx, double wy, double wz, float outRgba[4]) const;

    const std::array<std::array<float, 3>, 9>& sh9Coeffs() const { return sh9_; }
    float volumeOriginX() const { return volOriginX_; }
    float volumeOriginZ() const { return volOriginZ_; }
    GLuint probeTex3dId() const { return probeTex3dId_; }

private:
    std::array<std::array<float, 3>, 9> sh9_{};
    GLuint probeTex3dId_ = 0;
    std::vector<uint8_t> probeRgba_; // 16 * 4 * 16 * 4 bytes = 4 KB!
    float volOriginX_ = -900.0f;
    float volOriginZ_ = -900.0f;
    double lastBuildCamX_ = 1e9;
    double lastBuildCamZ_ = 1e9;
    bool lastLightsOn_ = false;
};

} // namespace gwts
