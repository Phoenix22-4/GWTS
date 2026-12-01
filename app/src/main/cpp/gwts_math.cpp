#include "gwts_math.hpp"
#include <cstring>

namespace gwts {

void Mat4f::setIdentity(float* m) {
    std::memset(m, 0, sizeof(float) * 16);
    m[0] = 1.0f; m[5] = 1.0f; m[10] = 1.0f; m[15] = 1.0f;
}

void Mat4f::multiply(float* out, const float* a, const float* b) {
    float tmp[16];
    for (int col = 0; col < 4; ++col) {
        const int c4 = col * 4;
        for (int row = 0; row < 4; ++row) {
            tmp[c4 + row] =
                a[row]      * b[c4 + 0] +
                a[4 + row]  * b[c4 + 1] +
                a[8 + row]  * b[c4 + 2] +
                a[12 + row] * b[c4 + 3];
        }
    }
    std::memcpy(out, tmp, sizeof(tmp));
}

void Mat4f::setPerspective(float* out, float fovYDeg, float aspect, float nearZ, float farZ) {
    const float f = 1.0f / std::tan(fovYDeg * static_cast<float>(kPi) / 360.0f);
    const float rangeInv = 1.0f / (nearZ - farZ);
    std::memset(out, 0, sizeof(float) * 16);
    out[0] = f / aspect;
    out[5] = f;
    out[10] = (nearZ + farZ) * rangeInv;
    out[11] = -1.0f;
    out[14] = (2.0f * nearZ * farZ) * rangeInv;
}

void Mat4f::setLookAtOrigin(float* out, float lookX, float lookY, float lookZ) {
    float fx = lookX, fy = lookY, fz = lookZ;
    float fLen = std::sqrt(fx * fx + fy * fy + fz * fz);
    if (fLen < 1e-6f) { fx = 0.0f; fy = 0.0f; fz = -1.0f; fLen = 1.0f; }
    fx /= fLen; fy /= fLen; fz /= fLen;

    // right = normalize(f x up(0,1,0)) = (-fz, 0, fx)
    float rx = -fz, ry = 0.0f, rz = fx;
    float rLen = std::sqrt(rx * rx + rz * rz);
    if (rLen < 1e-5f) { rx = 1.0f; ry = 0.0f; rz = 0.0f; }
    else { rx /= rLen; rz /= rLen; }

    // up = r x f
    const float ux = ry * fz - rz * fy;
    const float uy = rz * fx - rx * fz;
    const float uz = rx * fy - ry * fx;

    out[0] = rx;  out[4] = ry;  out[8]  = rz;  out[12] = 0.0f;
    out[1] = ux;  out[5] = uy;  out[9]  = uz;  out[13] = 0.0f;
    out[2] = -fx; out[6] = -fy; out[10] = -fz; out[14] = 0.0f;
    out[3] = 0.0f; out[7] = 0.0f; out[11] = 0.0f; out[15] = 1.0f;
}

void Mat4f::buildTRS(float* out, float tx, float ty, float tz,
                     float yawRad, float pitchRad, float rollRad,
                     float sx, float sy, float sz) {
    const float cy = std::cos(yawRad), syaw = std::sin(yawRad);
    const float cp = std::cos(pitchRad), sp = std::sin(pitchRad);
    const float cr = std::cos(rollRad), sr = std::sin(rollRad);

    out[0]  = (cy * cr + syaw * sp * sr) * sx;
    out[1]  = (cp * sr) * sx;
    out[2]  = (-syaw * cr + cy * sp * sr) * sx;
    out[3]  = 0.0f;

    out[4]  = (-cy * sr + syaw * sp * cr) * sy;
    out[5]  = (cp * cr) * sy;
    out[6]  = (syaw * sr + cy * sp * cr) * sy;
    out[7]  = 0.0f;

    out[8]  = (syaw * cp) * sz;
    out[9]  = (-sp) * sz;
    out[10] = (cy * cp) * sz;
    out[11] = 0.0f;

    out[12] = tx;
    out[13] = ty;
    out[14] = tz;
    out[15] = 1.0f;
}

bool FloatingOrigin::updateCamera(double wx, double wy, double wz) {
    cameraWorldPos.set(wx, wy, wz);
    const int32_t newTileX = static_cast<int32_t>(std::floor(wx / kTileSnapM));
    const int32_t newTileZ = static_cast<int32_t>(std::floor(wz / kTileSnapM));
    const bool shifted = (newTileX != originTileX || newTileZ != originTileZ);
    originTileX = newTileX;
    originTileZ = newTileZ;
    return shifted;
}

void FloatingOrigin::toRenderSpace(const Vec3d& worldPos, float* out3) const {
    out3[0] = static_cast<float>(worldPos.x - cameraWorldPos.x);
    out3[1] = static_cast<float>(worldPos.y - cameraWorldPos.y);
    out3[2] = static_cast<float>(worldPos.z - cameraWorldPos.z);
}

void FloatingOrigin::buildRelativeModelMatrix(const TransformD& t, float* out16) const {
    const float rx = static_cast<float>(t.position.x - cameraWorldPos.x);
    const float ry = static_cast<float>(t.position.y - cameraWorldPos.y);
    const float rz = static_cast<float>(t.position.z - cameraWorldPos.z);
    Mat4f::buildTRS(out16, rx, ry, rz, t.yawRad, t.pitchRad, t.rollRad, t.scaleX, t.scaleY, t.scaleZ);
}

void EngineLoop::configure(int targetHz, int substeps) {
    fixedDt = 1.0 / static_cast<double>(std::max(15, targetHz));
    maxSubsteps = std::max(1, substeps);
}

void EngineLoop::pause() { isPaused = true; }

void EngineLoop::resume(int64_t nowNanos) {
    isPaused = false;
    accumulatorSec = 0.0;
    lastFrameNanos = nowNanos;
}

namespace WorldNoise {
double hash2(int32_t ix, int32_t iz) {
    uint32_t n = static_cast<uint32_t>(ix) * 374761393u + static_cast<uint32_t>(iz) * 668265263u;
    n = (n ^ (n >> 13)) * 1274126177u;
    n = n ^ (n >> 16);
    return static_cast<double>(n & 0x7fffffffu) / 2147483647.0;
}

double valueNoise2D(double x, double z) {
    const int32_t ix = static_cast<int32_t>(std::floor(x));
    const int32_t iz = static_cast<int32_t>(std::floor(z));
    const double fx = x - ix;
    const double fz = z - iz;
    const double ux = fx * fx * (3.0 - 2.0 * fx);
    const double uz = fz * fz * (3.0 - 2.0 * fz);
    const double n00 = hash2(ix, iz);
    const double n10 = hash2(ix + 1, iz);
    const double n01 = hash2(ix, iz + 1);
    const double n11 = hash2(ix + 1, iz + 1);
    const double nx0 = n00 + (n10 - n00) * ux;
    const double nx1 = n01 + (n11 - n01) * ux;
    return nx0 + (nx1 - nx0) * uz;
}

double fbm(double x, double z, int octaves) {
    double sum = 0.0, amp = 0.5, freq = 1.0, norm = 0.0;
    for (int i = 0; i < octaves; ++i) {
        sum += valueNoise2D(x * freq, z * freq) * amp;
        norm += amp;
        amp *= 0.5;
        freq *= 2.03;
    }
    return norm > 0.0 ? sum / norm : 0.0;
}

double ridgedFbm(double x, double z, int octaves) {
    double sum = 0.0, amp = 0.5, freq = 1.0, norm = 0.0;
    for (int i = 0; i < octaves; ++i) {
        const double n = valueNoise2D(x * freq, z * freq) * 2.0 - 1.0;
        const double ridge = 1.0 - std::abs(n);
        sum += ridge * ridge * amp;
        norm += amp;
        amp *= 0.5;
        freq *= 2.11;
    }
    return norm > 0.0 ? sum / norm : 0.0;
}
} // namespace WorldNoise

} // namespace gwts
