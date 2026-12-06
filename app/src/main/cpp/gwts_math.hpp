#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace gwts {

constexpr double kPi = 3.14159265358979323846;

struct Vec3d {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;

    void set(double nx, double ny, double nz) {
        x = nx; y = ny; z = nz;
    }
};

struct Vec3f {
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;
};

struct TransformD {
    Vec3d position;
    float yawRad = 0.0f;
    float pitchRad = 0.0f;
    float rollRad = 0.0f;
    float scaleX = 1.0f;
    float scaleY = 1.0f;
    float scaleZ = 1.0f;
};

class Mat4f {
public:
    static void setIdentity(float* m);
    static void multiply(float* out, const float* a, const float* b);
    static void setPerspective(float* out, float fovYDeg, float aspect, float nearZ, float farZ);
    static void setLookAtOrigin(float* out, float lookX, float lookY, float lookZ);
    static void buildTRS(float* out, float tx, float ty, float tz,
                         float yawRad, float pitchRad, float rollRad,
                         float sx, float sy, float sz);
};

class FloatingOrigin {
public:
    Vec3d cameraWorldPos;
    int32_t originTileX = 0;
    int32_t originTileZ = 0;
    static constexpr double kTileSnapM = 256.0;

    bool updateCamera(double wx, double wy, double wz);
    void toRenderSpace(const Vec3d& worldPos, float* out3) const;
    void buildRelativeModelMatrix(const TransformD& t, float* out16) const;
};

class EngineLoop {
public:
    double fixedDt = 1.0 / 60.0;
    double maxFrameDeltaSec = 0.05;
    int maxSubsteps = 4;
    double accumulatorSec = 0.0;
    double totalSimTimeSec = 0.0;
    bool isPaused = false;
    int64_t lastFrameNanos = 0;

    void configure(int targetHz, int substeps = 4);
    void pause();
    void resume(int64_t nowNanos);

    template <typename StepFn>
    int step(double rawDeltaSec, StepFn&& fn) {
        if (isPaused) return 0;
        double clamped = std::clamp(rawDeltaSec, 0.0, maxFrameDeltaSec);
        accumulatorSec += clamped;
        int steps = 0;
        while (accumulatorSec >= fixedDt && steps < maxSubsteps) {
            fn(fixedDt);
            accumulatorSec -= fixedDt;
            totalSimTimeSec += fixedDt;
            steps++;
        }
        if (steps == maxSubsteps && accumulatorSec > fixedDt) {
            accumulatorSec = fixedDt * 0.25;
        }
        return steps;
    }

    template <typename StepFn>
    int tickWallClock(int64_t nowNanos, StepFn&& fn) {
        if (lastFrameNanos == 0) {
            lastFrameNanos = nowNanos;
            return 0;
        }
        double rawDt = static_cast<double>(nowNanos - lastFrameNanos) * 1e-9;
        lastFrameNanos = nowNanos;
        return step(rawDt, std::forward<StepFn>(fn));
    }
};

namespace WorldNoise {
inline double clamp01(double v) {
    return std::clamp(v, 0.0, 1.0);
}

inline double lerp(double a, double b, double t) {
    return a + (b - a) * t;
}

inline double smoothstep(double edge0, double edge1, double x) {
    if (edge1 <= edge0) return (x >= edge1) ? 1.0 : 0.0;
    double t = std::clamp((x - edge0) / (edge1 - edge0), 0.0, 1.0);
    return t * t * (3.0 - 2.0 * t);
}

double hash2(int32_t ix, int32_t iz);
double valueNoise2D(double x, double z);
double fbm(double x, double z, int octaves = 4);
double ridgedFbm(double x, double z, int octaves = 4);
} // namespace WorldNoise

} // namespace gwts
