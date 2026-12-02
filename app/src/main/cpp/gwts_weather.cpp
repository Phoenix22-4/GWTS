#include "gwts_weather.hpp"
#include "gwts_math.hpp"
#include <algorithm>
#include <cmath>

namespace gwts {

WeatherEngine::WeatherEngine() {
    particles_.reserve(kMaxParticles);
    packedInstances_.reserve(kMaxParticles * 10);
}

WeatherEngine::~WeatherEngine() {
    release();
}

float WeatherEngine::rand01() {
    rng_ = rng_ * 1664525u + 1013904223u;
    return static_cast<float>((rng_ >> 8) & 0xFFFFFFu) / 16777216.0f;
}

void WeatherEngine::init() {
    release();
    // Unit quad (-0.5..+0.5) x (-0.5..+0.5)
    const float quadVerts[8] = {-0.5f, -0.5f, 0.5f, -0.5f, 0.5f, 0.5f, -0.5f, 0.5f};
    const uint16_t quadInds[6] = {0, 1, 2, 0, 2, 3};

    glGenVertexArrays(1, &vaoId_);
    glGenBuffers(1, &vboId_);
    glGenBuffers(1, &iboId_);
    glGenBuffers(1, &instanceVboId_);

    glBindVertexArray(vaoId_);
    glBindBuffer(GL_ARRAY_BUFFER, vboId_);
    glBufferData(GL_ARRAY_BUFFER, sizeof(quadVerts), quadVerts, GL_STATIC_DRAW);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, 2 * sizeof(float), nullptr);

    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, iboId_);
    glBufferData(GL_ELEMENT_ARRAY_BUFFER, sizeof(quadInds), quadInds, GL_STATIC_DRAW);

    // Instance attributes:
    // loc 1: vec4 (relPos.xyz, sizeX)
    // loc 2: vec4 (color.rgb, alpha)
    // loc 3: vec2 (sizeY, kind)
    const GLsizei stride = 10 * sizeof(float);
    glBindBuffer(GL_ARRAY_BUFFER, instanceVboId_);
    glBufferData(GL_ARRAY_BUFFER, kMaxParticles * stride, nullptr, GL_DYNAMIC_DRAW);

    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 4, GL_FLOAT, GL_FALSE, stride, reinterpret_cast<void*>(0));
    glVertexAttribDivisor(1, 1);

    glEnableVertexAttribArray(2);
    glVertexAttribPointer(2, 4, GL_FLOAT, GL_FALSE, stride, reinterpret_cast<void*>(4 * sizeof(float)));
    glVertexAttribDivisor(2, 1);

    glEnableVertexAttribArray(3);
    glVertexAttribPointer(3, 2, GL_FLOAT, GL_FALSE, stride, reinterpret_cast<void*>(8 * sizeof(float)));
    glVertexAttribDivisor(3, 1);

    glBindVertexArray(0);
    glBindBuffer(GL_ARRAY_BUFFER, 0);
}

void WeatherEngine::release() {
    if (vaoId_) { glDeleteVertexArrays(1, &vaoId_); vaoId_ = 0; }
    if (vboId_) { glDeleteBuffers(1, &vboId_); vboId_ = 0; }
    if (iboId_) { glDeleteBuffers(1, &iboId_); iboId_ = 0; }
    if (instanceVboId_) { glDeleteBuffers(1, &instanceVboId_); instanceVboId_ = 0; }
}

void WeatherEngine::setPreset(WeatherPreset preset) {
    state_.preset = preset;
}

void WeatherEngine::cyclePreset() {
    const int next = (static_cast<int>(state_.preset) + 1) % 6;
    setPreset(static_cast<WeatherPreset>(next));
}

float WeatherEngine::computeBlackIceMask(double wy, float ambientTempC, float wetness, bool onBridge, bool inTunnel) {
    if (inTunnel) return 0.0f;
    // Standard atmospheric lapse rate (~ -6.5 C per 1000m elevation) + bridge deck cooling (-2.0 C)
    const float localTempC = ambientTempC - static_cast<float>(std::max(0.0, wy)) * 0.0065f - (onBridge ? 2.0f : 0.0f);
    if (localTempC > 1.0f || wetness <= 0.15f) return 0.0f;
    const float tempFactor = std::clamp((1.0f - localTempC) / 3.5f, 0.0f, 1.0f);
    const float wetFactor = std::clamp((wetness - 0.15f) / 0.55f, 0.0f, 1.0f);
    return std::clamp(tempFactor * wetFactor, 0.0f, 1.0f);
}

void WeatherEngine::setTireSurfaceParticles(float dustIntensity, float snowSprayIntensity) {
    state_.wheelDustIntensity = std::max(state_.wheelDustIntensity, std::clamp(dustIntensity, 0.0f, 1.0f));
    state_.snowSprayIntensity = std::max(state_.snowSprayIntensity, std::clamp(snowSprayIntensity, 0.0f, 1.0f));
}

void WeatherEngine::update(double dtSec, double playerX, double playerY, double playerZ,
                           double speedMps, const GroundHit& groundHit,
                           double camX, double camY, double camZ) {
    simTime_ += std::max(0.0, dtSec);
    const float dt = static_cast<float>(std::clamp(dtSec, 0.0, 0.1));

    float targetRain = 0.0f, targetSnow = 0.0f, targetWet = 0.0f, targetTemp = 16.0f;
    float targetWindX = 3.2f, targetWindZ = 1.4f;
    switch (state_.preset) {
        case WeatherPreset::CLEAR:
            targetRain = 0.0f; targetSnow = 0.0f; targetWet = 0.0f; targetTemp = 17.5f;
            targetWindX = 3.0f; targetWindZ = 1.2f;
            break;
        case WeatherPreset::OVERCAST:
            targetRain = 0.0f; targetSnow = 0.0f; targetWet = 0.12f; targetTemp = 12.0f;
            targetWindX = 5.5f; targetWindZ = 2.5f;
            break;
        case WeatherPreset::RAIN:
            targetRain = 0.72f; targetSnow = 0.0f; targetWet = 0.85f; targetTemp = 8.5f;
            targetWindX = 7.5f; targetWindZ = 3.8f;
            break;
        case WeatherPreset::DENSE_FOG:
            targetRain = 0.0f; targetSnow = 0.0f; targetWet = 0.32f; targetTemp = 5.5f;
            targetWindX = 1.4f; targetWindZ = 0.8f;
            break;
        case WeatherPreset::ALPINE_SNOW:
            targetRain = 0.0f; targetSnow = 0.88f; targetWet = 0.65f; targetTemp = 0.5f;
            targetWindX = 8.8f; targetWindZ = -4.2f;
            break;
        case WeatherPreset::STORM:
            targetRain = 1.0f; targetSnow = 0.0f; targetWet = 1.0f; targetTemp = 6.0f;
            targetWindX = 14.5f; targetWindZ = 6.5f;
            break;
    }

    // Automatic snowline switch above Y > 950m
    if (playerY >= kSnowlineY && targetRain > 0.0f) {
        targetSnow = std::max(targetSnow, targetRain);
        targetRain = 0.0f;
    }

    const float blend = std::min(1.0f, dt * 1.4f);
    state_.rainIntensity += (targetRain - state_.rainIntensity) * blend;
    state_.snowIntensity += (targetSnow - state_.snowIntensity) * blend;
    state_.wetness       += (targetWet  - state_.wetness) * std::min(1.0f, dt * 0.45f);
    state_.ambientTempC  += (targetTemp - state_.ambientTempC) * blend;
    state_.windX         += (targetWindX - state_.windX) * blend;
    state_.windZ         += (targetWindZ - state_.windZ) * blend;

    state_.blackIceMask = computeBlackIceMask(playerY, state_.ambientTempC, state_.wetness,
                                              groundHit.onBridge, groundHit.inTunnel);

    const bool onUnpaved = (groundHit.surfaceType == SurfaceType::DIRT ||
                            groundHit.surfaceType == SurfaceType::GRAVEL ||
                            groundHit.surfaceType == SurfaceType::SOIL);
    state_.wheelDustIntensity = (onUnpaved && !groundHit.inTunnel && state_.wetness < 0.35f)
        ? std::clamp(static_cast<float>((speedMps - 2.5) / 18.0), 0.0f, 1.0f)
        : 0.0f;
    const bool onSnowSurface = (groundHit.surfaceType == SurfaceType::SNOW) ||
                               (!groundHit.inTunnel && playerY >= kSnowlineY && state_.snowIntensity > 0.25f);
    state_.snowSprayIntensity = (onSnowSurface && speedMps > 2.5)
        ? std::clamp(static_cast<float>((speedMps - 2.5) / 20.0), 0.0f, 1.0f)
        : 0.0f;

    particles_.clear();
    if (!groundHit.inTunnel) {
        // 1. Rain / Snow volume around camera (52m box)
        const int precipCount = static_cast<int>(std::max(state_.rainIntensity, state_.snowIntensity) * 1100.0f);
        const bool isSnow = (state_.snowIntensity >= state_.rainIntensity) || (playerY >= kSnowlineY);
        for (int i = 0; i < precipCount && particles_.size() < kMaxParticles - 250; ++i) {
            const float seedX = static_cast<float>(std::fmod(i * 17.31 + simTime_ * state_.windX, 54.0));
            const float seedZ = static_cast<float>(std::fmod(i * 29.17 + simTime_ * state_.windZ, 54.0));
            const float fallSpd = isSnow ? (3.2f + (i % 5) * 0.35f) : (18.5f + (i % 7) * 1.1f);
            const float seedY = static_cast<float>(std::fmod(i * 11.73 - simTime_ * fallSpd, 26.0));

            const float rx = (seedX >= 0.0f ? seedX : seedX + 54.0f) - 27.0f;
            const float ry = (seedY >= 0.0f ? seedY : seedY + 26.0f) - 8.0f;
            const float rz = (seedZ >= 0.0f ? seedZ : seedZ + 54.0f) - 27.0f;

            WeatherParticleVertex p;
            p.x = static_cast<float>(playerX - camX) + rx;
            p.y = static_cast<float>(playerY - camY) + ry;
            p.z = static_cast<float>(playerZ - camZ) + rz;
            if (isSnow) {
                p.sizeX = 0.09f; p.sizeY = 0.09f;
                p.r = 0.94f; p.g = 0.96f; p.b = 1.00f; p.a = 0.82f;
                p.kind = 1.0f;
            } else {
                p.sizeX = 0.032f; p.sizeY = 0.82f;
                p.r = 0.72f; p.g = 0.82f; p.b = 0.94f; p.a = 0.44f;
                p.kind = 0.0f;
            }
            particles_.push_back(p);
        }
    }

    // 2. Rural dirt-dust or Alpine snow-spray wheel plumes behind moving rig
    const float trailIntensity = std::max(state_.wheelDustIntensity, state_.snowSprayIntensity);
    const bool snowPlume = (state_.snowSprayIntensity >= state_.wheelDustIntensity);
    if (trailIntensity > 0.04f) {
        const int dustN = static_cast<int>(trailIntensity * 75.0f);
        for (int i = 0; i < dustN && particles_.size() < kMaxParticles - 120; ++i) {
            const float phase = static_cast<float>(std::fmod(simTime_ * 2.4 + i * 0.13, 1.0));
            const float side = (i % 2 == 0) ? -1.15f : 1.15f;
            const float back = 3.5f + phase * 11.0f;
            WeatherParticleVertex p;
            p.x = static_cast<float>(playerX - camX) - back * 0.7f + side * 0.9f;
            p.y = static_cast<float>(playerY - camY) + 0.55f + phase * 2.4f;
            p.z = static_cast<float>(playerZ - camZ) + (rand01() - 0.5f) * 1.4f;
            p.sizeX = 0.85f + phase * 1.85f;
            p.sizeY = p.sizeX;
            if (snowPlume) {
                p.r = 0.92f; p.g = 0.96f; p.b = 1.00f;
            } else {
                p.r = 0.62f; p.g = 0.50f; p.b = 0.36f;
            }
            p.a = (1.0f - phase) * 0.48f * trailIntensity;
            p.kind = 2.0f;
            particles_.push_back(p);
        }
    }

    // 3. Alpine Waterfall Gorge plunge-pool mist plumes when within 450m of (3980, 220, 3980)
    const double wfDx = 3980.0 - camX;
    const double wfDz = 3980.0 - camZ;
    if (wfDx * wfDx + wfDz * wfDz < 460.0 * 460.0) {
        for (int i = 0; i < 64 && particles_.size() < kMaxParticles; ++i) {
            const float phase = static_cast<float>(std::fmod(simTime_ * 0.85 + i * 0.17, 1.0));
            const float ang = static_cast<float>(i) * 1.618f * 6.283f;
            const float rad = 6.0f + phase * 32.0f;
            WeatherParticleVertex p;
            p.x = static_cast<float>(3980.0 - camX) + std::cos(ang) * rad;
            p.y = static_cast<float>(221.5 - camY) + phase * 18.0f;
            p.z = static_cast<float>(3980.0 - camZ) + std::sin(ang) * rad;
            p.sizeX = 4.2f + phase * 8.5f;
            p.sizeY = p.sizeX * 0.78f;
            p.r = 0.88f; p.g = 0.94f; p.b = 0.99f;
            p.a = (1.0f - phase) * 0.36f;
            p.kind = 2.0f;
            particles_.push_back(p);
        }
    }
}

void WeatherEngine::drawParticles(GLuint prog, const float viewRight[3], const float viewUp[3]) {
    if (!vaoId_ || !instanceVboId_ || particles_.empty() || !prog) return;
    packedInstances_.resize(particles_.size() * 10);
    for (size_t i = 0; i < particles_.size(); ++i) {
        const auto& p = particles_[i];
        float* dst = &packedInstances_[i * 10];
        dst[0] = p.x; dst[1] = p.y; dst[2] = p.z; dst[3] = p.sizeX;
        dst[4] = p.r; dst[5] = p.g; dst[6] = p.b; dst[7] = p.a;
        dst[8] = p.sizeY; dst[9] = p.kind;
    }

    glUseProgram(prog);
    const GLint locRight = glGetUniformLocation(prog, "uCamRight");
    const GLint locUp    = glGetUniformLocation(prog, "uCamUp");
    if (locRight >= 0) glUniform3fv(locRight, 1, viewRight);
    if (locUp >= 0)    glUniform3fv(locUp, 1, viewUp);

    glBindBuffer(GL_ARRAY_BUFFER, instanceVboId_);
    glBufferSubData(GL_ARRAY_BUFFER, 0, packedInstances_.size() * sizeof(float), packedInstances_.data());

    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glDepthMask(GL_FALSE);
    glDisable(GL_CULL_FACE);

    glBindVertexArray(vaoId_);
    glDrawElementsInstanced(GL_TRIANGLES, 6, GL_UNSIGNED_SHORT, nullptr, static_cast<GLsizei>(particles_.size()));
    glBindVertexArray(0);

    glEnable(GL_CULL_FACE);
    glDepthMask(GL_TRUE);
    glDisable(GL_BLEND);
}

} // namespace gwts
