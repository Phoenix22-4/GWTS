#include "gwts_waterfall_fx.hpp"
#include "gwts_math.hpp"
#include <algorithm>
#include <cmath>
#include <vector>

namespace gwts {

WaterfallAndUnderwaterFx::~WaterfallAndUnderwaterFx() {
    release();
}

void WaterfallAndUnderwaterFx::init(const ContinentalTerrainWorld& world) {
    release();

    // Waterfall chute: (4250, 640, 4280) -> (4120, 420, 4120) -> plunge pool (3980, 220, 3980)
    // Sample terrain height strictly along chute so the foam ribbon hugs the cliff face continuously
    constexpr int kSteps = 28;
    const double startX = 4250.0, startZ = 4280.0;
    const double endX   = 3980.0, endZ   = 3980.0;

    std::vector<float> verts;
    std::vector<int32_t> inds;
    verts.reserve((kSteps + 1) * 2 * 10);
    inds.reserve(kSteps * 6 + 32);

    const double dx = endX - startX;
    const double dz = endZ - startZ;
    const double len = std::max(1.0, std::sqrt(dx * dx + dz * dz));
    const double rightX = -dz / len;
    const double rightZ =  dx / len;

    for (int i = 0; i <= kSteps; ++i) {
        const double t = static_cast<double>(i) / static_cast<double>(kSteps);
        const double wx = startX + dx * t;
        const double wz = startZ + dz * t;
        const double groundY = world.sampleTerrainHeight(wx, wz);
        const double surfY = std::max(groundY + 0.55, 640.0 * (1.0 - t) + 220.6 * t);
        const double hw = 10.5 + t * 8.5;

        const float vCoord = static_cast<float>(t * 6.0);
        for (int side = -1; side <= 1; side += 2) {
            const float px = static_cast<float>(wx + rightX * (hw * side));
            const float py = static_cast<float>(surfY);
            const float pz = static_cast<float>(wz + rightZ * (hw * side));
            const float uCoord = (side < 0) ? 0.0f : 1.0f;
            // Pos3 + Norm3 + ColorMeta4(u, v, foamIntensity=1.0, isPlungeRing=0.0)
            verts.insert(verts.end(), {px, py, pz, 0.0f, 0.78f, 0.62f, uCoord, vCoord, 0.96f, 0.0f});
        }
    }

    for (int i = 0; i < kSteps; ++i) {
        const int b = i * 2;
        inds.push_back(b + 0); inds.push_back(b + 2); inds.push_back(b + 3);
        inds.push_back(b + 0); inds.push_back(b + 3); inds.push_back(b + 1);
    }

    // Concentric plunge pool spray ring disc at (3980, 220.4, 3980)
    const int ringBase = static_cast<int>(verts.size() / 10);
    constexpr int kSegs = 24;
    const float poolY = 220.45f;
    verts.insert(verts.end(), {3980.0f, poolY, 3980.0f, 0.0f, 1.0f, 0.0f, 0.5f, 0.5f, 1.0f, 1.0f});
    for (int s = 0; s <= kSegs; ++s) {
        const float a = (static_cast<float>(s) / kSegs) * 2.0f * static_cast<float>(kPi);
        const float px = 3980.0f + std::cos(a) * 46.0f;
        const float pz = 3980.0f + std::sin(a) * 46.0f;
        verts.insert(verts.end(), {px, poolY, pz, 0.0f, 1.0f, 0.0f,
                                   0.5f + 0.5f * std::cos(a), 0.5f + 0.5f * std::sin(a), 0.95f, 1.0f});
    }
    for (int s = 0; s < kSegs; ++s) {
        inds.push_back(ringBase);
        inds.push_back(ringBase + 1 + s);
        inds.push_back(ringBase + 2 + s);
    }

    indexCount_ = static_cast<int32_t>(inds.size());
    triCount_ = indexCount_ / 3;

    glGenVertexArrays(1, &vaoId_);
    glGenBuffers(1, &vboId_);
    glGenBuffers(1, &iboId_);

    glBindVertexArray(vaoId_);
    glBindBuffer(GL_ARRAY_BUFFER, vboId_);
    glBufferData(GL_ARRAY_BUFFER, verts.size() * sizeof(float), verts.data(), GL_STATIC_DRAW);

    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, iboId_);
    glBufferData(GL_ELEMENT_ARRAY_BUFFER, inds.size() * sizeof(int32_t), inds.data(), GL_STATIC_DRAW);

    const GLsizei stride = 10 * sizeof(float);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, stride, reinterpret_cast<void*>(0));
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, stride, reinterpret_cast<void*>(3 * sizeof(float)));
    glEnableVertexAttribArray(2);
    glVertexAttribPointer(2, 4, GL_FLOAT, GL_FALSE, stride, reinterpret_cast<void*>(6 * sizeof(float)));

    glBindVertexArray(0);
    glBindBuffer(GL_ARRAY_BUFFER, 0);
}

void WaterfallAndUnderwaterFx::release() {
    if (vaoId_) { glDeleteVertexArrays(1, &vaoId_); vaoId_ = 0; }
    if (vboId_) { glDeleteBuffers(1, &vboId_); vboId_ = 0; }
    if (iboId_) { glDeleteBuffers(1, &iboId_); iboId_ = 0; }
    indexCount_ = 0;
    triCount_ = 0;
}

void WaterfallAndUnderwaterFx::drawWaterfallRibbon(GLuint prog, float offX, float offY, float offZ) {
    if (!vaoId_ || indexCount_ <= 0 || !prog) return;
    glUseProgram(prog);
    float modelM[16];
    Mat4f::setIdentity(modelM);
    modelM[12] = -offX;
    modelM[13] = -offY;
    modelM[14] = -offZ;
    const GLint locM = glGetUniformLocation(prog, "uModel");
    if (locM >= 0) glUniformMatrix4fv(locM, 1, GL_FALSE, modelM);

    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glDisable(GL_CULL_FACE);
    glDepthMask(GL_FALSE);

    glBindVertexArray(vaoId_);
    glDrawElements(GL_TRIANGLES, indexCount_, GL_UNSIGNED_INT, nullptr);
    glBindVertexArray(0);

    glDepthMask(GL_TRUE);
    glEnable(GL_CULL_FACE);
    glDisable(GL_BLEND);
}

UnderwaterAbyssState WaterfallAndUnderwaterFx::evaluateUnderwaterState(double camX, double camY, double camZ,
                                                                       const ContinentalTerrainWorld& world) {
    UnderwaterAbyssState s;
    double waterY = -1e9;
    HydroSample hs;
    if (world.hydrology.sampleInlandHydrology(camX, camZ, hs) && hs.hasInlandWater) {
        waterY = hs.waterY;
    } else if (camX <= world.hydrology.coastlineXAtZ(camZ) + 25.0) {
        waterY = HydrologySystem::kSeaLevelY;
    }
    if (camY < waterY - 0.05) {
        s.isSubmerged = true;
        s.waterDepthBelowSurfaceM = static_cast<float>(waterY - camY);
        s.causticsStrength = std::clamp(1.0f - (s.waterDepthBelowSurfaceM / 25.0f), 0.0f, 1.0f);
        s.abyssDarkness = std::clamp((s.waterDepthBelowSurfaceM - 10.0f) / 160.0f, 0.0f, 0.96f);
    }
    return s;
}

} // namespace gwts
