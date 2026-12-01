#pragma once

#include "gwts_world.hpp"
#include <GLES3/gl3.h>
#include <cstdint>

namespace gwts {

// Task 03.12 — Dynamic Waterfall Foam Ribbon, Plunge-Pool Spray Rings & Underwater Abyss Caustics State
struct UnderwaterAbyssState {
    bool isSubmerged = false;
    float waterDepthBelowSurfaceM = 0.0f;
    float causticsStrength = 0.0f; // strong in [0..25m], fades smoothly into -250m abyss
    float abyssDarkness = 0.0f;
};

class WaterfallAndUnderwaterFx {
public:
    WaterfallAndUnderwaterFx() = default;
    ~WaterfallAndUnderwaterFx();

    void init(const ContinentalTerrainWorld& world);
    void release();

    void drawWaterfallRibbon(GLuint prog, float offX, float offY, float offZ);

    static UnderwaterAbyssState evaluateUnderwaterState(double camX, double camY, double camZ,
                                                        const ContinentalTerrainWorld& world);

    int32_t triangleCount() const { return triCount_; }

private:
    GLuint vaoId_ = 0;
    GLuint vboId_ = 0;
    GLuint iboId_ = 0;
    int32_t indexCount_ = 0;
    int32_t triCount_ = 0;
};

} // namespace gwts
