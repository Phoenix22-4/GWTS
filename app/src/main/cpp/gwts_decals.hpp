#pragma once

#include "gwts_world.hpp"
#include <array>
#include <vector>

namespace gwts {

enum class DecalType : int32_t {
    TIRE_SKID_MARK = 0,
    CROSSWALK_STRIPE = 1,
    STOP_LINE = 2,
    ARROW_STRAIGHT = 3,
    ARROW_LEFT = 4,
    ARROW_RIGHT = 5,
    OIL_STAIN = 6,
    MANHOLE_COVER = 7,
    ASPHALT_CRACK = 8
};

struct DecalQuad {
    DecalType type;
    double x, y, z;
    double cornerY[4]; // Road-surface-projected elevation at each quad corner
    float widthM, lengthM;
    float rotationRad;
    float alpha;
    float color[3];
};

struct DynamicSkidSegment {
    double x0, y0, z0;
    double x1, y1, z1;
    float widthM;
    float opacity;
};

class DecalSystem {
public:
    static constexpr size_t kMaxSkidSegments = 512;

    std::vector<DecalQuad> staticDecals;

    DecalSystem();

    void populateStaticRoadDecals(const ContinentalTerrainWorld& world);
    void addSkidSegment(double x0, double y0, double z0, double x1, double y1, double z1, float widthM, float opacity);
    void clearSkids();

    bool buildCellDecalMesh(double cellOriginX, double cellOriginZ, double cellSizeM, RichMeshData& outMesh) const;

    size_t activeSkidCount() const { return skidCount_; }

private:
    std::array<DynamicSkidSegment, kMaxSkidSegments> skidBuffer_{};
    size_t skidHead_ = 0;
    size_t skidCount_ = 0;
};

} // namespace gwts
