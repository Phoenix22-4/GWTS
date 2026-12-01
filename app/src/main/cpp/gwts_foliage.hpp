#pragma once

#include "gwts_world.hpp"
#include <array>
#include <string>
#include <vector>

namespace gwts {

enum class FoliageSpecies : int32_t {
    EUROPEAN_OAK = 0,
    SILVER_BIRCH = 1,
    EUROPEAN_BEECH = 2,
    ALPINE_PINE = 3,
    SNOW_PINE = 4,
    HIGHLAND_SCRUB = 5,
    MEADOW_GRASS = 6
};

struct FoliageInstance {
    FoliageSpecies species;
    float posX, posY, posZ;
    float scale;
    float rotationRad;
    float trunkRadius;
    float trunkHeight;
    float crownRadius;
    float crownHeight;
    float foliageColor[3];
    float snowDustAmount; // 0.0 to 1.0 (for snow-dusted alpine trees)
    float windFlexibility;
};

class FoliageSystem {
public:
    std::vector<FoliageInstance> instances;

    void populateWorldFoliage(const ContinentalTerrainWorld& world);

    // Dynamic wind sway simulation
    void evaluateWindDisplacement(float worldX, float worldY, float worldZ, float baseY,
                                  float windDirX, float windDirZ, float windSpeed, float timeSec,
                                  float flexFactor, float outDisplacement[3]) const;

    // Generates cell foliage mesh with LODs and wind-displacement vertex attributes
    bool buildCellFoliageMesh(double cellOriginX, double cellOriginZ, double cellSizeM,
                              float windTimeSec, float windSpeed, float windDirX, float windDirZ,
                              RichMeshData& outMesh) const;

    // Collision check against tree trunks
    bool checkTrunkCollision(double x, double y, double z, double radiusM, double& pushX, double& pushZ) const;

    size_t totalInstanceCount() const { return instances.size(); }
};

} // namespace gwts
