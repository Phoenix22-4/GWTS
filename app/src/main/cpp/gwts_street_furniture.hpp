#pragma once

#include "gwts_world.hpp"
#include <string>
#include <vector>

namespace gwts {

enum class SignType : int32_t {
    SPEED_LIMIT_50 = 0,
    SPEED_LIMIT_80 = 1,
    SPEED_LIMIT_100 = 2,
    SPEED_LIMIT_130 = 3,
    YIELD = 4,
    STOP = 5,
    SLIPPERY_ICE = 6,
    RAIL_CROSSING = 7,
    CHEVRON_LEFT = 8,
    CHEVRON_RIGHT = 9
};

enum class FurnitureType : int32_t {
    TRAFFIC_LIGHT_SIGNAL = 0,
    HIGHWAY_GANTRY = 1,
    KILOMETER_POST = 2,
    STREET_SIGN = 3,
    BUS_SHELTER = 4,
    STREET_LAMP = 5
};

struct StreetFurnitureItem {
    int32_t id;
    FurnitureType type;
    SignType signType;
    double x, y, z;
    float rotationRad;
    int currentSignalAspect; // 0 = Red, 1 = Amber, 2 = Green
};

class StreetFurnitureSystem {
public:
    std::vector<StreetFurnitureItem> items;

    void populateFurniture(const ContinentalTerrainWorld& world);
    void updateSignals(float timeSec);
    bool buildCellFurnitureMesh(double cellOriginX, double cellOriginZ, double cellSizeM, RichMeshData& outMesh) const;

    size_t itemCount() const { return items.size(); }
};

} // namespace gwts
