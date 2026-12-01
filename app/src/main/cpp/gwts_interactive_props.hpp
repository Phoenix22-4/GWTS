#pragma once

#include "gwts_world.hpp"
#include <string>
#include <vector>

namespace gwts {

enum class PropType : int32_t {
    TOLL_BARRIER = 0,
    RAIL_CROSSING_BARRIER = 1,
    FUEL_DISPENSER = 2,
    WEIGHBRIDGE = 3,
    SHIPPING_CONTAINER_40FT = 4,
    EURO_PALLET_STACK = 5
};

struct InteractivePropItem {
    int32_t id;
    PropType type;
    double x, y, z;
    float rotationRad;
    float boomAngleDeg; // 0 deg = closed, 88 deg = fully open
    bool isOpen;
    float interactionRadiusM;
};

class InteractivePropsSystem {
public:
    std::vector<InteractivePropItem> props;

    void populateWorldProps(const ContinentalTerrainWorld& world);
    void update(float dtSec, double playerX, double playerY, double playerZ);
    bool checkBarrierCollision(double x, double y, double z, double radiusM, double& pushX, double& pushZ) const;
    bool buildCellPropsMesh(double cellOriginX, double cellOriginZ, double cellSizeM, RichMeshData& outMesh) const;

    size_t propCount() const { return props.size(); }
};

} // namespace gwts
