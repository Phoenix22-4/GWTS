#pragma once

#include "gwts_world.hpp"
#include <string>
#include <vector>

namespace gwts {

enum class BuildingType : int32_t {
    CENTRAL_APARTMENT = 0,
    GLASS_OFFICE = 1,
    LOGISTICS_WAREHOUSE = 2,
    PETROL_STATION = 3,
    FREIGHT_DEPOT = 4
};

struct UrbanBuilding {
    int32_t id;
    BuildingType type;
    double originX, originZ;
    double foundationY;
    double widthX, lengthZ, heightY;
    float rotationRad;
    float facadeColor[3];
    float windowColor[3];
    bool hasStorefront;
    bool hasLoadingDock;
};

class UrbanBuilder {
public:
    std::vector<UrbanBuilding> buildings;

    void buildCityParcels(const ContinentalTerrainWorld& world);
    bool buildCellBuildingMesh(double cellOriginX, double cellOriginZ, double cellSizeM, RichMeshData& outMesh) const;

    // Spatial test for building collision hulls
    bool checkBuildingCollision(double x, double y, double z, double radiusM, double& pushX, double& pushZ) const;

private:
    bool overlapsExistingBuildings(double cx, double cz, double wx, double lz, float rotRad, double minGapM = 3.0) const;
    void placeBuilding(BuildingType type, double cx, double cz, double wx, double lz, double hy,
                       float rotRad, const float facade[3], bool storefront, bool loadingDock,
                       const ContinentalTerrainWorld& world);
};

} // namespace gwts
