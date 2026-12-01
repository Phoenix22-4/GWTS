#pragma once

#include "gwts_world.hpp"
#include <string>
#include <vector>

namespace gwts {

struct PowerPylon {
    int32_t id;
    double x, y, z;
    float heightM;
    float crossarmWidthM;
    float rotationRad;
    bool isHighVoltageLattice; // true = 400kV lattice tower, false = roadside wood/concrete pole
};

struct PowerCableSpan {
    int32_t fromPylonId;
    int32_t toPylonId;
    double x0, y0, z0;
    double x1, y1, z1;
    float sagM; // Hyperbolic cosine sag
};

class PowerGridSystem {
public:
    std::vector<PowerPylon> pylons;
    std::vector<PowerCableSpan> cables;

    void buildGridCorridors(const ContinentalTerrainWorld& world);
    bool buildCellPowerGridMesh(double cellOriginX, double cellOriginZ, double cellSizeM, RichMeshData& outMesh) const;

    size_t pylonCount() const { return pylons.size(); }
    size_t cableCount() const { return cables.size(); }
};

} // namespace gwts
