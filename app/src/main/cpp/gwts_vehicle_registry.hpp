#pragma once

#include "gwts_gltf_loader.hpp"
#include <string>
#include <unordered_map>
#include <vector>

namespace gwts {

enum class TransportClass : int32_t {
    SEMI_TRUCK = 0,
    BOX_TRAILER = 1,
    DELIVERY_VAN = 2,
    MINIVAN = 3,
    EXECUTIVE_SEDAN = 4,
    CITY_BUS = 5,
    MOTORCYCLE = 6,
    RAIL_TRAIN = 7,
    FERRY_SHIP = 8,
    HUMAN_PEDESTRIAN = 9
};

struct VehicleRigSpec {
    TransportClass transportClass;
    std::string className;
    float wheelBaseM;
    float trackWidthM;
    float lengthM;
    float widthM;
    float heightM;
    float massKg;
    float wheelRadiusM;
    int wheelCount;
    float hitchPinOffsetZ; // For tractor/trailer coupling
    float cockpitEyePos[3];
    std::vector<std::string> requiredPivotTags;
};

class VehicleRegistry {
public:
    static VehicleRegistry& instance() {
        static VehicleRegistry r;
        return r;
    }

    VehicleRegistry();

    const VehicleRigSpec& getSpec(TransportClass cls) const;
    bool validateRigContract(const GltfModel& model, TransportClass cls, std::vector<std::string>& outMissingTags) const;

    // Generates CAD-grade parametric articulated 3D mesh with exact bevels, wheels, and pivots
    void generateParametricVehicleRig(TransportClass cls, GltfModel& outModel) const;

private:
    std::unordered_map<TransportClass, VehicleRigSpec> specs_;
    void initSpecs();
};

} // namespace gwts
