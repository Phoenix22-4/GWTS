#pragma once

#include "gwts_math.hpp"
#include "gwts_vehicle_registry.hpp"
#include <cstdint>
#include <string>
#include <vector>

namespace gwts {

enum class FleetVehicleClass : int32_t {
    SEMI_TRUCK = 0,
    BOX_TRAILER = 1,
    DELIVERY_VAN = 2,
    MINIVAN = 3,
    EXECUTIVE_SEDAN = 4,
    CITY_BUS = 5,
    MOTORCYCLE = 6,
    RAIL_TRAIN = 7,
    FERRY_SHIP = 8,
    AIRPLANE = 9
};

enum class DoorMotionKind : int32_t {
    HINGED_SWING = 0,
    SLIDING_RAIL = 1,
    BIFOLD_PNEUMATIC = 2,
    TAILGATE_SWING = 3,
    HOOD_LIFT = 4,
    TRUNK_LIFT = 5,
    AIRSTAIR_DROP = 6,
    FERRY_RAMP = 7
};

struct DoorDescriptor {
    std::string id;
    std::string pivotNode;
    DoorMotionKind motionKind = DoorMotionKind::HINGED_SWING;
    Vec3d openAxis{0.0, 1.0, 0.0};
    double openAngleDeg = 72.0;
    Vec3d slideVector{0.0, 0.0, 0.0};
    double durationSec = 0.65;
    std::string soundTag = "door_latch";
    bool colliderDetachFlag = false;
    bool isCabEntryDoor = false;
    Vec3d localHingePos{0.0, 0.0, 0.0};
    double panelWidthM = 1.05;
};

struct DoorRuntimeState {
    DoorDescriptor desc;
    bool targetOpen = false;
    double rawProgress01 = 0.0;
    double eased01 = 0.0;
    double currentAngleDeg = 0.0;
    Vec3d currentOffset{0.0, 0.0, 0.0};
    bool openAtSpeedWarning = false;
    bool autoLatched = false;

    void computeLocalMatrix(float out16[16]) const;
};

class VehicleDoorAnimator {
public:
    static double cubicEaseInOut(double t01);

    void configureForClass(FleetVehicleClass cls);
    void configureForTransportClass(TransportClass cls);

    bool hasDoor(const std::string& doorId) const;
    bool toggleDoor(const std::string& doorId);
    bool setDoorOpen(const std::string& doorId, bool open);
    void closeAllDoors();

    const DoorRuntimeState* findDoor(const std::string& doorId) const;
    const std::vector<DoorRuntimeState>& doors() const { return doors_; }
    std::vector<DoorRuntimeState>& doorsMutable() { return doors_; }

    bool isDoorOpen(const std::string& doorId, double threshold = 0.5) const;
    bool isAnyCabDoorOpen(double threshold = 0.08) const;
    bool isInteriorWalkable() const;
    bool openDoorSpeedWarning() const { return openDoorWarning_; }
    const std::string& lastSoundEvent() const { return lastSoundTag_; }

    void update(double vehicleSpeedMps, double dtSec, bool autoLatchCabAbove12Kmh = true);

    static constexpr double kAutoLatchSpeedMps = 12.0 / 3.6; // 12 km/h

private:
    FleetVehicleClass vehicleClass_ = FleetVehicleClass::SEMI_TRUCK;
    std::vector<DoorRuntimeState> doors_;
    bool openDoorWarning_ = false;
    std::string lastSoundTag_;
};

} // namespace gwts
