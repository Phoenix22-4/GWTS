#pragma once

#include "gwts_door_animator.hpp"
#include "gwts_math.hpp"
#include <cstdint>
#include <vector>

namespace gwts {

struct VanCargoParcel {
    int32_t id = 0;
    double localX = -1.2;
    double localY = 0.62;
    double localZ = 0.0;
    bool strappedSecured = false;
    bool spilledOut = false;
};

class DeliveryVanController {
public:
    static constexpr double kCargoFloorMinX = -2.75;
    static constexpr double kCargoFloorMaxX =  0.45;
    static constexpr double kCargoFloorMinZ = -0.88;
    static constexpr double kCargoFloorMaxZ =  0.88;
    static constexpr double kCargoFloorLocalY = 0.62;

    bool isMinivan = false;
    std::vector<VanCargoParcel> parcels;
    int32_t spilledCount = 0;

    void initParcels(int count = 4, bool secured = false);

    void toggleDriverDoor(VehicleDoorAnimator& doors) { doors.toggleDoor("door_fl"); }
    void toggleSlidingSideDoor(VehicleDoorAnimator& doors);
    void toggleRearDoors(VehicleDoorAnimator& doors) { doors.toggleDoor("door_rear"); }

    // Walkable interior collider active when side sliding door or rear double doors are open
    bool isPointOnWalkableCargoFloor(const Vec3d& localPt, const VehicleDoorAnimator& doors) const;
    bool shouldCullInteriorCargo(const VehicleDoorAnimator& doors) const;

    // Steps parcel motion: if rear doors closed -> secured inside; if rear doors open under hard acceleration -> slide & spill
    void stepCargoPhysics(const VehicleDoorAnimator& doors,
                          double vehicleLongAccelMps2,
                          double dtSec);
};

} // namespace gwts
