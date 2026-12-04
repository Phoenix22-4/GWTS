#include "gwts_class_van.hpp"
#include <algorithm>
#include <cmath>

namespace gwts {

void DeliveryVanController::initParcels(int count, bool secured) {
    parcels.clear();
    spilledCount = 0;
    for (int i = 0; i < count; ++i) {
        VanCargoParcel p{};
        p.id = i + 1;
        p.localX = -0.60 - (i % 2) * 0.75;
        p.localY = kCargoFloorLocalY;
        p.localZ = (i / 2 == 0) ? -0.35 : 0.35;
        p.strappedSecured = secured;
        p.spilledOut = false;
        parcels.push_back(p);
    }
}

void DeliveryVanController::toggleSlidingSideDoor(VehicleDoorAnimator& doors) {
    if (doors.hasDoor("door_slide_r")) {
        doors.toggleDoor("door_slide_r");
    }
}

bool DeliveryVanController::isPointOnWalkableCargoFloor(const Vec3d& localPt,
                                                        const VehicleDoorAnimator& doors) const {
    if (!doors.isInteriorWalkable()) return false;
    return localPt.x >= kCargoFloorMinX && localPt.x <= kCargoFloorMaxX &&
           localPt.z >= kCargoFloorMinZ && localPt.z <= kCargoFloorMaxZ &&
           std::abs(localPt.y - kCargoFloorLocalY) <= 0.75;
}

bool DeliveryVanController::shouldCullInteriorCargo(const VehicleDoorAnimator& doors) const {
    return !doors.isDoorOpen("door_slide_r", 0.05) &&
           !doors.isDoorOpen("door_rear", 0.05) &&
           !doors.isDoorOpen("door_fl", 0.05);
}

void DeliveryVanController::stepCargoPhysics(const VehicleDoorAnimator& doors,
                                             double vehicleLongAccelMps2,
                                             double dtSec) {
    const double dt = std::max(0.0, dtSec);
    const bool rearOpen = doors.isDoorOpen("door_rear", 0.45);

    for (auto& p : parcels) {
        if (p.spilledOut || p.strappedSecured) continue;

        // Hard forward acceleration inertial push backward (-X)
        if (vehicleLongAccelMps2 > 2.6) {
            const double excessA = vehicleLongAccelMps2 - 2.6;
            p.localX -= excessA * 0.55 * dt;
        }

        if (!rearOpen) {
            // Closed rear doors physically restrain parcels inside cargo bay!
            p.localX = std::clamp(p.localX, kCargoFloorMinX + 0.12, kCargoFloorMaxX - 0.12);
        } else if (p.localX < kCargoFloorMinX - 0.15) {
            p.spilledOut = true;
            spilledCount++;
        }
    }
}

} // namespace gwts
