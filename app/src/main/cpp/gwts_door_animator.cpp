#include "gwts_door_animator.hpp"
#include "gwts_physics_rb.hpp"
#include <algorithm>
#include <cmath>

namespace gwts {

double VehicleDoorAnimator::cubicEaseInOut(double t01) {
    const double t = std::clamp(t01, 0.0, 1.0);
    return t * t * (3.0 - 2.0 * t);
}

void DoorRuntimeState::computeLocalMatrix(float out16[16]) const {
    Mat4f::setIdentity(out16);
    const double rad = currentAngleDeg * (kPi / 180.0);
    const Quatd q = Quatd::fromAxisAngle(desc.openAxis, rad);

    const Vec3d ax = q.rotate({1.0, 0.0, 0.0});
    const Vec3d ay = q.rotate({0.0, 1.0, 0.0});
    const Vec3d az = q.rotate({0.0, 0.0, 1.0});

    out16[0] = static_cast<float>(ax.x); out16[1] = static_cast<float>(ax.y); out16[2]  = static_cast<float>(ax.z);
    out16[4] = static_cast<float>(ay.x); out16[5] = static_cast<float>(ay.y); out16[6]  = static_cast<float>(ay.z);
    out16[8] = static_cast<float>(az.x); out16[9] = static_cast<float>(az.y); out16[10] = static_cast<float>(az.z);

    // Pivot sits strictly at desc.localHingePos + slide offset (never detaches)
    out16[12] = static_cast<float>(desc.localHingePos.x + currentOffset.x);
    out16[13] = static_cast<float>(desc.localHingePos.y + currentOffset.y);
    out16[14] = static_cast<float>(desc.localHingePos.z + currentOffset.z);
}

void VehicleDoorAnimator::configureForTransportClass(TransportClass cls) {
    switch (cls) {
        case TransportClass::SEMI_TRUCK:      configureForClass(FleetVehicleClass::SEMI_TRUCK); break;
        case TransportClass::BOX_TRAILER:     configureForClass(FleetVehicleClass::BOX_TRAILER); break;
        case TransportClass::DELIVERY_VAN:    configureForClass(FleetVehicleClass::DELIVERY_VAN); break;
        case TransportClass::MINIVAN:         configureForClass(FleetVehicleClass::MINIVAN); break;
        case TransportClass::EXECUTIVE_SEDAN: configureForClass(FleetVehicleClass::EXECUTIVE_SEDAN); break;
        case TransportClass::CITY_BUS:        configureForClass(FleetVehicleClass::CITY_BUS); break;
        case TransportClass::MOTORCYCLE:      configureForClass(FleetVehicleClass::MOTORCYCLE); break;
        case TransportClass::RAIL_TRAIN:      configureForClass(FleetVehicleClass::RAIL_TRAIN); break;
        case TransportClass::FERRY_SHIP:      configureForClass(FleetVehicleClass::FERRY_SHIP); break;
        default:                              configureForClass(FleetVehicleClass::SEMI_TRUCK); break;
    }
}

void VehicleDoorAnimator::configureForClass(FleetVehicleClass cls) {
    vehicleClass_ = cls;
    doors_.clear();
    openDoorWarning_ = false;
    lastSoundTag_.clear();

    auto add = [&](const DoorDescriptor& d) {
        DoorRuntimeState s{};
        s.desc = d;
        doors_.push_back(s);
    };

    switch (cls) {
        case FleetVehicleClass::SEMI_TRUCK:
            add({"door_fl", "door_fl", DoorMotionKind::HINGED_SWING, {0.0, 1.0, 0.0}, -72.0, {}, 0.65, "cab_door_heavy", false, true, {2.85, 1.55, -1.26}, 1.08});
            add({"door_fr", "door_fr", DoorMotionKind::HINGED_SWING, {0.0, 1.0, 0.0},  72.0, {}, 0.65, "cab_door_heavy", false, true, {2.85, 1.55,  1.26}, 1.08});
            break;

        case FleetVehicleClass::BOX_TRAILER:
            add({"door_rear_l", "door_rear", DoorMotionKind::TAILGATE_SWING, {0.0, 1.0, 0.0},  135.0, {}, 0.90, "trailer_latch", true, false, {-6.80, 1.45, -1.25}, 1.24});
            add({"door_rear_r", "door_rear", DoorMotionKind::TAILGATE_SWING, {0.0, 1.0, 0.0}, -135.0, {}, 0.90, "trailer_latch", true, false, {-6.80, 1.45,  1.25}, 1.24});
            break;

        case FleetVehicleClass::DELIVERY_VAN:
            add({"door_fl",      "door_fl",   DoorMotionKind::HINGED_SWING,   {0.0, 1.0, 0.0}, -72.0, {},              0.55, "van_door",       false, true,  { 1.75, 1.15, -1.02}, 0.98});
            add({"door_fr",      "door_fr",   DoorMotionKind::HINGED_SWING,   {0.0, 1.0, 0.0},  72.0, {},              0.55, "van_door",       false, true,  { 1.75, 1.15,  1.02}, 0.98});
            // Sliding side door tracks outward +0.11m to clear body shell, then backward -1.25m along rail (zero rear fender intersection)
            add({"door_slide_r", "door_fr",   DoorMotionKind::SLIDING_RAIL,   {0.0, 1.0, 0.0},   0.0, {-1.25, 0.0, 0.11}, 0.85, "van_slide_rail", true,  false, { 0.45, 1.15,  1.04}, 1.18});
            add({"door_rear",    "door_rear", DoorMotionKind::TAILGATE_SWING, {0.0, 1.0, 0.0}, 118.0, {},              0.78, "van_rear_latch", true,  false, {-2.95, 1.15, -1.00}, 0.98});
            break;

        case FleetVehicleClass::MINIVAN:
            add({"door_fl",      "door_fl",   DoorMotionKind::HINGED_SWING,   {0.0, 1.0, 0.0}, -70.0, {},              0.52, "car_door",       false, true,  { 1.35, 0.95, -0.96}, 0.96});
            add({"door_fr",      "door_fr",   DoorMotionKind::HINGED_SWING,   {0.0, 1.0, 0.0},  70.0, {},              0.52, "car_door",       false, true,  { 1.35, 0.95,  0.96}, 0.96});
            add({"door_slide_l", "door_fl",   DoorMotionKind::SLIDING_RAIL,   {0.0, 1.0, 0.0},   0.0, {-1.05, 0.0, -0.10}, 0.78, "van_slide_rail", false, false, { 0.15, 0.95, -0.97}, 0.96});
            add({"door_slide_r", "door_fr",   DoorMotionKind::SLIDING_RAIL,   {0.0, 1.0, 0.0},   0.0, {-1.05, 0.0,  0.10}, 0.78, "van_slide_rail", false, false, { 0.15, 0.95,  0.97}, 0.96});
            add({"door_rear",    "door_rear", DoorMotionKind::TRUNK_LIFT,     {0.0, 0.0, 1.0}, -82.0, {},              0.75, "tailgate_strut", true,  false, {-2.45, 1.65,  0.00}, 1.45});
            break;

        case FleetVehicleClass::EXECUTIVE_SEDAN:
            add({"door_fl", "door_fl",   DoorMotionKind::HINGED_SWING, {0.0, 1.0, 0.0}, -72.0, {}, 0.50, "sedan_door", false, true,  { 1.05, 0.74, -0.94}, 0.98});
            add({"door_fr", "door_fr",   DoorMotionKind::HINGED_SWING, {0.0, 1.0, 0.0},  72.0, {}, 0.50, "sedan_door", false, true,  { 1.05, 0.74,  0.94}, 0.98});
            add({"door_rl", "door_fl",   DoorMotionKind::HINGED_SWING, {0.0, 1.0, 0.0}, -68.0, {}, 0.50, "sedan_door", false, false, {-0.05, 0.74, -0.94}, 0.88});
            add({"door_rr", "door_fr",   DoorMotionKind::HINGED_SWING, {0.0, 1.0, 0.0},  68.0, {}, 0.50, "sedan_door", false, false, {-0.05, 0.74,  0.94}, 0.88});
            add({"hood",    "ch_body",   DoorMotionKind::HOOD_LIFT,    {0.0, 0.0, 1.0}, -54.0, {}, 0.65, "hood_latch", false, false, { 0.95, 1.04,  0.00}, 1.35});
            add({"trunk",   "door_rear", DoorMotionKind::TRUNK_LIFT,   {0.0, 0.0, 1.0},  68.0, {}, 0.60, "trunk_latch",false, false, {-1.72, 1.08,  0.00}, 1.28});
            break;

        case FleetVehicleClass::CITY_BUS:
            add({"door_pass_front", "door_pass_front", DoorMotionKind::BIFOLD_PNEUMATIC, {0.0, 1.0, 0.0},  86.0, {0.22, 0.0, 0.25}, 0.95, "bus_pneumatic_hiss", true, true,  { 4.65, 1.05, 1.26}, 1.15});
            add({"door_pass_mid",   "door_pass_mid",   DoorMotionKind::BIFOLD_PNEUMATIC, {0.0, 1.0, 0.0},  86.0, {0.00, 0.0, 0.28}, 0.95, "bus_pneumatic_hiss", true, false, {-0.20, 1.05, 1.26}, 1.25});
            add({"door_luggage",    "ch_body",         DoorMotionKind::HOOD_LIFT,        {1.0, 0.0, 0.0}, -78.0, {},                  0.70, "luggage_hatch",      false,false, { 1.80, 0.72, 1.27}, 1.40});
            break;

        case FleetVehicleClass::MOTORCYCLE:
            add({"pannier_l", "ch_body", DoorMotionKind::HINGED_SWING, {1.0, 0.0, 0.0}, -48.0, {}, 0.42, "pannier_click", false, false, {-0.62, 0.78, -0.32}, 0.42});
            add({"pannier_r", "ch_body", DoorMotionKind::HINGED_SWING, {1.0, 0.0, 0.0},  48.0, {}, 0.42, "pannier_click", false, false, {-0.62, 0.78,  0.32}, 0.42});
            break;

        case FleetVehicleClass::RAIL_TRAIN:
            add({"door_fl", "ch_body", DoorMotionKind::HINGED_SWING, {0.0, 1.0, 0.0}, -74.0, {}, 0.75, "loco_cab_door", false, true, { 7.80, 1.85, -1.48}, 0.85});
            add({"door_fr", "ch_body", DoorMotionKind::HINGED_SWING, {0.0, 1.0, 0.0},  74.0, {}, 0.75, "loco_cab_door", false, true, { 7.80, 1.85,  1.48}, 0.85});
            break;

        case FleetVehicleClass::FERRY_SHIP:
            add({"ramp_stern", "ramp_stern", DoorMotionKind::FERRY_RAMP, {0.0, 0.0, 1.0},  18.0, {}, 2.60, "ferry_ramp_hydraulics", true, false, {-48.0, 2.40, 0.0}, 11.5});
            add({"ramp_bow",   "ramp_bow",   DoorMotionKind::FERRY_RAMP, {0.0, 0.0, 1.0}, -18.0, {}, 2.60, "ferry_ramp_hydraulics", true, false, { 48.0, 2.40, 0.0}, 11.5});
            break;

        case FleetVehicleClass::AIRPLANE:
            add({"door_airstair", "ch_body", DoorMotionKind::AIRSTAIR_DROP, {1.0, 0.0, 0.0}, -96.0, {}, 1.80, "airstair_servo", true,  true,  { 6.20, 1.95, -1.15}, 1.10});
            add({"door_cargo",    "ch_body", DoorMotionKind::HINGED_SWING,  {0.0, 0.0, 1.0}, -78.0, {}, 1.40, "cargo_hatch",    true,  false, {-3.40, 1.95, -1.15}, 1.45});
            break;
    }
}

bool VehicleDoorAnimator::hasDoor(const std::string& doorId) const {
    return findDoor(doorId) != nullptr;
}

const DoorRuntimeState* VehicleDoorAnimator::findDoor(const std::string& doorId) const {
    for (const auto& d : doors_) {
        if (d.desc.id == doorId) return &d;
    }
    return nullptr;
}

bool VehicleDoorAnimator::toggleDoor(const std::string& doorId) {
    for (auto& d : doors_) {
        if (d.desc.id == doorId) {
            d.targetOpen = !d.targetOpen;
            d.autoLatched = false;
            lastSoundTag_ = d.desc.soundTag;
            return true;
        }
    }
    return false;
}

bool VehicleDoorAnimator::setDoorOpen(const std::string& doorId, bool open) {
    for (auto& d : doors_) {
        if (d.desc.id == doorId) {
            if (d.targetOpen != open) {
                d.targetOpen = open;
                d.autoLatched = false;
                lastSoundTag_ = d.desc.soundTag;
            }
            return true;
        }
    }
    return false;
}

void VehicleDoorAnimator::closeAllDoors() {
    for (auto& d : doors_) {
        d.targetOpen = false;
    }
}

bool VehicleDoorAnimator::isDoorOpen(const std::string& doorId, double threshold) const {
    const DoorRuntimeState* d = findDoor(doorId);
    return d != nullptr && d->eased01 >= threshold;
}

bool VehicleDoorAnimator::isAnyCabDoorOpen(double threshold) const {
    for (const auto& d : doors_) {
        if (d.desc.isCabEntryDoor && d.eased01 >= threshold) return true;
    }
    return false;
}

bool VehicleDoorAnimator::isInteriorWalkable() const {
    for (const auto& d : doors_) {
        if (d.desc.colliderDetachFlag && d.eased01 >= 0.65) return true;
    }
    return false;
}

void VehicleDoorAnimator::update(double vehicleSpeedMps, double dtSec, bool autoLatchCabAbove12Kmh) {
    const double dt = std::max(0.0, dtSec);
    const double absSpeed = std::abs(vehicleSpeedMps);
    openDoorWarning_ = false;

    for (auto& d : doors_) {
        if (d.desc.isCabEntryDoor && absSpeed > kAutoLatchSpeedMps && (d.targetOpen || d.rawProgress01 > 0.05)) {
            d.openAtSpeedWarning = true;
            openDoorWarning_ = true;
            if (autoLatchCabAbove12Kmh) {
                d.targetOpen = false;
                d.autoLatched = true;
                lastSoundTag_ = "door_auto_latch";
            }
        } else {
            d.openAtSpeedWarning = false;
        }

        const double dur = std::max(0.15, d.desc.durationSec);
        const double step = dt / dur;
        if (d.targetOpen) {
            d.rawProgress01 = std::min(1.0, d.rawProgress01 + step);
        } else {
            d.rawProgress01 = std::max(0.0, d.rawProgress01 - step);
        }

        d.eased01 = cubicEaseInOut(d.rawProgress01);
        d.currentAngleDeg = d.desc.openAngleDeg * d.eased01;
        d.currentOffset = {
            d.desc.slideVector.x * d.eased01,
            d.desc.slideVector.y * d.eased01,
            d.desc.slideVector.z * d.eased01
        };
    }
}

} // namespace gwts
