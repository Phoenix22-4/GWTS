#include "gwts_interaction_ray.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>

namespace gwts {

namespace {

bool rayHitsBuildingWallBeforeDist(const UrbanBuilder* urban,
                                   double ox, double oy, double oz,
                                   double dx, double dy, double dz,
                                   double maxDistM) {
    if (urban == nullptr || maxDistM <= 0.15) return false;
    const int steps = 8;
    const double stepDist = maxDistM / static_cast<double>(steps);
    double px = 0.0, pz = 0.0;
    for (int s = 1; s < steps; ++s) {
        const double t = stepDist * static_cast<double>(s);
        const double sx = ox + dx * t;
        const double sy = oy + dy * t;
        const double sz = oz + dz * t;
        if (urban->checkBuildingCollision(sx, sy, sz, 0.12, px, pz)) {
            return true;
        }
    }
    return false;
}

} // namespace

void GwtsInteractionRaycaster::collectWorldCandidates(const RigidBody& playerVehicle,
                                                      FleetVehicleClass vehicleClass,
                                                      const InteractivePropsSystem& props,
                                                      const UrbanBuilder& urban,
                                                      std::vector<WorldInteractableCandidate>& outCandidates) const {
    outCandidates.clear();

    const Vec3d ax = playerVehicle.orientation.rotate({1.0, 0.0, 0.0});
    const Vec3d ay = playerVehicle.orientation.rotate({0.0, 1.0, 0.0});
    const Vec3d az = playerVehicle.orientation.rotate({0.0, 0.0, 1.0});
    const Vec3d base{
        playerVehicle.pos.x - ay.x * playerVehicle.halfExtents.y,
        playerVehicle.pos.y - ay.y * playerVehicle.halfExtents.y,
        playerVehicle.pos.z - ay.z * playerVehicle.halfExtents.y
    };

    // 1. Driver Cab Door / Entry Socket
    {
        WorldInteractableCandidate c{};
        c.id = 1;
        c.kind = InteractableTargetKind::CAB_DOOR;
        const double xOff = (vehicleClass == FleetVehicleClass::SEMI_TRUCK) ? 2.6 : 0.4;
        const double zOff = -(playerVehicle.halfExtents.z + 0.15);
        c.worldX = base.x + ax.x * xOff + az.x * zOff;
        c.worldY = base.y + 1.35;
        c.worldZ = base.z + ax.z * xOff + az.z * zOff;
        c.radiusM = 1.25f;
        c.hasSecondaryAction = true;
        std::snprintf(c.promptLabel, sizeof(c.promptLabel),
                      multiActionToggleIdx_ == 0 ? "[Open Driver Door]" :
                      (multiActionToggleIdx_ == 1 ? "[Enter Cab]" : "[Inspect Tires]"));
        outCandidates.push_back(c);
    }

    // 2. Tire Inspection / Trailer Hitch Rear Socket
    {
        WorldInteractableCandidate c{};
        c.id = 2;
        c.kind = InteractableTargetKind::TIRE_INSPECT;
        const double xOff = -playerVehicle.halfExtents.x * 0.65;
        const double zOff = playerVehicle.halfExtents.z + 0.12;
        c.worldX = base.x + ax.x * xOff + az.x * zOff;
        c.worldY = base.y + 0.62;
        c.worldZ = base.z + ax.z * xOff + az.z * zOff;
        c.radiusM = 1.15f;
        std::snprintf(c.promptLabel, sizeof(c.promptLabel), "[Inspect Tire]");
        outCandidates.push_back(c);
    }
    if (vehicleClass == FleetVehicleClass::SEMI_TRUCK) {
        WorldInteractableCandidate c{};
        c.id = 3;
        c.kind = InteractableTargetKind::TRAILER_HITCH;
        c.worldX = base.x - ax.x * 2.2;
        c.worldY = base.y + 1.15;
        c.worldZ = base.z - ax.z * 2.2;
        c.radiusM = 1.20f;
        std::snprintf(c.promptLabel, sizeof(c.promptLabel), "[Couple Fifth-Wheel]");
        outCandidates.push_back(c);
    }

    // 3. Nearby Interactive Props (Fuel Dispensers, Pallets, Rail Switches)
    for (const auto& p : props.props) {
        if (std::abs(p.x - playerVehicle.pos.x) > 120.0 && std::abs(p.z - playerVehicle.pos.z) > 120.0) continue;
        WorldInteractableCandidate c{};
        c.id = 100 + p.id;
        c.worldX = p.x;
        c.worldY = p.y + 1.1;
        c.worldZ = p.z;
        c.radiusM = 1.4f;
        if (p.type == PropType::FUEL_DISPENSER) {
            c.kind = InteractableTargetKind::FUEL_NOZZLE;
            std::snprintf(c.promptLabel, sizeof(c.promptLabel), "[Refuel Diesel]");
            outCandidates.push_back(c);
        } else if (p.type == PropType::EURO_PALLET_STACK || p.type == PropType::SHIPPING_CONTAINER_40FT) {
            c.kind = InteractableTargetKind::CARGO_PALLET;
            std::snprintf(c.promptLabel, sizeof(c.promptLabel), "[Load Cargo Pallet]");
            outCandidates.push_back(c);
        } else if (p.type == PropType::RAIL_CROSSING_BARRIER) {
            c.kind = InteractableTargetKind::RAIL_SWITCH;
            std::snprintf(c.promptLabel, sizeof(c.promptLabel), "[Toggle Rail Switch]");
            outCandidates.push_back(c);
        }
    }

    // 4. Nearby Logistics Depots / Dispatch Terminals
    for (const auto& b : urban.buildings) {
        if (!b.hasLoadingDock && b.type != BuildingType::FREIGHT_DEPOT && b.type != BuildingType::LOGISTICS_WAREHOUSE) continue;
        if (std::abs(b.originX - playerVehicle.pos.x) > 140.0 || std::abs(b.originZ - playerVehicle.pos.z) > 140.0) continue;
        WorldInteractableCandidate c{};
        c.id = 2000 + b.id;
        c.kind = InteractableTargetKind::DISPATCH_TERMINAL;
        const float cs = std::cos(b.rotationRad);
        const float sn = std::sin(b.rotationRad);
        c.worldX = b.originX + cs * (b.widthX * 0.52);
        c.worldY = b.foundationY + 1.3;
        c.worldZ = b.originZ + sn * (b.widthX * 0.52);
        c.radiusM = 1.6f;
        std::snprintf(c.promptLabel, sizeof(c.promptLabel), "[Enter Terminal]");
        outCandidates.push_back(c);
    }
}

InteractionRayResult GwtsInteractionRaycaster::trace(double camX, double camY, double camZ,
                                                     double lookDirX, double lookDirY, double lookDirZ,
                                                     const std::vector<WorldInteractableCandidate>& candidates,
                                                     const UrbanBuilder* wallOccluder) const {
    InteractionRayResult best{};
    const double dLen = std::sqrt(lookDirX * lookDirX + lookDirY * lookDirY + lookDirZ * lookDirZ);
    if (dLen < 1e-6) return best;
    const double dx = lookDirX / dLen;
    const double dy = lookDirY / dLen;
    const double dz = lookDirZ / dLen;

    double bestScore = 1e9;
    for (const auto& c : candidates) {
        const double vx = c.worldX - camX;
        const double vy = c.worldY - camY;
        const double vz = c.worldZ - camZ;
        const double proj = vx * dx + vy * dy + vz * dz;
        if (proj < -0.25 || proj > kMaxReachM + c.radiusM) continue;

        const double clampedT = std::clamp(proj, 0.0, kMaxReachM);
        const double cx = camX + dx * clampedT;
        const double cy = camY + dy * clampedT;
        const double cz = camZ + dz * clampedT;
        const double perpDist = std::sqrt((c.worldX - cx) * (c.worldX - cx) +
                                          (c.worldY - cy) * (c.worldY - cy) +
                                          (c.worldZ - cz) * (c.worldZ - cz));
        const double hitThresh = kSphereRadiusM + c.radiusM;
        if (perpDist > hitThresh) continue;

        const double totalDist = std::sqrt(vx * vx + vy * vy + vz * vz);
        if (totalDist > kMaxReachM + c.radiusM) continue;

        // Solid building wall occlusion check prevents false triggers through walls
        if (rayHitsBuildingWallBeforeDist(wallOccluder, camX, camY, camZ,
                                          vx / std::max(1e-4, totalDist),
                                          vy / std::max(1e-4, totalDist),
                                          vz / std::max(1e-4, totalDist),
                                          totalDist - 0.15)) {
            continue;
        }

        const double score = totalDist + perpDist * 0.85;
        if (score < bestScore) {
            bestScore = score;
            best.hasTarget = true;
            best.targetId = c.id;
            best.kind = c.kind;
            best.distanceM = totalDist;
            best.hitX = c.worldX;
            best.hitY = c.worldY;
            best.hitZ = c.worldZ;
            best.actionVariant = multiActionToggleIdx_;
            std::snprintf(best.activePrompt, sizeof(best.activePrompt), "%s", c.promptLabel);
        }
    }
    return best;
}

} // namespace gwts
