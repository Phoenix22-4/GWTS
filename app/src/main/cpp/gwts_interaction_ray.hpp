#pragma once

#include "gwts_door_animator.hpp"
#include "gwts_interactive_props.hpp"
#include "gwts_math.hpp"
#include "gwts_physics_rb.hpp"
#include "gwts_urban_builder.hpp"
#include "gwts_vehicle_registry.hpp"
#include <cstdint>
#include <string>
#include <vector>

namespace gwts {

enum class InteractableTargetKind : int32_t {
    NONE = 0,
    CAB_DOOR = 1,
    TRAILER_HITCH = 2,
    FUEL_NOZZLE = 3,
    CARGO_PALLET = 4,
    RAIL_SWITCH = 5,
    DISPATCH_TERMINAL = 6,
    TIRE_INSPECT = 7
};

struct WorldInteractableCandidate {
    int32_t id = -1;
    InteractableTargetKind kind = InteractableTargetKind::NONE;
    double worldX = 0.0;
    double worldY = 0.0;
    double worldZ = 0.0;
    float radiusM = 0.85f;
    char promptLabel[48] = "";
    char secondaryLabel[48] = "";
    bool hasSecondaryAction = false;
};

struct InteractionRayResult {
    bool hasTarget = false;
    int32_t targetId = -1;
    InteractableTargetKind kind = InteractableTargetKind::NONE;
    double distanceM = 0.0;
    double hitX = 0.0;
    double hitY = 0.0;
    double hitZ = 0.0;
    int32_t actionVariant = 0; // toggles multi-action near vehicles
    char activePrompt[48] = "";
};

class GwtsInteractionRaycaster {
public:
    static constexpr double kMaxReachM = 2.6;
    static constexpr double kSphereRadiusM = 0.42;

    int32_t multiActionToggleIdx_ = 0;

    void cycleActionVariant() { multiActionToggleIdx_ = (multiActionToggleIdx_ + 1) % 3; }

    void collectWorldCandidates(const RigidBody& playerVehicle,
                                FleetVehicleClass vehicleClass,
                                const InteractivePropsSystem& props,
                                const UrbanBuilder& urban,
                                std::vector<WorldInteractableCandidate>& outCandidates) const;

    InteractionRayResult trace(double camX, double camY, double camZ,
                               double lookDirX, double lookDirY, double lookDirZ,
                               const std::vector<WorldInteractableCandidate>& candidates,
                               const UrbanBuilder* wallOccluder = nullptr) const;
};

} // namespace gwts
