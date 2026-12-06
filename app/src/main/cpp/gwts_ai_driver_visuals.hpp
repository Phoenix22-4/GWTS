#pragma once

#include "gwts_door_animator.hpp"
#include "gwts_world.hpp"
#include <array>
#include <cstdint>
#include <vector>

namespace gwts {

struct AiVehicleDriverInput {
    int32_t vehicleId = 0;
    FleetVehicleClass vehicleClass = FleetVehicleClass::EXECUTIVE_SEDAN;
    double worldX = 0.0;
    double worldY = 0.0;
    double worldZ = 0.0;
    double yawRad = 0.0;
    float steerAngleRad = 0.0f;
    float speedMps = 0.0f;
    bool isParkedEmpty = false;
    bool isTrainEngine = false;
    int32_t variantId = 0; // 0..3
};

struct VisibleAiDriverInstance {
    int32_t vehicleId = 0;
    int32_t variantId = 0;
    bool isTrainEngineer = false;
    double worldX = 0.0;
    double worldY = 0.0;
    double worldZ = 0.0;
    double facingYawRad = 0.0;
    float armSteerAngleRad = 0.0f;
    float distanceM = 0.0f;
};

class GwtsAiDriverVisuals {
public:
    static constexpr float kCullDistanceM = 65.0f;
    static constexpr int32_t kNumVariants = 4;

    static void getDriverSeatLocalOffset(FleetVehicleClass cls, bool isTrainEngine,
                                         float& outLocalRight, float& outLocalUp, float& outLocalFwd);

    static RichMeshData buildSeatedDriverBustMesh(int32_t variantId, bool trainEngineer = false);

    static void evaluateVisibleDrivers(double camX, double camY, double camZ,
                                       const std::vector<AiVehicleDriverInput>& vehicles,
                                       std::vector<VisibleAiDriverInstance>& outVisible);

    static void buildInstanceModelMatrix(const VisibleAiDriverInstance& inst,
                                         float offX, float offY, float offZ,
                                         float out16[16]);
};

} // namespace gwts
