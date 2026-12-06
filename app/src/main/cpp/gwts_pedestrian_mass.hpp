#pragma once

#include "gwts_street_furniture.hpp"
#include "gwts_urban_builder.hpp"
#include "gwts_world.hpp"
#include <array>
#include <cstdint>
#include <vector>

namespace gwts {

enum class PedestrianAiState : uint8_t {
    SIDEWALK_WALK = 0,
    CROSSWALK_WAIT_RED = 1,
    CROSSWALK_CROSSING = 2,
    RAGDOLL_STRUCK = 3,
    BUS_STOP_WAIT = 4
};

struct PedestrianStrikeEvent {
    bool triggered = false;
    int32_t pedIndex = -1;
    int32_t legalFineEur = 1250;
};

class GwtsPedestrianMassSystem {
public:
    static constexpr int32_t kMaxPedestrians = 500;
    static constexpr int32_t kMaxLod0Near = 28;
    static constexpr float kLod0RadiusM = 28.0f;
    static constexpr float kLod1RadiusM = 150.0f;

    // Strict Data-Oriented Structure-of-Arrays (SoA)
    std::array<double, kMaxPedestrians> posX{};
    std::array<double, kMaxPedestrians> posY{};
    std::array<double, kMaxPedestrians> posZ{};
    std::array<float, kMaxPedestrians> velX{};
    std::array<float, kMaxPedestrians> velZ{};
    std::array<float, kMaxPedestrians> yawRad{};
    std::array<float, kMaxPedestrians> gaitPhase{};
    std::array<float, kMaxPedestrians> baseSpeed{};
    std::array<float, kMaxPedestrians> headLookYaw{};
    std::array<float, kMaxPedestrians> ragdollTimer{};
    std::array<int32_t, kMaxPedestrians> roadSegIdx{};
    std::array<int8_t, kMaxPedestrians> laneDir{};
    std::array<int8_t, kMaxPedestrians> sidewalkSide{};
    std::array<uint8_t, kMaxPedestrians> outfitId{};
    std::array<uint8_t, kMaxPedestrians> hasUmbrella{};
    std::array<PedestrianAiState, kMaxPedestrians> state{};

    int32_t activeCount = 0;
    int32_t lod0Count = 0;
    int32_t lod1Count = 0;
    std::vector<int32_t> lod0Indices;
    std::vector<int32_t> lod1Indices;

    void initCityCrowds(const ContinentalTerrainWorld& world,
                        const UrbanBuilder* urban = nullptr,
                        int32_t desiredCount = kMaxPedestrians);

    PedestrianStrikeEvent step(double dtSec,
                               double camX, double camZ,
                               double playerVehX, double playerVehZ,
                               double playerVehSpeedMps, double playerVehHalfW, double playerVehHalfL,
                               const ContinentalTerrainWorld& world,
                               const StreetFurnitureSystem* furniture,
                               const UrbanBuilder* urban,
                               float densityMultiplier,
                               float speedWeatherMultiplier,
                               bool rainUmbrellas);
};

} // namespace gwts
