#pragma once

#include "gwts_math.hpp"
#include "gwts_world.hpp"
#include <array>
#include <cstdint>

namespace gwts {

enum class FuelHoseStage : int32_t {
    IDLE = 0,
    HOLDING_NOZZLE = 1,
    PLUGGED_IN = 2,
    PUMPING = 3,
    BREAKAWAY_FINE = 4
};

struct InspectionReport {
    bool open = false;
    float tirePressureBar = 8.4f;
    float treadDepthMm = 11.2f;
    float airSystemBar = 9.2f;
    bool hosesCoupled = true;
    bool engineFluidOk = true;
    int32_t inspectedPoints = 0;
};

struct FuelingSessionState {
    FuelHoseStage stage = FuelHoseStage::IDLE;
    double dispenserX = 0.0;
    double dispenserY = 0.0;
    double dispenserZ = 0.0;
    double tankCapX = 0.0;
    double tankCapY = 0.0;
    double tankCapZ = 0.0;
    float tankCapacityLiters = 800.0f;
    float currentFuelLiters = 560.0f;
    float sessionLitersAdded = 0.0f;
    float dieselPricePerLiter = 1.68f;
    int32_t sessionCostEur = 0;
    int32_t breakawayFineEur = 0;
    bool tankCapOpen = false;
};

struct PalletJackState {
    bool carryingPallet = false;
    int32_t loadedPalletsCount = 0;
    float loadProgress01 = 0.0f;
};

class GwtsWalkaroundSystem {
public:
    static constexpr double kMaxHoseReachM = 6.2;
    static constexpr float kPumpRateLitersPerSec = 42.0f;
    static constexpr int32_t kBreakawayRepairFineEur = 350;

    InspectionReport inspection{};
    FuelingSessionState fuel{};
    PalletJackState cargo{};

    void grabFuelNozzle(double dispX, double dispY, double dispZ, float currentFuel01, float capLiters = 800.0f);
    void plugNozzleIntoTank(double tankX, double tankY, double tankZ);
    void replaceNozzleOnPump();

    // Steps active pumping (while holdToPump==true) and breakaway guard if vehicle drives away plugged
    int32_t updateFueling(double dtSec, bool holdToPump,
                          double vehicleX, double vehicleY, double vehicleZ,
                          float& ioFuelLevel01, int64_t& ioCompanyBalanceEur);

    void evaluateHoseBezier(std::array<Vec3d, 13>& outPoints13, double catenarySagM = 0.65) const;

    void inspectTire(float brakeHealth01, float engineHealth01, float airBar);
    void interactPallet();

    bool buildFuelHoseRichMesh(double offX, double offY, double offZ, RichMeshData& outMesh) const;
};

} // namespace gwts
