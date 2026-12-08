#pragma once

#include "gwts_world.hpp"
#include <cstdint>
#include <vector>

namespace gwts {

enum class TerminalMachineKind : uint8_t {
    STS_GANTRY_CRANE = 0,     // Calais Seaport Ship-to-Shore container crane
    RAIL_STRADDLE_CARRIER = 1,
    DEPOT_FORKLIFT = 2
};

struct TerminalMachineUnit {
    int32_t machineId = 0;
    TerminalMachineKind kind = TerminalMachineKind::STS_GANTRY_CRANE;
    double baseX = 0.0;
    double baseY = 0.0;
    double baseZ = 0.0;
    double posX = 0.0;
    double posY = 0.0;
    double posZ = 0.0;
    double yawRad = 0.0;

    float cyclePhase01 = 0.0f;
    float trolleyOffsetM = 0.0f;
    float spreaderHeightM = 12.0f;
    bool carryingContainer = true;
    double containerX = 0.0;
    double containerY = 0.0;
    double containerZ = 0.0;

    float legHalfWidthM = 3.2f;
    float legHalfLengthM = 5.5f;
    bool yieldedForPlayerBay = false;
    bool pausedCulled = false;
};

class TerminalMachinerySystem {
public:
    static constexpr double kTerminalActiveRadiusM = 350.0;

    std::vector<TerminalMachineUnit> units;
    int32_t activeSimulatedCount = 0;
    int32_t completedContainerCycles = 0;

    void initFromWorld();

    void step(double dtSec,
              double playerX, double playerZ,
              bool hasActiveCargoBay, double bayX, double bayZ);

    bool checkColliderPushout(double& inOutX, double inOutY, double& inOutZ, double actorRadiusM) const;
};

} // namespace gwts
