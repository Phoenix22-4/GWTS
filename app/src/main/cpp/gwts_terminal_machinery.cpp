#include "gwts_terminal_machinery.hpp"
#include <algorithm>
#include <cmath>

namespace gwts {

void TerminalMachinerySystem::initFromWorld() {
    units.clear();
    activeSimulatedCount = 0;
    completedContainerCycles = 0;

    // 1. 3 Ship-to-Shore Gantry Cranes along Calais Seaport quay (x = -6165, y = 2.40m)
    const double craneZ[3] = {-160.0, -45.0, 110.0};
    for (int i = 0; i < 3; ++i) {
        TerminalMachineUnit u{};
        u.machineId = 600 + i;
        u.kind = TerminalMachineKind::STS_GANTRY_CRANE;
        u.baseX = -6162.0;
        u.baseY = HubSeaport::kQuayY;
        u.baseZ = craneZ[i];
        u.posX = u.baseX;
        u.posY = u.baseY;
        u.posZ = u.baseZ;
        u.yawRad = 3.14159265; // Boom reaching west over docked vessels
        u.cyclePhase01 = static_cast<float>(i) * 0.33f;
        u.legHalfWidthM = 2.8f;
        u.legHalfLengthM = 4.6f;
        units.push_back(u);
    }

    // 2. 2 Rail Yard Straddle Carriers along Metro Freight Rail Corridor
    const double straddleZ[2] = {-85.0, 95.0};
    for (int i = 0; i < 2; ++i) {
        TerminalMachineUnit u{};
        u.machineId = 620 + i;
        u.kind = TerminalMachineKind::RAIL_STRADDLE_CARRIER;
        u.baseX = 276.0;
        u.baseY = 14.0;
        u.baseZ = straddleZ[i];
        u.posX = u.baseX;
        u.posY = u.baseY;
        u.posZ = u.baseZ;
        u.yawRad = 1.5707963;
        u.cyclePhase01 = 0.2f + 0.45f * i;
        u.legHalfWidthM = 2.1f;
        u.legHalfLengthM = 3.4f;
        units.push_back(u);
    }

    // 3. 3 Depot Forklifts (HQ Yard + Calais Quay Yard + Airport Freight Apron)
    const double forkCoords[3][3] = {
        {-502.0, 14.0, 224.0},
        {-6065.0, HubSeaport::kQuayY, -62.0},
        {-2410.0, HubAirport::kElevationY, -3300.0}
    };
    for (int i = 0; i < 3; ++i) {
        TerminalMachineUnit u{};
        u.machineId = 640 + i;
        u.kind = TerminalMachineKind::DEPOT_FORKLIFT;
        u.baseX = forkCoords[i][0];
        u.baseY = forkCoords[i][1];
        u.baseZ = forkCoords[i][2];
        u.posX = u.baseX;
        u.posY = u.baseY;
        u.posZ = u.baseZ;
        u.cyclePhase01 = 0.15f * i;
        u.legHalfWidthM = 0.9f;
        u.legHalfLengthM = 1.6f;
        units.push_back(u);
    }
}

void TerminalMachinerySystem::step(double dtSec,
                                   double playerX, double playerZ,
                                   bool hasActiveCargoBay, double bayX, double bayZ) {
    const double dt = std::clamp(dtSec, 0.001, 0.15);
    activeSimulatedCount = 0;

    for (auto& u : units) {
        const double distToPlayer = std::hypot(u.baseX - playerX, u.baseZ - playerZ);
        if (distToPlayer > kTerminalActiveRadiusM) {
            u.pausedCulled = true;
            continue;
        }
        u.pausedCulled = false;
        activeSimulatedCount++;

        const float prevPhase = u.cyclePhase01;
        const float cycleRate = (u.kind == TerminalMachineKind::DEPOT_FORKLIFT) ? 0.09f : 0.055f;
        u.cyclePhase01 += static_cast<float>(dt) * cycleRate;
        if (u.cyclePhase01 >= 1.0f) {
            u.cyclePhase01 -= 1.0f;
            completedContainerCycles++;
        }
        const float p = u.cyclePhase01;

        if (u.kind == TerminalMachineKind::STS_GANTRY_CRANE) {
            // Deterministic 4-phase ISO container cycle:
            // [0..0.25] lower spreader at ship bay -> [0.25..0.55] hoist & trolley east to dock stack
            // -> [0.55..0.75] lower & release -> [0.75..1.0] retract west over ship
            if (p < 0.25f) {
                const float k = p / 0.25f;
                u.trolleyOffsetM = -24.0f;
                u.spreaderHeightM = 16.0f - 10.5f * std::sin(k * 3.14159f);
                u.carryingContainer = (k > 0.5f);
            } else if (p < 0.55f) {
                const float k = (p - 0.25f) / 0.30f;
                const float sm = k * k * (3.0f - 2.0f * k);
                u.trolleyOffsetM = -24.0f + 36.0f * sm;
                u.spreaderHeightM = 16.0f;
                u.carryingContainer = true;
            } else if (p < 0.75f) {
                const float k = (p - 0.55f) / 0.20f;
                u.trolleyOffsetM = 12.0f;
                u.spreaderHeightM = 16.0f - 11.5f * std::sin(k * 3.14159f);
                u.carryingContainer = (k < 0.5f);
            } else {
                const float k = (p - 0.75f) / 0.25f;
                const float sm = k * k * (3.0f - 2.0f * k);
                u.trolleyOffsetM = 12.0f - 36.0f * sm;
                u.spreaderHeightM = 16.0f;
                u.carryingContainer = false;
            }
            // Note: gantry base is on quay (-6162); docked ferry hull is at x=-6256.. -6194 so crane spreader clears ship
            u.posX = u.baseX;
            u.posY = u.baseY;
            u.posZ = u.baseZ;
            u.containerX = u.baseX + u.trolleyOffsetM;
            u.containerY = u.baseY + u.spreaderHeightM;
            u.containerZ = u.baseZ;
            (void)prevPhase;
        } else if (u.kind == TerminalMachineKind::RAIL_STRADDLE_CARRIER) {
            const float travelZ = std::sin(p * 6.283185f) * 18.0f;
            u.posX = u.baseX;
            u.posY = u.baseY;
            u.posZ = u.baseZ + travelZ;
            u.carryingContainer = (p < 0.6f);
            u.containerX = u.posX;
            u.containerY = u.baseY + 3.2;
            u.containerZ = u.posZ;
        } else {
            // Warehouse Forklift with automatic bay-slot yield when player backs up near cargo bay
            const double distToBay = hasActiveCargoBay ? std::hypot(u.baseX - bayX, u.baseZ - bayZ) : 999.0;
            u.yieldedForPlayerBay = (distToBay < 26.0);
            if (u.yieldedForPlayerBay) {
                // Park neatly 18m aside from player's backing slot
                const double awayX = (u.baseX >= bayX) ? 1.0 : -1.0;
                u.posX = bayX + awayX * 19.0;
                u.posZ = bayZ - 14.0;
                u.carryingContainer = false;
            } else {
                const double ang = static_cast<double>(p) * 6.283185;
                u.posX = u.baseX + std::cos(ang) * 9.0;
                u.posZ = u.baseZ + std::sin(ang) * 5.0;
                u.yawRad = std::atan2(-std::cos(ang), -std::sin(ang));
                u.carryingContainer = true;
            }
            u.containerX = u.posX;
            u.containerY = u.baseY + 0.9;
            u.containerZ = u.posZ;
        }
    }
}

bool TerminalMachinerySystem::checkColliderPushout(double& inOutX, double inOutY, double& inOutZ,
                                                   double actorRadiusM) const {
    bool hit = false;
    for (const auto& u : units) {
        if (u.pausedCulled) continue;
        if (std::abs(inOutY - u.baseY) > 6.0) continue;

        if (u.kind == TerminalMachineKind::STS_GANTRY_CRANE) {
            // Solid colliders on the two dock gantry portal leg rails (Z +- 7.5 m)
            for (int leg = -1; leg <= 1; leg += 2) {
                const double lx = u.baseX;
                const double lz = u.baseZ + leg * 7.5;
                const double dx = inOutX - lx;
                const double dz = inOutZ - lz;
                const double rad = 2.2 + actorRadiusM;
                const double d = std::hypot(dx, dz);
                if (d > 1e-4 && d < rad) {
                    inOutX = lx + (dx / d) * rad;
                    inOutZ = lz + (dz / d) * rad;
                    hit = true;
                }
            }
        } else {
            const double dx = inOutX - u.posX;
            const double dz = inOutZ - u.posZ;
            const double rad = static_cast<double>(std::max(u.legHalfWidthM, u.legHalfLengthM)) + actorRadiusM;
            const double d = std::hypot(dx, dz);
            if (d > 1e-4 && d < rad) {
                inOutX = u.posX + (dx / d) * rad;
                inOutZ = u.posZ + (dz / d) * rad;
                hit = true;
            }
        }
    }
    return hit;
}

} // namespace gwts
