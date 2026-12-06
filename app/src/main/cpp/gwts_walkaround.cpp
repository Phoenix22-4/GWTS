#include "gwts_walkaround.hpp"
#include <algorithm>
#include <cmath>

namespace gwts {

void GwtsWalkaroundSystem::grabFuelNozzle(double dispX, double dispY, double dispZ, float currentFuel01, float capLiters) {
    fuel.dispenserX = dispX;
    fuel.dispenserY = dispY + 1.15;
    fuel.dispenserZ = dispZ;
    fuel.tankCapX = dispX;
    fuel.tankCapY = dispY + 1.05;
    fuel.tankCapZ = dispZ;
    fuel.tankCapacityLiters = std::max(60.0f, capLiters);
    fuel.currentFuelLiters = std::clamp(currentFuel01, 0.0f, 1.0f) * fuel.tankCapacityLiters;
    fuel.sessionLitersAdded = 0.0f;
    fuel.sessionCostEur = 0;
    fuel.breakawayFineEur = 0;
    fuel.tankCapOpen = false;
    fuel.stage = FuelHoseStage::HOLDING_NOZZLE;
}

void GwtsWalkaroundSystem::plugNozzleIntoTank(double tankX, double tankY, double tankZ) {
    fuel.tankCapX = tankX;
    fuel.tankCapY = tankY;
    fuel.tankCapZ = tankZ;
    fuel.tankCapOpen = true;
    fuel.stage = FuelHoseStage::PLUGGED_IN;
}

void GwtsWalkaroundSystem::replaceNozzleOnPump() {
    fuel.tankCapOpen = false;
    fuel.stage = FuelHoseStage::IDLE;
}

int32_t GwtsWalkaroundSystem::updateFueling(double dtSec, bool holdToPump,
                                            double vehicleX, double vehicleY, double vehicleZ,
                                            float& ioFuelLevel01, int64_t& ioCompanyBalanceEur) {
    if (fuel.stage == FuelHoseStage::IDLE) return 0;

    if (fuel.stage == FuelHoseStage::PLUGGED_IN || fuel.stage == FuelHoseStage::PUMPING) {
        const double distM = std::hypot(vehicleX - fuel.dispenserX, vehicleZ - fuel.dispenserZ);
        if (distM > kMaxHoseReachM) {
            fuel.stage = FuelHoseStage::BREAKAWAY_FINE;
            fuel.tankCapOpen = false;
            fuel.breakawayFineEur = kBreakawayRepairFineEur;
            ioCompanyBalanceEur -= kBreakawayRepairFineEur;
            return kBreakawayRepairFineEur;
        }
        fuel.tankCapX = vehicleX;
        fuel.tankCapY = vehicleY + 0.95;
        fuel.tankCapZ = vehicleZ;

        if (holdToPump && fuel.currentFuelLiters < fuel.tankCapacityLiters) {
            fuel.stage = FuelHoseStage::PUMPING;
            const float room = fuel.tankCapacityLiters - fuel.currentFuelLiters;
            const float deltaL = std::min(room, kPumpRateLitersPerSec * static_cast<float>(std::max(0.0, dtSec)));
            fuel.currentFuelLiters += deltaL;
            fuel.sessionLitersAdded += deltaL;
            const int32_t newCost = static_cast<int32_t>(std::round(fuel.sessionLitersAdded * fuel.dieselPricePerLiter));
            const int32_t diffCost = newCost - fuel.sessionCostEur;
            if (diffCost > 0) {
                ioCompanyBalanceEur -= diffCost;
                fuel.sessionCostEur = newCost;
            }
            ioFuelLevel01 = std::clamp(fuel.currentFuelLiters / fuel.tankCapacityLiters, 0.0f, 1.0f);
        } else {
            fuel.stage = FuelHoseStage::PLUGGED_IN;
        }
    }
    return 0;
}

void GwtsWalkaroundSystem::evaluateHoseBezier(std::array<Vec3d, 13>& outPoints13, double catenarySagM) const {
    const Vec3d p0{fuel.dispenserX, fuel.dispenserY, fuel.dispenserZ};
    const Vec3d p2{fuel.tankCapX, fuel.tankCapY, fuel.tankCapZ};
    const double midY = std::min(p0.y, p2.y) - std::max(0.15, catenarySagM);
    const Vec3d p1{(p0.x + p2.x) * 0.5, std::max(0.15, midY), (p0.z + p2.z) * 0.5};

    for (int i = 0; i <= 12; ++i) {
        const double t = static_cast<double>(i) / 12.0;
        const double u = 1.0 - t;
        outPoints13[i] = {
            u * u * p0.x + 2.0 * u * t * p1.x + t * t * p2.x,
            u * u * p0.y + 2.0 * u * t * p1.y + t * t * p2.y,
            u * u * p0.z + 2.0 * u * t * p1.z + t * t * p2.z
        };
    }
}

void GwtsWalkaroundSystem::inspectTire(float brakeHealth01, float engineHealth01, float airBar) {
    inspection.open = true;
    inspection.tirePressureBar = 8.1f + 0.6f * std::clamp(brakeHealth01, 0.0f, 1.0f);
    inspection.treadDepthMm = 6.5f + 5.5f * std::clamp(brakeHealth01, 0.0f, 1.0f);
    inspection.airSystemBar = airBar;
    inspection.engineFluidOk = (engineHealth01 > 0.35f);
    inspection.inspectedPoints++;
}

void GwtsWalkaroundSystem::interactPallet() {
    if (!cargo.carryingPallet) {
        cargo.carryingPallet = true;
        cargo.loadProgress01 = 0.5f;
    } else {
        cargo.carryingPallet = false;
        cargo.loadedPalletsCount++;
        cargo.loadProgress01 = 1.0f;
    }
}

bool GwtsWalkaroundSystem::buildFuelHoseRichMesh(double offX, double offY, double offZ, RichMeshData& outMesh) const {
    outMesh.vertices10.clear();
    outMesh.indices.clear();
    outMesh.vertexCount = 0;
    outMesh.indexCount = 0;
    if (fuel.stage != FuelHoseStage::HOLDING_NOZZLE &&
        fuel.stage != FuelHoseStage::PLUGGED_IN &&
        fuel.stage != FuelHoseStage::PUMPING) {
        return false;
    }

    std::array<Vec3d, 13> pts{};
    evaluateHoseBezier(pts, 0.65);

    const float halfW = 0.032f;
    for (int i = 0; i < 12; ++i) {
        const float x0 = static_cast<float>(pts[i].x - offX);
        const float y0 = static_cast<float>(pts[i].y - offY);
        const float z0 = static_cast<float>(pts[i].z - offZ);
        const float x1 = static_cast<float>(pts[i + 1].x - offX);
        const float y1 = static_cast<float>(pts[i + 1].y - offY);
        const float z1 = static_cast<float>(pts[i + 1].z - offZ);

        float dx = x1 - x0, dz = z1 - z0;
        const float len = std::sqrt(dx * dx + dz * dz);
        float rx = 0.0f, rz = halfW;
        if (len > 1e-4f) {
            rx = (-dz / len) * halfW;
            rz = (dx / len) * halfW;
        }
        const int32_t base = static_cast<int32_t>(outMesh.vertices10.size() / 10);
        const float verts[4][3] = {
            {x0 - rx, y0, z0 - rz},
            {x0 + rx, y0, z0 + rz},
            {x1 + rx, y1, z1 + rz},
            {x1 - rx, y1, z1 - rz}
        };
        for (int k = 0; k < 4; ++k) {
            outMesh.vertices10.push_back(verts[k][0]);
            outMesh.vertices10.push_back(verts[k][1]);
            outMesh.vertices10.push_back(verts[k][2]);
            outMesh.vertices10.push_back(0.0f);
            outMesh.vertices10.push_back(1.0f);
            outMesh.vertices10.push_back(0.0f);
            outMesh.vertices10.push_back(0.08f);
            outMesh.vertices10.push_back(0.09f);
            outMesh.vertices10.push_back(0.11f);
            outMesh.vertices10.push_back(0.0f);
        }
        outMesh.indices.push_back(base + 0); outMesh.indices.push_back(base + 1); outMesh.indices.push_back(base + 2);
        outMesh.indices.push_back(base + 0); outMesh.indices.push_back(base + 2); outMesh.indices.push_back(base + 3);
    }

    outMesh.vertexCount = static_cast<int32_t>(outMesh.vertices10.size() / 10);
    outMesh.indexCount = static_cast<int32_t>(outMesh.indices.size());
    return !outMesh.empty();
}

} // namespace gwts
