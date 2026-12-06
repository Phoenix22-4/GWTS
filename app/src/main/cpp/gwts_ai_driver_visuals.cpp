#include "gwts_ai_driver_visuals.hpp"
#include <algorithm>
#include <cmath>

namespace gwts {

namespace {

void appendDriverBox(RichMeshData& out,
                     float cx, float cy, float cz,
                     float hx, float hy, float hz,
                     float r, float g, float b) {
    const float corners[8][3] = {
        {cx - hx, cy - hy, cz - hz},
        {cx + hx, cy - hy, cz - hz},
        {cx + hx, cy + hy, cz - hz},
        {cx - hx, cy + hy, cz - hz},
        {cx - hx, cy - hy, cz + hz},
        {cx + hx, cy - hy, cz + hz},
        {cx + hx, cy + hy, cz + hz},
        {cx - hx, cy + hy, cz + hz},
    };
    const int faces[6][4] = {
        {0, 3, 2, 1}, // -Z
        {4, 5, 6, 7}, // +Z
        {0, 4, 7, 3}, // -X
        {1, 2, 6, 5}, // +X
        {3, 7, 6, 2}, // +Y
        {0, 1, 5, 4}, // -Y
    };
    const float norms[6][3] = {
        {0.0f, 0.0f, -1.0f},
        {0.0f, 0.0f, 1.0f},
        {-1.0f, 0.0f, 0.0f},
        {1.0f, 0.0f, 0.0f},
        {0.0f, 1.0f, 0.0f},
        {0.0f, -1.0f, 0.0f},
    };
    for (int f = 0; f < 6; ++f) {
        const int32_t fb = out.vertexCount;
        for (int k = 0; k < 4; ++k) {
            const float* p = corners[faces[f][k]];
            out.vertices10.push_back(p[0]);
            out.vertices10.push_back(p[1]);
            out.vertices10.push_back(p[2]);
            out.vertices10.push_back(norms[f][0]);
            out.vertices10.push_back(norms[f][1]);
            out.vertices10.push_back(norms[f][2]);
            out.vertices10.push_back(r);
            out.vertices10.push_back(g);
            out.vertices10.push_back(b);
            out.vertices10.push_back(0.0f);
            out.vertexCount++;
        }
        out.indices.push_back(fb + 0);
        out.indices.push_back(fb + 1);
        out.indices.push_back(fb + 2);
        out.indices.push_back(fb + 0);
        out.indices.push_back(fb + 2);
        out.indices.push_back(fb + 3);
        out.indexCount += 6;
    }
}

} // namespace

void GwtsAiDriverVisuals::getDriverSeatLocalOffset(FleetVehicleClass cls, bool isTrainEngine,
                                                    float& outLocalRight, float& outLocalUp, float& outLocalFwd) {
    if (isTrainEngine || cls == FleetVehicleClass::RAIL_TRAIN) {
        outLocalRight = -0.68f;
        outLocalUp = 2.15f;
        outLocalFwd = 5.45f;
        return;
    }
    switch (cls) {
        case FleetVehicleClass::SEMI_TRUCK:
            outLocalRight = -0.62f;
            outLocalUp = 1.72f;
            outLocalFwd = 1.78f;
            break;
        case FleetVehicleClass::CITY_BUS:
            outLocalRight = -0.72f;
            outLocalUp = 1.48f;
            outLocalFwd = 4.65f;
            break;
        case FleetVehicleClass::DELIVERY_VAN:
            outLocalRight = -0.48f;
            outLocalUp = 1.18f;
            outLocalFwd = 1.25f;
            break;
        case FleetVehicleClass::MINIVAN:
            outLocalRight = -0.44f;
            outLocalUp = 0.88f;
            outLocalFwd = 0.55f;
            break;
        case FleetVehicleClass::MOTORCYCLE:
            outLocalRight = 0.0f;
            outLocalUp = 0.92f;
            outLocalFwd = -0.10f;
            break;
        case FleetVehicleClass::FERRY_SHIP:
            outLocalRight = -1.20f;
            outLocalUp = 7.40f;
            outLocalFwd = 12.50f;
            break;
        case FleetVehicleClass::AIRPLANE:
            outLocalRight = -0.42f;
            outLocalUp = 1.95f;
            outLocalFwd = 6.20f;
            break;
        case FleetVehicleClass::EXECUTIVE_SEDAN:
        default:
            outLocalRight = -0.40f;
            outLocalUp = 0.72f;
            outLocalFwd = 0.25f;
            break;
    }
}

RichMeshData GwtsAiDriverVisuals::buildSeatedDriverBustMesh(int32_t variantId, bool trainEngineer) {
    RichMeshData out;
    out.vertices10.reserve(240 * 10);
    out.indices.reserve(360);

    const float shirtPalette[kNumVariants][3] = {
        {0.92f, 0.54f, 0.12f}, // Hi-vis logistics vest
        {0.16f, 0.34f, 0.58f}, // Navy transit uniform
        {0.24f, 0.26f, 0.30f}, // Charcoal jacket
        {0.58f, 0.20f, 0.20f}, // Burgundy driver sweater
    };
    const float skinPalette[kNumVariants][3] = {
        {0.82f, 0.65f, 0.52f},
        {0.68f, 0.48f, 0.36f},
        {0.88f, 0.74f, 0.62f},
        {0.46f, 0.31f, 0.22f},
    };
    const int vIdx = std::clamp(variantId, 0, kNumVariants - 1);
    const float tr = trainEngineer ? 0.14f : shirtPalette[vIdx][0];
    const float tg = trainEngineer ? 0.20f : shirtPalette[vIdx][1];
    const float tb = trainEngineer ? 0.36f : shirtPalette[vIdx][2];
    const float sr = skinPalette[vIdx][0];
    const float sg = skinPalette[vIdx][1];
    const float sb = skinPalette[vIdx][2];

    // Torso bust (12 tris)
    appendDriverBox(out, 0.0f, 0.28f, -0.02f, 0.20f, 0.25f, 0.11f, tr, tg, tb);
    // Collar + Neck (12 tris)
    appendDriverBox(out, 0.0f, 0.56f, 0.00f, 0.055f, 0.05f, 0.055f, sr, sg, sb);
    // Head (12 tris)
    appendDriverBox(out, 0.0f, 0.69f, 0.02f, 0.095f, 0.11f, 0.105f, sr, sg, sb);
    // Cap / Hair (12 tris)
    appendDriverBox(out, 0.0f, 0.78f, 0.04f, 0.10f, 0.045f, 0.13f,
                    trainEngineer ? 0.10f : 0.18f,
                    trainEngineer ? 0.15f : 0.20f,
                    trainEngineer ? 0.26f : 0.24f);
    // Left Shoulder + Forearm reaching forward toward steering rim (24 tris)
    appendDriverBox(out, -0.22f, 0.38f, 0.12f, 0.05f, 0.055f, 0.16f, tr * 0.9f, tg * 0.9f, tb * 0.9f);
    appendDriverBox(out, -0.17f, 0.36f, 0.31f, 0.045f, 0.045f, 0.11f, sr, sg, sb);
    // Right Shoulder + Forearm reaching forward toward steering rim (24 tris)
    appendDriverBox(out,  0.22f, 0.38f, 0.12f, 0.05f, 0.055f, 0.16f, tr * 0.9f, tg * 0.9f, tb * 0.9f);
    appendDriverBox(out,  0.17f, 0.36f, 0.31f, 0.045f, 0.045f, 0.11f, sr, sg, sb);

    return out; // 8 boxes * 12 tris = 96 tris total (well under 600 tri budget)
}

void GwtsAiDriverVisuals::evaluateVisibleDrivers(double camX, double camY, double camZ,
                                                  const std::vector<AiVehicleDriverInput>& vehicles,
                                                  std::vector<VisibleAiDriverInstance>& outVisible) {
    outVisible.clear();
    const double maxD2 = static_cast<double>(kCullDistanceM) * static_cast<double>(kCullDistanceM);

    for (const auto& v : vehicles) {
        if (v.isParkedEmpty) continue; // Parked empty vehicles remain visibly unoccupied
        const double dx = v.worldX - camX;
        const double dy = v.worldY - camY;
        const double dz = v.worldZ - camZ;
        const double d2 = dx * dx + dy * dy + dz * dz;
        if (d2 >= maxD2) continue; // Strictly culled >= 65.0 m

        float rOff = 0.0f, uOff = 0.0f, fOff = 0.0f;
        getDriverSeatLocalOffset(v.vehicleClass, v.isTrainEngine, rOff, uOff, fOff);

        const double s = std::sin(v.yawRad);
        const double c = std::cos(v.yawRad);
        // Vehicle local right = (c, 0, -s), local forward = (s, 0, c)
        VisibleAiDriverInstance inst;
        inst.vehicleId = v.vehicleId;
        inst.variantId = ((v.variantId % kNumVariants) + kNumVariants) % kNumVariants;
        inst.isTrainEngineer = v.isTrainEngine || (v.vehicleClass == FleetVehicleClass::RAIL_TRAIN);
        inst.worldX = v.worldX + c * rOff + s * fOff;
        inst.worldY = v.worldY + static_cast<double>(uOff);
        inst.worldZ = v.worldZ - s * rOff + c * fOff;
        inst.armSteerAngleRad = std::clamp(v.steerAngleRad, -0.65f, 0.65f);
        inst.facingYawRad = v.yawRad + static_cast<double>(inst.armSteerAngleRad) * 0.25;
        inst.distanceM = static_cast<float>(std::sqrt(d2));
        outVisible.push_back(inst);
    }
}

void GwtsAiDriverVisuals::buildInstanceModelMatrix(const VisibleAiDriverInstance& inst,
                                                    float offX, float offY, float offZ,
                                                    float out16[16]) {
    const float c = static_cast<float>(std::cos(inst.facingYawRad));
    const float s = static_cast<float>(std::sin(inst.facingYawRad));
    const float tx = static_cast<float>(inst.worldX - static_cast<double>(offX));
    const float ty = static_cast<float>(inst.worldY - static_cast<double>(offY));
    const float tz = static_cast<float>(inst.worldZ - static_cast<double>(offZ));

    // Column-major 4x4 matrix matching RenderSystem/GLES3 uniforms
    out16[0] = c;    out16[1] = 0.0f; out16[2] = -s;   out16[3] = 0.0f;
    out16[4] = 0.0f; out16[5] = 1.0f; out16[6] = 0.0f; out16[7] = 0.0f;
    out16[8] = s;    out16[9] = 0.0f; out16[10] = c;   out16[11] = 0.0f;
    out16[12] = tx;  out16[13] = ty;  out16[14] = tz;  out16[15] = 1.0f;
}

} // namespace gwts
