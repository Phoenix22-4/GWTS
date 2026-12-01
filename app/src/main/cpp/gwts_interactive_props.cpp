#include "gwts_interactive_props.hpp"
#include <algorithm>
#include <cmath>

namespace gwts {

void InteractivePropsSystem::populateWorldProps(const ContinentalTerrainWorld& world) {
    props.clear();
    props.reserve(64);

    // Toll plaza barriers along E50 motorway approaching Alpine Tunnel (x = 4450, z = 6200)
    for (int lane = -2; lane <= 2; ++lane) {
        InteractivePropItem item{};
        item.id = static_cast<int32_t>(props.size());
        item.type = PropType::TOLL_BARRIER;
        item.x = 4450.0;
        item.z = 6200.0 + lane * 4.2;
        item.y = world.sampleTerrainHeight(item.x, item.z);
        item.rotationRad = 1.570796f;
        item.boomAngleDeg = 0.0f;
        item.isOpen = false;
        item.interactionRadiusM = 14.0f;
        props.push_back(item);
    }

    // Rail level crossing barriers at (0, -1800)
    for (int side = -1; side <= 1; side += 2) {
        InteractivePropItem item{};
        item.id = static_cast<int32_t>(props.size());
        item.type = PropType::RAIL_CROSSING_BARRIER;
        item.x = 0.0 + side * 8.5;
        item.z = -1800.0;
        item.y = world.sampleTerrainHeight(item.x, item.z);
        item.rotationRad = (side > 0) ? 3.14159f : 0.0f;
        item.boomAngleDeg = 0.0f;
        item.isOpen = false;
        item.interactionRadiusM = 18.0f;
        props.push_back(item);
    }

    // Fuel dispensers at Petrol Station (-1120, -1350)
    for (int p = 0; p < 4; ++p) {
        InteractivePropItem item{};
        item.id = static_cast<int32_t>(props.size());
        item.type = PropType::FUEL_DISPENSER;
        item.x = -1120.0 + (p - 1.5) * 6.5;
        item.z = -1350.0;
        item.y = world.sampleTerrainHeight(item.x, item.z);
        item.rotationRad = 0.0f;
        item.boomAngleDeg = 0.0f;
        item.isOpen = false;
        item.interactionRadiusM = 6.0f;
        props.push_back(item);
    }

    // Industrial Logistics Weighbridge at (1350, 1180)
    InteractivePropItem wb{};
    wb.id = static_cast<int32_t>(props.size());
    wb.type = PropType::WEIGHBRIDGE;
    wb.x = 1350.0;
    wb.z = 1180.0;
    wb.y = world.sampleTerrainHeight(wb.x, wb.z);
    wb.rotationRad = 0.0f;
    wb.interactionRadiusM = 12.0f;
    props.push_back(wb);

    // Shipping container stacks at Seaport logistics yard (-5850, 100)
    for (int s = 0; s < 6; ++s) {
        InteractivePropItem cont{};
        cont.id = static_cast<int32_t>(props.size());
        cont.type = PropType::SHIPPING_CONTAINER_40FT;
        cont.x = -5850.0 + (s % 3) * 14.0;
        cont.z = 100.0 + (s / 3) * 4.5;
        cont.y = world.sampleTerrainHeight(cont.x, cont.z);
        cont.rotationRad = 0.0f;
        props.push_back(cont);
    }
}

void InteractivePropsSystem::update(float dtSec, double playerX, double playerY, double playerZ) {
    for (auto& p : props) {
        if (p.type != PropType::TOLL_BARRIER && p.type != PropType::RAIL_CROSSING_BARRIER) continue;

        const double dx = playerX - p.x;
        const double dz = playerZ - p.z;
        const double dist = std::sqrt(dx * dx + dz * dz);

        // Auto-open barrier when vehicle approaches within interaction radius
        p.isOpen = (dist <= p.interactionRadiusM);

        const float targetAngle = p.isOpen ? 88.0f : 0.0f;
        const float speedDegPerSec = 45.0f;
        if (p.boomAngleDeg < targetAngle) {
            p.boomAngleDeg = std::min(targetAngle, p.boomAngleDeg + speedDegPerSec * dtSec);
        } else if (p.boomAngleDeg > targetAngle) {
            p.boomAngleDeg = std::max(targetAngle, p.boomAngleDeg - speedDegPerSec * dtSec);
        }
    }
}

bool InteractivePropsSystem::checkBarrierCollision(double x, double y, double z, double radiusM, double& pushX, double& pushZ) const {
    pushX = 0.0; pushZ = 0.0;
    for (const auto& p : props) {
        if (p.type != PropType::TOLL_BARRIER && p.type != PropType::RAIL_CROSSING_BARRIER) continue;
        if (p.boomAngleDeg > 45.0f) continue; // Barrier is raised enough for vehicle clearance

        // Barrier arm is down across lane (horizontal bar at Y = p.y + 0.95m, length = 3.8m)
        const double dx = x - p.x;
        const double dz = z - p.z;
        if (std::abs(dx) < 1.2 + radiusM && std::abs(dz) < 2.0 + radiusM) {
            pushX = (dx > 0) ? (1.2 + radiusM - dx) : -(1.2 + radiusM + dx);
            return true;
        }
    }
    return false;
}

bool InteractivePropsSystem::buildCellPropsMesh(double cellOriginX, double cellOriginZ, double cellSizeM, RichMeshData& outMesh) const {
    std::vector<float> verts;
    std::vector<int32_t> inds;
    verts.reserve(2048);
    inds.reserve(2048);

    auto appendQuad = [&](float x0, float y0, float z0, float x1, float y1, float z1,
                          float x2, float y2, float z2, float x3, float y3, float z3,
                          float r, float g, float b) {
        const int32_t base = static_cast<int32_t>(verts.size() / 10);
        const float qv[4][10] = {
            {x0, y0, z0, 0.0f, 1.0f, 0.0f, r, g, b, 0.0f},
            {x1, y1, z1, 0.0f, 1.0f, 0.0f, r, g, b, 1.0f},
            {x2, y2, z2, 0.0f, 1.0f, 0.0f, r, g, b, 2.0f},
            {x3, y3, z3, 0.0f, 1.0f, 0.0f, r, g, b, 1.0f}
        };
        for (int i = 0; i < 4; ++i) verts.insert(verts.end(), qv[i], qv[i] + 10);
        inds.push_back(base + 0); inds.push_back(base + 1); inds.push_back(base + 2);
        inds.push_back(base + 0); inds.push_back(base + 2); inds.push_back(base + 3);
    };

    for (const auto& p : props) {
        if (p.x < cellOriginX - 10.0 || p.x > cellOriginX + cellSizeM + 10.0) continue;
        if (p.z < cellOriginZ - 10.0 || p.z > cellOriginZ + cellSizeM + 10.0) continue;

        const float lx = static_cast<float>(p.x - cellOriginX);
        const float lz = static_cast<float>(p.z - cellOriginZ);
        const float by = static_cast<float>(p.y);

        if (p.type == PropType::TOLL_BARRIER || p.type == PropType::RAIL_CROSSING_BARRIER) {
            // Housing stanchion cabinet (Orange/White steel cabinet 0.5m x 0.5m x 1.1m)
            appendQuad(lx - 0.25f, by, lz - 0.25f, lx + 0.25f, by, lz - 0.25f,
                       lx + 0.25f, by + 1.1f, lz - 0.25f, lx - 0.25f, by + 1.1f, lz - 0.25f, 0.88f, 0.42f, 0.12f);

            // Rotating boom arm (Red & White striped wooden/aluminum bar 3.8m length)
            const float boomRad = p.boomAngleDeg * (3.14159f / 180.0f);
            const float armLen = 3.8f;
            const float armEndH = std::sin(boomRad) * armLen;
            const float armEndL = std::cos(boomRad) * armLen;

            appendQuad(lx, by + 0.95f, lz,
                       lx + armEndL, by + 0.95f + armEndH, lz,
                       lx + armEndL, by + 1.05f + armEndH, lz,
                       lx, by + 1.05f, lz, 0.95f, 0.95f, 0.95f);
        } else if (p.type == PropType::FUEL_DISPENSER) {
            // Fuel pump dispenser island (White & Blue modern pump with nozzle holster)
            appendQuad(lx - 0.4f, by, lz - 0.3f, lx + 0.4f, by, lz - 0.3f,
                       lx + 0.4f, by + 1.85f, lz - 0.3f, lx - 0.4f, by + 1.85f, lz - 0.3f, 0.92f, 0.92f, 0.94f);
            // LED price display
            appendQuad(lx - 0.25f, by + 1.2f, lz - 0.32f, lx + 0.25f, by + 1.2f, lz - 0.32f,
                       lx + 0.25f, by + 1.6f, lz - 0.32f, lx - 0.25f, by + 1.6f, lz - 0.32f, 0.12f, 0.85f, 0.22f);
        } else if (p.type == PropType::SHIPPING_CONTAINER_40FT) {
            // 40ft ISO shipping container (12.2m x 2.44m x 2.59m)
            const float cw = 1.22f, cl = 6.1f, ch = 2.59f;
            appendQuad(lx - cl, by, lz - cw, lx + cl, by, lz - cw,
                       lx + cl, by, lz + cw, lx - cl, by, lz + cw, 0.22f, 0.42f, 0.65f); // Blue corrugated steel
            appendQuad(lx - cl, by, lz + cw, lx + cl, by, lz + cw,
                       lx + cl, by + ch, lz + cw, lx - cl, by + ch, lz + cw, 0.24f, 0.46f, 0.68f);
            appendQuad(lx - cl, by + ch, lz + cw, lx + cl, by + ch, lz + cw,
                       lx + cl, by + ch, lz - cw, lx - cl, by + ch, lz - cw, 0.20f, 0.38f, 0.58f);
        }
    }

    if (inds.empty()) return false;
    outMesh.vertexCount = static_cast<int32_t>(verts.size() / 10);
    outMesh.indexCount = static_cast<int32_t>(inds.size());
    outMesh.vertices10 = std::move(verts);
    outMesh.indices = std::move(inds);
    return true;
}

} // namespace gwts
