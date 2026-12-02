#include "gwts_interactive_props.hpp"
#include <algorithm>
#include <cmath>

namespace gwts {

void InteractivePropsSystem::populateWorldProps(const ContinentalTerrainWorld& world) {
    props.clear();
    props.reserve(64);

    RoadSample rs;
    // Toll plaza barriers along E50 motorway approaching Alpine Tunnel (x = 4450, z = 6200)
    for (int lane = -2; lane <= 2; ++lane) {
        InteractivePropItem item{};
        item.id = static_cast<int32_t>(props.size());
        item.type = PropType::TOLL_BARRIER;
        item.x = 4450.0;
        item.z = 6200.0 + lane * 4.2;
        item.y = world.roadNetwork.sampleRoadAt(item.x, item.z, rs, true) ? rs.roadDeckY
                                                                          : world.sampleTerrainHeight(item.x, item.z);
        item.rotationRad = 1.570796f;
        item.boomAngleDeg = 0.0f;
        item.isOpen = false;
        item.interactionRadiusM = 16.0f;
        props.push_back(item);
    }

    // Rail level crossing barriers generated directly from real Road-Rail intersections
    if (!world.railNetwork.levelCrossings.empty()) {
        for (const auto& lc : world.railNetwork.levelCrossings) {
            for (int side = -1; side <= 1; side += 2) {
                InteractivePropItem item{};
                item.id = static_cast<int32_t>(props.size());
                item.type = PropType::RAIL_CROSSING_BARRIER;
                item.x = lc.x + side * 8.0;
                item.z = lc.z;
                item.y = lc.y;
                item.rotationRad = (side > 0) ? 3.14159f : 0.0f;
                item.boomAngleDeg = 0.0f;
                item.isOpen = false;
                item.interactionRadiusM = 18.0f;
                props.push_back(item);
            }
        }
    }

    // Fuel dispensers at Petrol Station (-1120, -1350)
    for (int p = 0; p < 4; ++p) {
        InteractivePropItem item{};
        item.id = static_cast<int32_t>(props.size());
        item.type = PropType::FUEL_DISPENSER;
        item.x = -1120.0 + (p - 1.5) * 6.5;
        item.z = -1325.0;
        item.y = world.sampleTerrainHeight(item.x, item.z);
        item.rotationRad = 0.0f;
        item.boomAngleDeg = 0.0f;
        item.isOpen = false;
        item.interactionRadiusM = 6.0f;
        props.push_back(item);
    }

    // Industrial Logistics Weighbridge at (1360, 1185)
    InteractivePropItem wb{};
    wb.id = static_cast<int32_t>(props.size());
    wb.type = PropType::WEIGHBRIDGE;
    wb.x = 1360.0;
    wb.z = 1185.0;
    wb.y = world.sampleTerrainHeight(wb.x, wb.z);
    wb.rotationRad = 0.0f;
    wb.interactionRadiusM = 12.0f;
    props.push_back(wb);

    // Shipping container stacks on Seaport quay (-6120, 120) clear of loading ramp
    for (int s = 0; s < 6; ++s) {
        InteractivePropItem cont{};
        cont.id = static_cast<int32_t>(props.size());
        cont.type = PropType::SHIPPING_CONTAINER_40FT;
        cont.x = -6120.0 + (s % 3) * 16.0;
        cont.z = 120.0 + (s / 3) * 5.0;
        cont.y = HubSeaport::isInsideQuay(cont.x, cont.z) ? HubSeaport::kQuayY
                                                          : world.sampleTerrainHeight(cont.x, cont.z);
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
        const bool sameElevation = (std::abs(playerY - p.y) <= 8.0);

        // Auto-open barrier when vehicle approaches within interaction radius at matching deck height
        p.isOpen = sameElevation && (dist <= p.interactionRadiusM);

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
        if (std::abs(y - p.y) > 4.5) continue;

        const double cosR = std::cos(p.rotationRad);
        const double sinR = std::sin(p.rotationRad);
        const double dx = x - p.x;
        const double dz = z - p.z;
        const double localAlong = dx * cosR + dz * sinR;
        const double localSide  = -dx * sinR + dz * cosR;

        // Arm extends from 0..3.8m along barrier local +X (or symmetrical gate check around stanchion)
        if (localAlong >= -1.0 - radiusM && localAlong <= 3.8 + radiusM &&
            std::abs(localSide) < 0.85 + radiusM) {
            const double penSide = (0.85 + radiusM) - std::abs(localSide);
            const double signS = (localSide >= 0.0) ? 1.0 : -1.0;
            pushX = -sinR * signS * penSide;
            pushZ =  cosR * signS * penSide;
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
        const float cosR = std::cos(p.rotationRad);
        const float sinR = std::sin(p.rotationRad);

        if (p.type == PropType::TOLL_BARRIER || p.type == PropType::RAIL_CROSSING_BARRIER) {
            appendQuad(lx - 0.25f, by, lz - 0.25f, lx + 0.25f, by, lz - 0.25f,
                       lx + 0.25f, by + 1.1f, lz - 0.25f, lx - 0.25f, by + 1.1f, lz - 0.25f, 0.88f, 0.42f, 0.12f);
            appendQuad(lx + 0.25f, by, lz + 0.25f, lx - 0.25f, by, lz + 0.25f,
                       lx - 0.25f, by + 1.1f, lz + 0.25f, lx + 0.25f, by + 1.1f, lz + 0.25f, 0.88f, 0.42f, 0.12f);

            const float boomRad = p.boomAngleDeg * (3.14159f / 180.0f);
            const float armLen = 3.8f;
            const float armEndH = std::sin(boomRad) * armLen;
            const float armEndL = std::cos(boomRad) * armLen;
            const float ex = lx + armEndL * cosR;
            const float ez = lz + armEndL * sinR;

            appendQuad(lx, by + 0.95f, lz,
                       ex, by + 0.95f + armEndH, ez,
                       ex, by + 1.07f + armEndH, ez,
                       lx, by + 1.07f, lz, 0.92f, 0.18f, 0.16f);
        } else if (p.type == PropType::FUEL_DISPENSER) {
            appendQuad(lx - 0.4f, by, lz - 0.3f, lx + 0.4f, by, lz - 0.3f,
                       lx + 0.4f, by + 1.85f, lz - 0.3f, lx - 0.4f, by + 1.85f, lz - 0.3f, 0.92f, 0.92f, 0.94f);
            appendQuad(lx - 0.25f, by + 1.2f, lz - 0.32f, lx + 0.25f, by + 1.2f, lz - 0.32f,
                       lx + 0.25f, by + 1.6f, lz - 0.32f, lx - 0.25f, by + 1.6f, lz - 0.32f, 0.12f, 0.85f, 0.22f);
        } else if (p.type == PropType::WEIGHBRIDGE) {
            appendQuad(lx - 2.2f, by + 0.04f, lz - 8.0f, lx + 2.2f, by + 0.04f, lz - 8.0f,
                       lx + 2.2f, by + 0.04f, lz + 8.0f, lx - 2.2f, by + 0.04f, lz + 8.0f, 0.36f, 0.38f, 0.40f);
        } else if (p.type == PropType::SHIPPING_CONTAINER_40FT) {
            const float cw = 1.22f, cl = 6.1f, ch = 2.59f;
            appendQuad(lx - cl, by, lz - cw, lx + cl, by, lz - cw,
                       lx + cl, by, lz + cw, lx - cl, by, lz + cw, 0.22f, 0.42f, 0.65f);
            appendQuad(lx - cl, by, lz + cw, lx + cl, by, lz + cw,
                       lx + cl, by + ch, lz + cw, lx - cl, by + ch, lz + cw, 0.24f, 0.46f, 0.68f);
            appendQuad(lx + cl, by, lz - cw, lx - cl, by, lz - cw,
                       lx - cl, by + ch, lz - cw, lx + cl, by + ch, lz - cw, 0.20f, 0.40f, 0.62f);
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
