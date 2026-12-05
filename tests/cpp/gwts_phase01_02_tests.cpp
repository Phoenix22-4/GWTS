#include "gwts_math.hpp"
#include "gwts_slate_hud.hpp"
#include "gwts_spatial.hpp"
#include "gwts_virtual_geo.hpp"
#include "gwts_world.hpp"

#include <cassert>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <limits>
#include <vector>

using namespace gwts;

namespace {

bool rectsOverlap(const HudRect& a, const HudRect& b) {
    return (a.x < b.x + b.w - 0.5f) && (a.x + a.w > b.x + 0.5f) &&
           (a.y < b.y + b.h - 0.5f) && (a.y + a.h > b.y + 0.5f);
}

void testCoreMathAndLoop() {
    EngineLoop loop;
    loop.configure(60, 4);
    int64_t t0 = 1'000'000'000LL;
    loop.resume(t0);
    int steps = 0;
    loop.tickWallClock(t0 + 50'000'000LL, [&](double dt) {
        assert(std::abs(dt - (1.0 / 60.0)) < 1e-6);
        steps++;
    });
    assert(steps == 3);

    FloatingOrigin fo;
    fo.updateCamera(5200.0, 420.0, 6200.0);
    assert(fo.originTileX == 20 && fo.originTileZ == 24);
    float rel[3] = {0.0f, 0.0f, 0.0f};
    fo.toRenderSpace(Vec3d{5210.0, 425.0, 6190.0}, rel);
    assert(std::abs(rel[0] - 10.0f) < 1e-3f && std::abs(rel[1] - 5.0f) < 1e-3f && std::abs(rel[2] + 10.0f) < 1e-3f);

    SpatialGrid grid(1024);
    grid.addCollider(10.0, 0.0, 10.0, 20.0, 15.0, 20.0, CollisionLayer::BUILDING, 42);
    RaycastHit hit;
    const bool didHit = grid.raycast(0.0, 5.0, 15.0, 1.0, 0.0, 0.0, 100.0, CollisionLayer::ALL, hit);
    assert(didHit && hit.materialId == 42 && std::abs(hit.distance - 10.0) < 1e-3);

    // Verify DualCameraMatrices + VirtualGeoEvaluator Gribb-Hartmann frustum + backface cone culling
    DualCameraMatrices dcam;
    dcam.update(60.0f, 16.0f / 9.0f, 0.0f, 0.0f, -1.0f);
    VirtualGeoEvaluator vgeo;
    vgeo.resetFrameCounts();
    vgeo.extractFrustumPlanes(dcam.viewProjNear, dcam.viewProjFar);
    std::vector<MeshletCluster> clusters(100);
    for (int i = 0; i < 100; ++i) {
        clusters[i].boundRadiusM = 4.0f;
        clusters[i].isDoubleSidedOrFoliage = false;
        clusters[i].coneAxisX = 0.0f; clusters[i].coneAxisY = 0.0f; clusters[i].coneAxisZ = -1.0f;
        clusters[i].coneCutoff = 0.5f;
        // Half inside camera view in front (-Z), half behind camera (+Z)
        const double z = (i < 50) ? (-40.0 - i * 1.0) : (80.0 + i * 2.0);
        clusters[i].transform.position.set(0.0, 0.0, z);
        vgeo.evaluateCluster(clusters[i], 0.0, 0.0, 0.0, dcam.projNear[5], 1.0f);
    }
    assert(vgeo.frustumCulledCount >= 40);
    assert(vgeo.coneCulledCount > 0 || (vgeo.lod0Count + vgeo.lod1Count) > 0);

    // Verify WorldPartitionManager budgets & teleport barrier
    WorldPartitionManager wp(9, 40);
    wp.teleportAndBarrier(0.0, 0.0, 1);
    assert(wp.isImmediateNeighborhoodReady());
    wp.updateStreaming(5000.0, 6200.0, 2, 9);
    assert(wp.activeFullCount <= 9 && wp.activeHlodCount <= 40);

    std::printf("[PASS] Core Math, Fixed EngineLoop, FloatingOrigin, SpatialGrid, VirtualGeo v2, WorldPartition\n");
}

void testDemTunnelsRoadsAndBridges() {
    const auto tBoot0 = std::chrono::steady_clock::now();
    ContinentalTerrainWorld world(false);
    const bool loaded = world.loadDemFromFile("app/src/main/assets/europe_dem_20km.gwtdem");
    assert(loaded && world.hasLoadedDem());
    assert(world.europeDem.width() == 513 && world.europeDem.height() == 513);

    RichMeshData farMesh;
    world.buildFarContinentalTerrainMesh(farMesh);
    TerrainCellPackage centerPkg;
    world.buildQuantizedTerrainCellMesh(0.0, 0.0, 500.0, 10.0, centerPkg);
    assert(!farMesh.empty() && !centerPkg.mesh.empty());
    const double bootMs = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - tBoot0).count();
    std::printf("[PASS] Single-pass DEM + Networks + Far Mesh + Center Cell init in %.2f ms\n", bootMs);
    assert(bootMs < 500.0);

    // 1. Verify Alpine range peak reaches ~2800m and ocean abyss reaches ~-250m + submerged SEABED collision
    const double alpsPeak = world.sampleTerrainHeight(7400.0, 7400.0);
    const double abyssY = world.sampleTerrainHeight(-9500.0, 0.0);
    assert(alpsPeak > 1800.0 && alpsPeak <= 2850.0);
    assert(abyssY < -180.0 && abyssY >= -255.0);

    GroundHit waterHit, seabedHit;
    world.sampleGroundSurface(-9500.0, 0.0, 2.0, GroundLayerMask::ALL_WITH_WATER, waterHit);
    assert(waterHit.hit && waterHit.surfaceType == SurfaceType::WATER && std::abs(waterHit.hitY) < 0.05);
    world.sampleGroundSurface(-9500.0, 0.0, -245.0, GroundLayerMask::ALL_WITH_WATER, seabedHit);
    assert(seabedHit.hit && seabedHit.surfaceType == SurfaceType::SEABED && seabedHit.hitY < -180.0);

    // Verify Airport runway (<1mm flatness across 2.2 km) and Seaport (+2.40m quay + >=14m harbor depth)
    for (int x = -3450; x <= -1350; x += 350) {
        assert(std::abs(world.sampleTerrainHeight(static_cast<double>(x), HubAirport::kRunwayCenterZ) - HubAirport::kElevationY) < 0.001);
    }
    assert(std::abs(world.sampleTerrainHeight(-6050.0, 0.0) - HubSeaport::kQuayY) < 0.001);
    assert(world.sampleTerrainHeight(-6600.0, -50.0) <= -14.0);

    // Verify Hydrology strictly descending water nodes within each connected basin and riverbed < waterY
    for (size_t i = 0; i + 1 < world.hydrology.nodes.size(); ++i) {
        if (world.hydrology.nodes[i + 1].disconnectFromPrev) continue;
        assert(world.hydrology.nodes[i].waterY >= world.hydrology.nodes[i + 1].waterY);
    }

    // 2. Verify NO crater at Alpine Tunnel portals & mountain massif intact overhead
    const double portalWestGround = world.sampleTerrainHeight(4520.0, 6200.0);
    const double portalEastGround = world.sampleTerrainHeight(5880.0, 6200.0);
    const double massifOverTunnel = world.sampleTerrainHeight(5200.0, 6200.0);
    assert(portalWestGround > 400.0 && portalWestGround < 445.0);
    assert(portalEastGround > 450.0 && portalEastGround < 495.0);
    assert(massifOverTunnel > 780.0); // mountain rises high above the 420-468m bore!
    assert(world.tunnelBridgeManager.shouldCutTerrainAt(4600.0, 6200.0));
    assert(!world.tunnelBridgeManager.shouldCutTerrainAt(5200.0, 6200.0));

    // Verify ground sampling inside Alpine Tunnel locks onto sloped 420->468m road deck (444m at midpoint)
    GroundHit ghit;
    world.sampleGroundSurface(5200.0, 6200.0, 446.0, GroundLayerMask::ALL_WITH_WATER, ghit);
    assert(ghit.hit && ghit.inTunnel && std::abs(ghit.hitY - 444.0) < 1.0);
    assert(ghit.surfaceType == SurfaceType::CONCRETE);

    // Verify Metro Central spawn ground (0, 140) is finite ~14m and NOT misclassified as tunnel!
    GroundHit spawnHit;
    assert(world.sampleGroundSurface(0.0, 140.0, ContinentalTerrainWorld::kNoRefY, GroundLayerMask::ALL_WITH_WATER, spawnHit));
    assert(spawnHit.hit && std::isfinite(spawnHit.hitY) && !spawnHit.inTunnel && !spawnHit.onBridge);
    assert(spawnHit.hitY > 10.0 && spawnHit.hitY < 25.0);

    // Verify bridge vs river under-bridge refY disambiguation at metro_river_viaduct (0, 2120)
    GroundHit onDeckHit, underBridgeHit;
    world.sampleGroundSurface(0.0, 2120.0, 50.0, GroundLayerMask::ALL_WITH_WATER, onDeckHit);
    assert(onDeckHit.hit && onDeckHit.onBridge && std::abs(onDeckHit.hitY - 48.0) < 0.1);
    world.sampleGroundSurface(0.0, 2120.0, 28.0, GroundLayerMask::ALL_WITH_WATER, underBridgeHit);
    assert(underBridgeHit.hit && !underBridgeHit.onBridge && underBridgeHit.surfaceType == SurfaceType::WATER);

    // 3. Verify road smoothness & grade limits (no vertical cliffs!)
    assert(world.roadNetwork.segments.size() > 200);
    assert(world.roadNetwork.maxGradePercent <= 8.6);
    assert(world.railNetwork.segments.size() > 100);
    assert(world.railNetwork.maxGradePercent <= 2.55);

    // Check every bridge & tunnel endpoint connects smoothly with road at same XY
    for (const auto& bridge : world.tunnelBridgeManager.bridges) {
        RoadSample rs0, rs1;
        assert(world.roadNetwork.sampleRoadAt(bridge.startX, bridge.startZ, rs0));
        assert(world.roadNetwork.sampleRoadAt(bridge.endX, bridge.endZ, rs1));
        assert(std::abs(rs0.roadDeckY - bridge.startY) < 0.25);
        assert(std::abs(rs1.roadDeckY - bridge.endY) < 0.25);
    }

    // 4. Verify zero dropped segments across 500m cell boundaries (East-West Highway crosses (-500,0)->(0,0))
    RichMeshData cellRoadA, cellRoadB;
    const bool hasA = world.roadNetwork.buildCellRoadMesh(-500.0, 0.0, 500.0, cellRoadA);
    const bool hasB = world.roadNetwork.buildCellRoadMesh(0.0, 0.0, 500.0, cellRoadB);
    assert(hasA && hasB && (cellRoadA.indexCount / 3) > 0 && (cellRoadB.indexCount / 3) > 0);

    // Also count total road & rail triangles across all 80x80 Pan-European cells (-20km..+20km) to verify global network coverage
    int roadTriTotal = 0;
    int railTriTotal = 0;
    for (int cz = 0; cz < 80; ++cz) {
        for (int cx = 0; cx < 80; ++cx) {
            const double ox = -20000.0 + cx * 500.0;
            const double oz = -20000.0 + cz * 500.0;
            RichMeshData cm, rm;
            if (world.roadNetwork.buildCellRoadMesh(ox, oz, 500.0, cm)) {
                roadTriTotal += (cm.indexCount / 3);
            }
            if (world.railNetwork.buildCellRailMesh(ox, oz, 500.0, world, rm)) {
                railTriTotal += (rm.indexCount / 3);
            }
        }
    }
    assert(roadTriTotal >= static_cast<int>(world.roadNetwork.segments.size()) * 2);
    assert(railTriTotal >= static_cast<int>(world.railNetwork.segments.size()) * 4);

    // Verify tunnel & bridge portal mesh builds at (4500, 6000) cell with valid unit normals
    RichMeshData tunnelCellMesh;
    const bool hasTunnelStruct = world.tunnelBridgeManager.buildStructuralMeshes(4500.0, 6000.0, 500.0, world, tunnelCellMesh);
    assert(hasTunnelStruct && (tunnelCellMesh.indexCount / 3) >= 40);
    for (int v = 0; v < tunnelCellMesh.vertexCount; ++v) {
        const float nx = tunnelCellMesh.vertices10[v * 10 + 3];
        const float ny = tunnelCellMesh.vertices10[v * 10 + 4];
        const float nz = tunnelCellMesh.vertices10[v * 10 + 5];
        const float nLen = std::sqrt(nx * nx + ny * ny + nz * nz);
        assert(std::isfinite(nLen) && nLen > 0.98f && nLen < 1.02f);
    }

    // 5. Verify grounded props stay off roads, rail, water, runway, and quay ramp lane
    std::vector<MeshletCluster> props;
    world.populateGroundedWorldProps(props);
    assert(props.size() >= 400);
    for (const auto& p : props) {
        const double px = p.transform.position.x;
        const double pz = p.transform.position.z;
        RoadSample rs;
        RailSample rails;
        assert(!world.roadNetwork.sampleRoadAt(px, pz, rs) || !rs.onRoadSurface);
        assert(!world.railNetwork.sampleRailAt(px, pz, rails) || !rails.onRailCorridor);
        assert(!HubAirport::isInsideRunwayPad(px, pz));
        if (HubSeaport::isInsideQuay(px, pz)) {
            assert(p.meshKind == PropMeshKind::BOX);
            assert(pz < -85.0 || pz > 65.0);
        }
    }

    // 6. Verify real-world city planning, grade-separation & junction alignment (zero climbing overlap!)
    assert(!world.roadNetwork.junctions.empty());
    RoadSample surfAtOrigin;
    assert(world.roadNetwork.sampleRoadAt(0.0, 0.0, surfAtOrigin, true));
    assert(surfAtOrigin.onRoadSurface && !surfAtOrigin.isBridge);
    RoadSample overpassAtOrigin;
    assert(world.roadNetwork.sampleRoadAt(0.0, 0.0, overpassAtOrigin, false));
    assert(overpassAtOrigin.isBridge && overpassAtOrigin.roadDeckY - surfAtOrigin.roadDeckY > 6.5);

    for (const auto& junc : world.roadNetwork.junctions) {
        assert(junc.approachAnglesRad.size() >= 3);
        const double ang = junc.approachAnglesRad[0];
        const double px = junc.x + std::cos(ang) * (junc.radiusM * 0.72);
        const double pz = junc.z + std::sin(ang) * (junc.radiusM * 0.72);
        RoadSample jr;
        if (world.roadNetwork.sampleRoadAt(px, pz, jr, true)) {
            assert(std::abs(jr.roadDeckY - junc.y) < (junc.isRoundabout ? 1.2 : 0.6));
        }
    }

    // 7. Verify authoritative RoadIntersectionSolver invariants:
    // zero surface overlaps, enforced minimum spacing, resolved T-junctions & highway off-ramp gores!
    const auto& rss = world.roadNetwork.solverStats;
    std::printf("[INFO] RoadIntersectionSolver: %d junctions (%d T-junc, %d 4-way, %d rbt, %d ramp gores), trimmed=%d, removedDup=%d, minSpacing=%.1fm, spacingViol=%d, overlaps=%d\n",
                rss.junctionCount, rss.tJunctionCount, rss.fourWayCount, rss.roundaboutCount,
                rss.rampGoreCount, rss.trimmedSegmentsCount, rss.removedOverlapSegmentsCount,
                rss.enforcedMinSpacingM, rss.spacingViolationCount, rss.remainingSurfaceOverlapCount);
    std::fflush(stdout);
    assert(rss.junctionCount >= 60);
    assert(rss.tJunctionCount >= 4);
    assert(rss.rampGoreCount >= 4);
    assert(rss.trimmedSegmentsCount > 50);
    assert(rss.spacingViolationCount == 0);
    assert(rss.enforcedMinSpacingM >= 95.0);
    assert(rss.remainingSurfaceOverlapCount == 0);

    std::printf("[PASS] European DEM (513x513), Tunnel Massif & Portals, Catmull-Rom Roads (maxGrade=%.2f%%), Bridges, Rail, Junctions (%zu), Grounded Props (%zu)\n",
                world.roadNetwork.maxGradePercent, world.roadNetwork.junctions.size(), props.size());
}

void testSlateHudLayouts() {
    struct Case { float w, h, d, l, t, r, b; };
    const Case cases[3] = {
        {2400.0f, 1080.0f, 2.75f, 48.0f, 24.0f, 12.0f, 24.0f}, // Landscape phone w/ cutout
        {1080.0f, 2400.0f, 2.75f, 0.0f,  96.0f, 0.0f,  64.0f}, // Portrait phone w/ status+nav bars
        {1280.0f, 720.0f,  1.50f, 0.0f,  0.0f,  0.0f,  0.0f}   // 720p tablet/emulator
    };

    for (const auto& c : cases) {
        const SlateHudLayout l = SlateHudLayout::compute(c.w, c.h, c.d, c.l, c.t, c.r, c.b,
                                                         SteeringInputMode::BUTTONS, false);
        const float minTouchPx = 47.5f * l.scale;
        const HudRect* btns[] = {
            &l.pauseBtn, &l.fpsBtn, &l.camBtn, &l.settingsBtn, &l.envBtn, &l.statsBtn, &l.mapBtn, &l.hubExitBtn,
            &l.steerLeftBtn, &l.steerRightBtn, &l.accelPedalBtn, &l.brakePedalBtn, &l.gearBtn, &l.zoomBtn
        };
        for (const HudRect* b : btns) {
            assert(b->w >= minTouchPx && b->h >= minTouchPx);
            assert(b->x >= l.safeLeft - 0.1f && b->x + b->w <= l.vpW - l.safeRight + 0.1f);
            assert(b->y >= l.safeTop - 0.1f && b->y + b->h <= l.vpH - l.safeBottom + 0.1f);
        }

        // Top bar non-overlap
        assert(!rectsOverlap(l.topLeftBadge, l.compassTape));
        assert(!rectsOverlap(l.compassTape, l.pauseBtn));
        assert(!rectsOverlap(l.pauseBtn, l.fpsBtn));
        assert(!rectsOverlap(l.fpsBtn, l.camBtn));
        assert(!rectsOverlap(l.camBtn, l.settingsBtn));
        assert(!rectsOverlap(l.settingsBtn, l.envBtn));
        assert(!rectsOverlap(l.envBtn, l.statsBtn));
        assert(!rectsOverlap(l.statsBtn, l.mapBtn));
        assert(!rectsOverlap(l.mapBtn, l.hubExitBtn));

        // Bottom button & pedal non-overlap + clearance
        assert(!rectsOverlap(l.steerLeftBtn, l.steerRightBtn));
        assert(!rectsOverlap(l.brakePedalBtn, l.accelPedalBtn));
        assert(!rectsOverlap(l.gearBtn, l.brakePedalBtn));
        assert(!rectsOverlap(l.accelPedalBtn, l.zoomBtn));
        assert(l.gearBtn.x > l.steerRightBtn.x + l.steerRightBtn.w);

        // Large ergonomic thumbstick (>= 140dp diameter) & enlarged driving controls (>= 50dp wide)
        assert(l.stickOuterRadius * 2.0f >= 140.0f * l.scale);
        assert(l.accelPedalBtn.w >= 56.0f * l.scale && l.brakePedalBtn.w >= 56.0f * l.scale);
        assert(l.steerLeftBtn.w >= 54.0f * l.scale && l.steerRightBtn.w >= 54.0f * l.scale && l.zoomBtn.w >= 49.5f * l.scale);
    }
    std::printf("[PASS] Native Slate HUD Responsive Layouts & 48dp+ Touch Targets\n");
}

} // namespace

int main() {
    testCoreMathAndLoop();
    testDemTunnelsRoadsAndBridges();
    testSlateHudLayouts();
    std::printf("ALL PHASE 01 & 02 C++20 VERIFICATION TESTS PASSED.\n");
    return 0;
}
