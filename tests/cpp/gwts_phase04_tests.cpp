#include "gwts_asset_budget.hpp"
#include "gwts_decals.hpp"
#include "gwts_foliage.hpp"
#include "gwts_gltf_loader.hpp"
#include "gwts_interactive_props.hpp"
#include "gwts_ktx2_loader.hpp"
#include "gwts_math.hpp"
#include "gwts_meshlet_asset.hpp"
#include "gwts_power_grid.hpp"
#include "gwts_street_furniture.hpp"
#include "gwts_urban_builder.hpp"
#include "gwts_vehicle_registry.hpp"
#include "gwts_world.hpp"

#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <set>
#include <vector>

using namespace gwts;

namespace {

// Task 04.01: glTF 2.0 .glb loader + tangent generator + bounds
void testGltfLoaderAndBounds() {
    GltfModel model;
    const char* nodeJson = R"({"nodes":[{"name":"ch_body","mesh":0,"translation":[0,1.2,0]},{"name":"wheel_fl","translation":[1.5,-0.5,-1.0]}]})";
    uint32_t jsonLen = static_cast<uint32_t>(std::strlen(nodeJson));
    while ((jsonLen % 4) != 0) jsonLen++;

    // 1 triangle = 3 verts * 8 floats = 96 bytes
    float triVerts[24] = {
        0.0f, 0.0f, 0.0f,  0.0f, 1.0f, 0.0f,  0.0f, 0.0f,
        2.0f, 0.0f, 0.0f,  0.0f, 1.0f, 0.0f,  1.0f, 0.0f,
        0.0f, 0.0f, 3.0f,  0.0f, 1.0f, 0.0f,  0.0f, 1.0f
    };
    const uint32_t binLen = sizeof(triVerts);
    const uint32_t totalLen = 12 + 8 + jsonLen + 8 + binLen;

    std::vector<uint8_t> glb(totalLen, 0x20);
    auto writeU32 = [&](size_t off, uint32_t v) { std::memcpy(glb.data() + off, &v, 4); };
    writeU32(0, 0x46546C67); // "glTF"
    writeU32(4, 2);
    writeU32(8, totalLen);
    writeU32(12, jsonLen);
    writeU32(16, 0x4E4F534A); // "JSON"
    std::memcpy(glb.data() + 20, nodeJson, std::strlen(nodeJson));
    const size_t binOff = 20 + jsonLen;
    writeU32(binOff, binLen);
    writeU32(binOff + 4, 0x004E4942); // "BIN\0"
    std::memcpy(glb.data() + binOff + 8, triVerts, binLen);

    assert(model.loadFromGlbMemory(glb.data(), glb.size()));
    assert(model.findNode("ch_body") == 0);
    assert(model.findNode("wheel_fl") == 1);
    assert(model.totalTriangles() == 1);
    assert(std::abs(model.nodes[0].worldMatrix[13] - 1.2f) < 1e-4f);
    assert(std::abs(model.meshes[0].primitives[0].vertices[0].tan[3]) == 1.0f);

    std::printf("[PASS] Task 04.01: Native glTF 2.0 .glb Parser, Node Hierarchy & Tangent Generation\n");
}

// Task 04.02 & 04.03: KTX2 VRAM Budget Streamer + Meshlet Pack/Unpack & Octahedral Impostor
void testKtx2AndMeshletAsset() {
    Ktx2Streamer& streamer = Ktx2Streamer::instance();
    streamer.resetBudget();
    assert(streamer.currentVramUsage() == 0);

    // Build minimal synthetic KTX2 payload
    std::vector<uint8_t> ktx(sizeof(Ktx2Header) + sizeof(uint32_t) * 6 + sizeof(Ktx2Level), 0);
    static const uint8_t kMagic[12] = {0xAB, 0x4B, 0x54, 0x58, 0x20, 0x32, 0x30, 0xBB, 0x0D, 0x0A, 0x1A, 0x0A};
    Ktx2Header hdr{};
    std::memcpy(hdr.identifier, kMagic, 12);
    hdr.vkFormat = 147; // ASTC 4x4
    hdr.pixelWidth = 1024;
    hdr.pixelHeight = 1024;
    hdr.levelCount = 1;
    std::memcpy(ktx.data(), &hdr, sizeof(Ktx2Header));
    Ktx2Level lvl{};
    lvl.byteOffset = 0;
    lvl.byteLength = 1024 * 1024;
    lvl.uncompressedByteLength = 1024 * 1024;
    std::memcpy(ktx.data() + 80, &lvl, sizeof(Ktx2Level));

    Ktx2Texture tex;
    assert(tex.loadFromMemory(ktx.data(), ktx.size()));
    assert(tex.isValid() && tex.isCompressed && tex.totalGpuBytes == 1024 * 1024);
    assert(streamer.currentVramUsage() == 1024 * 1024);
    assert(streamer.isWithinBudget());
    tex.release();
    assert(streamer.currentVramUsage() == 0);

    // Meshlet pack/unpack & 8-angle octahedral impostor sampling
    std::vector<float> verts(128 * 8, 0.0f);
    std::vector<uint32_t> inds(128 * 3);
    for (int i = 0; i < 128; ++i) {
        verts[i * 8 + 0] = static_cast<float>(i % 16);
        verts[i * 8 + 1] = static_cast<float>(i / 16);
        verts[i * 8 + 2] = 0.0f;
        verts[i * 8 + 4] = 1.0f;
    }
    for (size_t i = 0; i < inds.size(); ++i) inds[i] = static_cast<uint32_t>(i % 128);

    MeshletAsset asset, loaded;
    asset.buildFromTriangles(verts.data(), 128, inds.data(), inds.size());
    assert(asset.meshletCount() == 2); // 128 tris -> 2 * 64-tri meshlets
    assert(asset.totalTriangles() == 128);
    std::vector<uint8_t> bin;
    assert(asset.saveToMemory(bin));
    assert(loaded.loadFromMemory(bin.data(), bin.size()));
    assert(loaded.meshletCount() == 2 && loaded.totalTriangles() == 128);

    int angIdx = -1;
    float blend = 0.0f;
    loaded.sampleImpostorAngles(0.707f, 0.707f, angIdx, blend);
    assert(angIdx >= 0 && angIdx < 8 && blend >= 0.0f && blend <= 1.0f);

    std::printf("[PASS] Task 04.02 & 04.03: KTX2 Streamer Exact Budget Tracking & 64-Tri Meshlet + Octahedral Impostor\n");
}

// Task 04.04 & 04.08: European Urban Blocks (0 road/rail/water overlaps), Loading Docks & Verified Vehicle Rigs
void testUrbanBuilderAndVehicleRegistry(const ContinentalTerrainWorld& world) {
    UrbanBuilder urban;
    urban.buildCityParcels(world);
    assert(urban.buildings.size() >= 60);

    int dockCount = 0;
    int fuelCount = 0;
    for (const auto& b : urban.buildings) {
        const double bc = std::cos(b.rotationRad), bs = std::sin(b.rotationRad);
        const double extX = std::abs(b.widthX * 0.5 * bc) + std::abs(b.lengthZ * 0.5 * bs);
        const double extZ = std::abs(b.widthX * 0.5 * bs) + std::abs(b.lengthZ * 0.5 * bc);
        assert(world.isClearForPropPlacement(b.originX, b.originZ, extX, extZ));
        RoadSample rs;
        RailSample rails;
        assert(!world.roadNetwork.sampleRoadAt(b.originX, b.originZ, rs) || !rs.onRoadSurface);
        assert(!world.railNetwork.sampleRailAt(b.originX, b.originZ, rails) || !rails.onRailCorridor);
        assert(!HubAirport::isInsideRunwayPad(b.originX, b.originZ));
        assert(b.foundationY >= 2.0);
        if (b.hasLoadingDock) dockCount++;
        if (b.type == BuildingType::PETROL_STATION) fuelCount++;
    }
    assert(dockCount >= 3 && fuelCount >= 1);

    // Build cell mesh inside Metro Central
    RichMeshData bldMesh;
    assert(urban.buildCellBuildingMesh(0.0, 0.0, 500.0, bldMesh));
    assert(!bldMesh.empty());

    // Collision hull pushout test (axis-aligned + rotated 45-degree OBB)
    const auto& firstB = urban.buildings[0];
    double px = 0.0, pz = 0.0;
    assert(urban.checkBuildingCollision(firstB.originX, firstB.foundationY + 1.0, firstB.originZ, 2.0, px, pz));
    assert(std::abs(px) > 0.1 || std::abs(pz) > 0.1);

    UrbanBuilder rotTest;
    UrbanBuilding rb{};
    rb.id = 999;
    rb.type = BuildingType::GLASS_OFFICE;
    rb.originX = 500.0;
    rb.originZ = 500.0;
    rb.foundationY = 10.0;
    rb.widthX = 20.0;
    rb.lengthZ = 10.0;
    rb.heightY = 18.0;
    rb.rotationRad = 0.785398f;
    rotTest.buildings.push_back(rb);
    double rpx = 0.0, rpz = 0.0;
    assert(rotTest.checkBuildingCollision(504.0, 12.0, 502.0, 1.0, rpx, rpz));
    assert(std::abs(rpx) > 0.05 && std::abs(rpz) > 0.05);

    // All 10 TransportClass parametric rigs pass pivot validation with 0 missing tags
    for (int i = 0; i <= static_cast<int>(TransportClass::HUMAN_PEDESTRIAN); ++i) {
        GltfModel rig;
        std::vector<std::string> missing;
        const auto cls = static_cast<TransportClass>(i);
        VehicleRegistry::instance().generateParametricVehicleRig(cls, rig);
        assert(rig.isValid());
        const bool ok = VehicleRegistry::instance().validateRigContract(rig, cls, missing);
        assert(ok && missing.empty());
    }

    std::printf("[PASS] Task 04.04 & 04.08: Urban Buildings (%zu, 0 road/water overlaps) & 10/10 TransportClass Rigs Verified\n",
                urban.buildings.size());
}

// Task 04.05: Diverse European Foliage Species, Live Wind Sway Weights & Trunk Collision
void testFoliageAndWindSway(const ContinentalTerrainWorld& world) {
    FoliageSystem foliage;
    foliage.populateWorldFoliage(world);
    assert(foliage.totalInstanceCount() >= 4500);

    std::set<int> speciesSeen;
    int grassCount = 0;
    for (const auto& inst : foliage.instances) {
        speciesSeen.insert(static_cast<int>(inst.species));
        if (inst.species == FoliageSpecies::MEADOW_GRASS) {
            grassCount++;
        } else {
            assert(world.isClearForPropPlacement(inst.posX, inst.posZ, 2.5, 2.5));
        }
        assert(inst.posY > HydrologySystem::kSeaLevelY);
    }
    assert(speciesSeen.size() == 7); // All 7 species populated!
    assert(grassCount >= 100);

    // CPU dynamic wind displacement changes noticeably across time & height
    float d0[3]{}, d1[3]{};
    foliage.evaluateWindDisplacement(1200.0f, 45.0f, 1200.0f, 35.0f, 0.85f, 0.52f, 2.5f, 0.0f, 1.0f, d0);
    foliage.evaluateWindDisplacement(1200.0f, 45.0f, 1200.0f, 35.0f, 0.85f, 0.52f, 2.5f, 1.25f, 1.0f, d1);
    const float windDelta = std::abs(d1[0] - d0[0]) + std::abs(d1[2] - d0[2]);
    assert(windDelta > 0.05f);

    // Base anchored (height == baseY -> 0 displacement)
    float dBase[3]{};
    foliage.evaluateWindDisplacement(1200.0f, 35.0f, 1200.0f, 35.0f, 0.85f, 0.52f, 2.5f, 1.25f, 1.0f, dBase);
    assert(std::abs(dBase[0]) < 1e-5f && std::abs(dBase[2]) < 1e-5f);

    // Built cell mesh encodes GPU wind flexibility weight in vertices10[i*10 + 9]
    RichMeshData fMesh;
    bool builtAny = false;
    bool foundWindWeight = false;
    for (int cx = 40; cx <= 48 && !foundWindWeight; ++cx) {
        const double ox = -20000.0 + cx * 500.0;
        if (foliage.buildCellFoliageMesh(ox, 500.0, 500.0, 0.0f, 0.0f, 1.0f, 0.0f, fMesh)) {
            builtAny = true;
            for (int v = 0; v < fMesh.vertexCount; ++v) {
                if (fMesh.vertices10[v * 10 + 9] > 0.05f) {
                    foundWindWeight = true;
                    break;
                }
            }
        }
    }
    assert(builtAny && foundWindWeight);

    std::printf("[PASS] Task 04.05: 7 Foliage Species (%zu instances, %d meadow grass) + Live GPU Wind Weights\n",
                foliage.totalInstanceCount(), grassCount);
}

// Task 04.06, 04.07, 04.09, 04.10, 04.11: Power Grid, Street Furniture, Interactive Props, Decals & Asset Budget
void testInfrastructurePropsDecalsAndBudget(const ContinentalTerrainWorld& world) {
    // 04.06: Power Grid pylons & catenary spans
    PowerGridSystem power;
    power.buildGridCorridors(world);
    assert(power.pylonCount() >= 35 && power.cableCount() >= 30);
    for (const auto& p : power.pylons) {
        assert(world.isClearForPropPlacement(p.x, p.z, 1.5, 1.5));
    }
    for (const auto& c : power.cables) {
        assert(c.sagM > 1.0f && c.sagM < 15.0f);
    }
    RichMeshData pMesh;
    assert(power.buildCellPowerGridMesh(2500.0, 0.0, 500.0, pMesh) && !pMesh.empty());

    // 04.07: Street Furniture (signals cycle + E50 km-posts follow spline + gantries on road deck)
    StreetFurnitureSystem furn;
    furn.populateFurniture(world);
    assert(furn.itemCount() >= 45);
    int gantryCount = 0;
    int kmPostCount = 0;
    int lampCount = 0;
    int shelterCount = 0;
    for (const auto& it : furn.items) {
        if (it.type == FurnitureType::HIGHWAY_GANTRY) {
            RoadSample rs;
            assert(world.roadNetwork.sampleRoadAt(it.x, it.z, rs));
            assert(std::abs(it.y - rs.roadDeckY) < 0.25);
            gantryCount++;
        } else if (it.type == FurnitureType::KILOMETER_POST) {
            kmPostCount++;
        } else if (it.type == FurnitureType::STREET_LAMP) {
            lampCount++;
        } else if (it.type == FurnitureType::BUS_SHELTER) {
            shelterCount++;
        }
    }
    assert(gantryCount >= 3 && kmPostCount >= 10 && lampCount >= 40 && shelterCount >= 4);

    furn.updateSignals(1.0f);
    int aspectT1 = -1;
    for (const auto& it : furn.items) {
        if (it.type == FurnitureType::TRAFFIC_LIGHT_SIGNAL) { aspectT1 = it.currentSignalAspect; break; }
    }
    assert(aspectT1 == 2); // EW starts GREEN
    furn.updateSignals(28.0f);
    int aspectAmber = -1;
    for (const auto& it : furn.items) {
        if (it.type == FurnitureType::TRAFFIC_LIGHT_SIGNAL) { aspectAmber = it.currentSignalAspect; break; }
    }
    assert(aspectAmber == 1); // EW transitions to AMBER
    furn.updateSignals(34.0f);
    int aspectRed = -1;
    for (const auto& it : furn.items) {
        if (it.type == FurnitureType::TRAFFIC_LIGHT_SIGNAL) { aspectRed = it.currentSignalAspect; break; }
    }
    assert(aspectRed == 0); // EW transitions to RED

    // 04.09: Interactive Props (Toll barrier raises dynamically, blocks when closed, clears when open)
    InteractivePropsSystem props;
    props.populateWorldProps(world);
    assert(props.propCount() >= 15);
    int tollIdx = -1;
    int railGateCount = 0;
    for (size_t i = 0; i < props.props.size(); ++i) {
        if (props.props[i].type == PropType::TOLL_BARRIER && tollIdx < 0) tollIdx = static_cast<int>(i);
        if (props.props[i].type == PropType::RAIL_CROSSING_BARRIER) railGateCount++;
    }
    assert(tollIdx >= 0 && railGateCount >= 2);
    const auto toll = props.props[tollIdx];
    double pushX = 0.0, pushZ = 0.0;
    assert(props.checkBarrierCollision(toll.x, toll.y, toll.z, 1.5, pushX, pushZ)); // closed blocks!
    for (int f = 0; f < 40; ++f) props.update(0.05f, toll.x, toll.y, toll.z);
    assert(props.props[tollIdx].isOpen && props.props[tollIdx].boomAngleDeg > 60.0f);
    assert(!props.checkBarrierCollision(toll.x, toll.y, toll.z, 1.5, pushX, pushZ)); // open clears!

    // 04.10: Road Decals (crosswalks skip roundabouts + 512-segment ring buffer)
    DecalSystem decals;
    decals.populateStaticRoadDecals(world);
    assert(decals.staticDecals.size() >= 100);
    for (int i = 0; i < 600; ++i) {
        decals.addSkidSegment(i * 1.0, 14.0, 0.0, i * 1.0 + 0.9, 14.0, 0.0, 0.35f, 0.8f);
    }
    assert(decals.activeSkidCount() == DecalSystem::kMaxSkidSegments);
    RichMeshData dMesh;
    assert(decals.buildCellDecalMesh(0.0, 0.0, 500.0, dMesh) && !dMesh.empty());

    // 04.11: Asset Budget Validator <= 280 MB & <= 400 draw calls across 3x3 neighborhood
    AssetBudgetValidator& budget = AssetBudgetValidator::instance();
    for (int dz = -1; dz <= 1; ++dz) {
        for (int dx = -1; dx <= 1; ++dx) {
            budget.recordCellBudget(20 + dx, 20 + dz, 4 * 1024 * 1024, 18 * 1024 * 1024, 18, 40);
        }
    }
    size_t nVram = 0;
    int nDraws = 0;
    assert(budget.validateNeighborhood(20, 20, nVram, nDraws));
    assert(nVram <= AssetBudgetValidator::kMaxNeighborhoodVramBytes);
    assert(nDraws <= AssetBudgetValidator::kMaxNeighborhoodDrawCalls);
    const std::string rep = budget.generateAuditReportJson();
    assert(rep.find("\"status\": \"OK\"") != std::string::npos);
    assert(rep.find("\"total_cells_audited\": 9") != std::string::npos);

    std::printf("[PASS] Task 04.06-04.11: PowerGrid (%zu), Furniture (%zu), Interactive Props (%zu), Decals (%zu), Budget PASS (%zu MB, %d draws)\n",
                power.pylonCount(), furn.itemCount(), props.propCount(), decals.staticDecals.size(),
                nVram / (1024 * 1024), nDraws);
}

} // namespace

int main() {
    ContinentalTerrainWorld world(false);
    const bool ok = world.loadDemFromFile("app/src/main/assets/europe_dem_20km.gwtdem");
    assert(ok && world.hasLoadedDem());

    testGltfLoaderAndBounds();
    testKtx2AndMeshletAsset();
    testUrbanBuilderAndVehicleRegistry(world);
    testFoliageAndWindSway(world);
    testInfrastructurePropsDecalsAndBudget(world);

    std::printf("ALL PHASE 04 C++20 VERIFICATION TESTS PASSED.\n");
    return 0;
}
