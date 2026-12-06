#pragma once

#include "gwts_math.hpp"
#include "gwts_virtual_geo.hpp"
#include <array>
#include <cstdint>
#include <limits>
#include <string>
#include <unordered_map>
#include <vector>

namespace gwts {

enum class SurfaceType : int32_t {
    ASPHALT_DRY = 0,
    ASPHALT_WET = 1,
    CONCRETE = 2,
    COBBLESTONE = 3,
    GRAVEL = 4,
    DIRT = 5,
    GRASS = 6,
    SOIL = 7,
    ROCK = 8,
    SNOW = 9,
    BLACK_ICE = 10,
    STEEL_DECK = 11,
    WATER = 12,
    SEABED = 13
};

const char* surfaceTypeName(SurfaceType s);
float surfaceTypeFriction(SurfaceType s);

namespace GroundLayerMask {
constexpr int32_t TERRAIN = 1 << 0;
constexpr int32_t ROAD    = 1 << 1;
constexpr int32_t RAIL    = 1 << 2;
constexpr int32_t BRIDGE  = 1 << 3;
constexpr int32_t TUNNEL  = 1 << 4;
constexpr int32_t HUB     = 1 << 5;
constexpr int32_t WATER   = 1 << 6;
constexpr int32_t ALL_SOLID = TERRAIN | ROAD | RAIL | BRIDGE | TUNNEL | HUB;
constexpr int32_t ALL_WITH_WATER = ALL_SOLID | WATER;
} // namespace GroundLayerMask

struct GroundHit {
    bool hit = false;
    double hitY = 0.0;
    float normalX = 0.0f;
    float normalY = 1.0f;
    float normalZ = 0.0f;
    SurfaceType surfaceType = SurfaceType::GRASS;
    float frictionMu = 0.56f;
    float waterDepthM = 0.0f;
    bool inTunnel = false;
    bool onBridge = false;
    bool onRunwayOrQuay = false;

    void reset() {
        hit = false;
        hitY = 0.0;
        normalX = 0.0f; normalY = 1.0f; normalZ = 0.0f;
        surfaceType = SurfaceType::GRASS;
        frictionMu = 0.56f;
        waterDepthM = 0.0f;
        inTunnel = false;
        onBridge = false;
        onRunwayOrQuay = false;
    }
};

struct RichMeshData {
    std::vector<float> vertices10; // Pos3 + Norm3 + ColorMeta4
    int32_t vertexCount = 0;
    std::vector<int32_t> indices;
    int32_t indexCount = 0;

    bool empty() const { return indexCount <= 0 || vertexCount <= 0; }
};

struct TerrainCellPackage {
    double minHeight = 0.0;
    double heightSpan = 1.0;
    std::vector<int16_t> quantizedHeights;
    RichMeshData mesh;

    double decodeQuantizedHeight(int idx) const {
        const double norm = (static_cast<double>(quantizedHeights[idx]) + 32768.0) / 65535.0;
        return minHeight + norm * heightSpan;
    }
};

enum class HydroSegmentKind : int32_t {
    SNOWMELT_STREAM,
    WATERFALL_CHUTE,
    PLUNGE_POOL,
    SLOPED_RIVER,
    SHORELINE_LAKE,
    ESTUARY
};

struct HydroNode {
    double x, z, waterY, halfWidthM, bedDepthM, bankFreeboardM;
    HydroSegmentKind kind;
};

struct HydroSample {
    bool hasInlandWater = false;
    double waterY = 0.0;
    double targetBedY = 0.0;
    double minBankY = 0.0;
    double bankBlendWeight = 0.0;
    double channelBlendWeight = 0.0;
    float foamHint = 0.0f;
    HydroSegmentKind kind = HydroSegmentKind::SLOPED_RIVER;
};

class ContinentalTerrainWorld;

class HydrologySystem {
public:
    static constexpr double kSeaLevelY = 0.0;
    static constexpr double kAbyssMinY = -250.0;
    static constexpr double kCoastlineBaseX = -6000.0;

    std::vector<HydroNode> nodes;

    HydrologySystem();

    double coastlineXAtZ(double z) const;
    bool sampleOceanBathymetry(double x, double z, double& outY) const;
    bool sampleInlandHydrology(double x, double z, HydroSample& out) const;
    double applyTerrainCarving(double x, double z, double rawHeight, HydroSample& scratch) const;

    bool buildCellWaterMesh(double cellOriginX, double cellOriginZ, double cellSizeM, double stepM,
                            const ContinentalTerrainWorld& world, RichMeshData& outMesh) const;

private:
    static constexpr double kBucketCellM = 800.0;
    static constexpr double kGridMin = -32000.0;
    static constexpr int kGridCells = 80;
    std::vector<std::vector<int32_t>> buckets_;
};

struct TunnelVolume {
    std::string id;
    double startX, startY, startZ;
    double endX, endY, endZ;
    double halfWidthM, archHeightM;
    double lengthM = 0.0;
    double dirX = 1.0, dirZ = 0.0, rightX = 0.0, rightZ = 1.0;

    void finalize();
    bool shouldCutTerrainMouth(double x, double z, double quadHalfSizeM = 6.0) const;
    double applyPortalAndMassifProfile(double x, double z, double terrainY) const;
};

struct BridgeSpan {
    std::string id;
    double startX, startY, startZ;
    double endX, endY, endZ;
    double halfWidthM, pierSpacingM;
    bool isCableStayed;
    double lengthM = 0.0;
    double dirX = 0.0, dirZ = 1.0, rightX = -1.0, rightZ = 0.0;

    void finalize();
    bool sampleDeckY(double x, double z, double& outY) const;
    void computePierPositions(std::vector<std::pair<double, double>>& outPiers) const;
};

class EuropeDemAsset {
public:
    bool loadFromMemory(const uint8_t* data, size_t len);
    bool loadFromFile(const char* path);
    void clear();

    bool isLoaded() const { return width_ >= 4 && height_ >= 4 && heightsM_.size() == static_cast<size_t>(width_ * height_); }
    int width() const { return width_; }
    int height() const { return height_; }
    double sampleBicubic(double x, double z) const;

private:
    int width_ = 0;
    int height_ = 0;
    double minX_ = -32000.0;
    double maxX_ = 32000.0;
    double minZ_ = -32000.0;
    double maxZ_ = 32000.0;
    float minElevM_ = -250.0f;
    float maxElevM_ = 2800.0f;
    std::vector<float> heightsM_;

    float atClamped(int ix, int iz) const;
};

class TunnelAndBridgeManager {
public:
    std::vector<TunnelVolume> tunnels;
    std::vector<BridgeSpan> bridges;

    TunnelAndBridgeManager();

    bool shouldCutTerrainAt(double x, double z, double quadHalfSizeM = 12.5) const;
    bool sampleTunnelDeck(double x, double z, double refY, double& outY) const;
    bool sampleBridgeDeck(double x, double z, double refY, double& outY) const;
    bool sampleTunnelDeckInfo(double x, double z, double refY, double& outY, float outNorm[3]) const;
    bool sampleBridgeDeckInfo(double x, double z, double refY, double& outY, float outNorm[3],
                              double* outAbsLat = nullptr, double* outHalfWidthM = nullptr,
                              double* outRightX = nullptr, double* outRightZ = nullptr,
                              double* outSignedLat = nullptr) const;
    bool buildStructuralMeshes(double cellOriginX, double cellOriginZ, double cellSizeM,
                               const ContinentalTerrainWorld& world, RichMeshData& outMesh) const;
};

enum class RoadTier : int32_t {
    MOTORWAY = 0,
    ARTERIAL = 1,
    CITY_STREET = 2,
    ALPINE_PASS = 3,
    RURAL_DIRT = 4
};

struct RoadTierSpec {
    float halfWidthM;
    float shoulderM;
    int lanesPerDir;
    int speedLimitKmh;
    SurfaceType surface;
};

const RoadTierSpec& roadTierSpec(RoadTier t);

struct RoadPolySegment {
    int32_t id;
    std::string routeName;
    RoadTier tier;
    double x0, y0, z0;
    double x1, y1, z1;
    double lengthM;
    double dirX, dirZ, rightX, rightZ;
    float bankAngleRad;
    bool isBridge;
    bool isTunnel;
    float bankAngle0 = 0.0f;
    float bankAngle1 = 0.0f;
};

struct RoadSample {
    bool onRoadSurface = false;
    bool inCarveZone = false;
    double roadDeckY = 0.0;
    double distanceM = 1e18;
    double halfWidthM = 0.0;
    double embankmentBlend = 0.0;
    SurfaceType surfaceType = SurfaceType::ASPHALT_DRY;
    bool isBridge = false;
    bool isTunnel = false;
    float bankAngleRad = 0.0f;
    float normalX = 0.0f;
    float normalY = 1.0f;
    float normalZ = 0.0f;
    double dirX = 1.0;
    double dirZ = 0.0;
    double rightX = 0.0;
    double rightZ = 1.0;
    double signedLateralM = 0.0;
};

enum class RoadJunctionKind : int32_t {
    FOUR_WAY = 0,
    T_JUNCTION = 1,
    ROUNDABOUT = 2,
    OFF_RAMP_DIVERGE = 3,
    ON_RAMP_MERGE = 4
};

struct RampGoreWedge {
    double apexX = 0.0;
    double apexY = 0.0;
    double apexZ = 0.0;
    double mainDirX = 1.0;
    double mainDirZ = 0.0;
    double mainRightX = 0.0;
    double mainRightZ = 1.0;
    float mainHalfWidthM = 11.5f;
    float rampHalfWidthM = 6.2f;
    float taperLengthM = 58.0f;
    bool isOffRampDiverge = true;
};

struct RoadSolverStats {
    int32_t junctionCount = 0;
    int32_t tJunctionCount = 0;
    int32_t fourWayCount = 0;
    int32_t roundaboutCount = 0;
    int32_t offRampCount = 0;
    int32_t rampGoreCount = 0;
    int32_t gradeSeparatedCrossings = 0;
    int32_t mergedJunctionCount = 0;
    int32_t trimmedSegmentsCount = 0;
    int32_t removedOverlapSegmentsCount = 0;
    double enforcedMinSpacingM = 0.0;
    int32_t spacingViolationCount = 0;
    int32_t remainingSurfaceOverlapCount = 0;
};

struct RoadJunction {
    int32_t id = 0;
    std::string name;
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
    double radiusM = 14.0;
    RoadTier primaryTier = RoadTier::CITY_STREET;
    RoadJunctionKind kind = RoadJunctionKind::FOUR_WAY;
    bool isSignalized = false;
    bool isRoundabout = false;
    std::vector<double> approachAnglesRad;
};

struct RoadContextInfo {
    bool found = false;
    RoadTier tier = RoadTier::CITY_STREET;
    int speedLimitKmh = 50;
    double distanceM = 1e18;
    const char* routeShort = "METRO";
};

struct RoadGraphNode {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
    std::vector<std::pair<int32_t, float>> edges;
};

class RoadNetwork {
public:
    std::vector<RoadPolySegment> segments;
    std::vector<RoadJunction> junctions;
    std::vector<RampGoreWedge> rampGores;
    std::vector<RoadGraphNode> graphNodes;
    RoadSolverStats solverStats{};
    std::unordered_map<std::string, std::pair<double, double>> hubNodes;
    double totalCenterlineKm = 0.0;
    double totalLaneKm = 0.0;
    double maxGradePercent = 0.0;

    void build(const ContinentalTerrainWorld& world);
    void buildRoutingGraph();
    bool computeRoutePath(double startX, double startY, double startZ,
                          double destX, double destY, double destZ,
                          std::vector<std::array<double, 2>>& outWaypoints,
                          double& outTotalDistanceM) const;
    bool sampleRoadAt(double x, double z, RoadSample& out, bool surfaceRoadsOnly = false) const;
    bool findNearestRoadInfo(double x, double z, RoadContextInfo& out, double maxRadiusM = 65.0) const;
    void querySegmentsInRadius(double x, double z, double radiusM, std::vector<int32_t>& outIndices) const;
    bool sampleJunctionAt(double x, double z, double& outY, double& outRadius) const;
    const RoadJunction* findNearestJunction(double x, double z, double maxDistM = 36.0) const;
    double applyRoadbedCarving(double x, double z, double terrainY, RoadSample& scratch) const;
    bool buildCellRoadMesh(double cellOriginX, double cellOriginZ, double cellSizeM, RichMeshData& outMesh) const;

private:
    static constexpr double kBucketCellM = 800.0;
    static constexpr double kGridMin = -32000.0;
    static constexpr int kGridCells = 80;
    static constexpr double kEmbankmentSkirtM = 9.0;
    std::vector<std::vector<int32_t>> buckets_;

    void addSplineRoute(const std::string& name, RoadTier tier,
                        const std::vector<std::pair<double, double>>& waypoints,
                        const ContinentalTerrainWorld& world,
                        bool hasForcedStart, double forcedStartY,
                        bool hasForcedEnd, double forcedEndY,
                        double stepLenM);
    void addExplicitElevRoute(const std::string& name, RoadTier tier,
                              const std::vector<std::array<double, 3>>& waypoints,
                              bool isBridge, bool isTunnel, double stepLenM);
    void emitPolySegments(const std::string& name, RoadTier tier,
                          const std::vector<std::array<double, 3>>& pts,
                          bool isBridge, bool isTunnel);
};

struct RailSegment {
    int32_t id;
    double x0, y0, z0;
    double x1, y1, z1;
    double lengthM;
    double dirX, dirZ, rightX, rightZ;
    bool isBridge;
};

struct LevelCrossing {
    double x, y, z, radiusM;
};

struct RailSample {
    bool onRailCorridor = false;
    double ballastBaseY = 0.0;
    double railheadY = 0.0;
    double distanceM = 1e18;
    double blendWeight = 0.0;
    bool isBridge = false;
};

class RailNetwork {
public:
    static constexpr double kGaugeM = 1.435;
    static constexpr double kBallastHalfWidthM = 2.6;
    static constexpr double kBallastHeightM = 0.26;
    static constexpr double kRailCrownOffsetM = 0.28;
    static constexpr double kMaxGradeSlope = 0.0245;

    std::vector<RailSegment> segments;
    std::vector<LevelCrossing> levelCrossings;
    double totalTrackKm = 0.0;
    double maxGradePercent = 0.0;

    void build(const ContinentalTerrainWorld& world);
    bool sampleRailAt(double x, double z, RailSample& out) const;
    double applyRailbedGrounding(double x, double z, double terrainY, RailSample& scratch) const;
    bool buildCellRailMesh(double cellOriginX, double cellOriginZ, double cellSizeM,
                           const ContinentalTerrainWorld& world, RichMeshData& outMesh) const;

private:
    static constexpr double kBucketCellM = 800.0;
    static constexpr double kGridMin = -32000.0;
    static constexpr int kGridCells = 80;
    std::vector<std::vector<int32_t>> buckets_;
};

namespace HubAirport {
constexpr double kRunwayMinX = -3500.0;
constexpr double kRunwayMaxX = -1300.0;
constexpr double kRunwayCenterZ = -3600.0;
constexpr double kRunwayHalfWidthM = 22.5;
constexpr double kElevationY = 18.0;
constexpr double kApronMinX = -2700.0;
constexpr double kApronMaxX = -2100.0;
constexpr double kApronMinZ = -3450.0;
constexpr double kApronMaxZ = -3180.0;

bool isInsideRunwayPad(double x, double z);
bool isInsideApronOrTaxiway(double x, double z);
double applyFlatGrading(double x, double z, double terrainY);
bool buildAirportCellMesh(double cellOriginX, double cellOriginZ, double cellSizeM, RichMeshData& outMesh);
} // namespace HubAirport

namespace HubSeaport {
constexpr double kQuayMinX = -6180.0;
constexpr double kQuayMaxX = -5920.0;
constexpr double kQuayMinZ = -520.0;
constexpr double kQuayMaxZ = 420.0;
constexpr double kQuayY = 2.40;
constexpr double kRampMinX = -6225.0;

bool isInsideQuay(double x, double z);
bool sampleRampY(double x, double z, double& outY);
double applyQuayGrading(double x, double z, double terrainY);
bool buildSeaportCellMesh(double cellOriginX, double cellOriginZ, double cellSizeM, RichMeshData& outMesh);
} // namespace HubSeaport

enum class FarmlandCropType : int32_t {
    PLOWED_SOIL = 0,
    GOLDEN_WHEAT = 1,
    GREEN_BARLEY = 2,
    MEADOW_PASTURE = 3
};

struct CropColor { float r, g, b; FarmlandCropType type; };

namespace FarmlandGenerator {
CropColor sampleCropParcel(double x, double z);
inline double computeEmbeddedFoundationY(double groundY, double embedDepthM = 0.25) {
    return groundY - embedDepthM;
}
} // namespace FarmlandGenerator

class WorldPartitionManager {
public:
    static constexpr double kWorldHalfExtentM = 32000.0;
    static constexpr double kCellSizeM = 500.0;
    static constexpr int kGridDim = 128;

    int maxFullCells = 9;
    int maxHlodCells = 40;
    int activeFullCount = 0;
    int activeHlodCount = 0;

    WorldPartitionManager(int fullCap = 9, int hlodCap = 40);
    void configure(int fullCap, int hlodCap);
    void updateStreaming(double worldX, double worldZ, int64_t frameStamp, int maxUploadsPerFrame);
    void teleportAndBarrier(double worldX, double worldZ, int64_t frameStamp);
    bool isImmediateNeighborhoodReady() const;

private:
    enum class CellState : uint8_t { UNLOADED = 0, HLOD = 1, FULL = 2 };
    struct CellRecord {
        CellState state = CellState::UNLOADED;
        int64_t lastUsedFrame = 0;
    };
    std::array<CellRecord, kGridDim * kGridDim> cells_{};
    int centerCx_ = 64;
    int centerCz_ = 64;

    void enforceMemoryBudgets();
};

class ContinentalTerrainWorld {
public:
    HydrologySystem hydrology;
    TunnelAndBridgeManager tunnelBridgeManager;
    RoadNetwork roadNetwork;
    RailNetwork railNetwork;
    EuropeDemAsset europeDem;

    ContinentalTerrainWorld();
    explicit ContinentalTerrainWorld(bool buildImmediately);

    void buildNetworks();
    bool loadDemFromMemory(const uint8_t* data, size_t len);
    bool loadDemFromFile(const char* path);
    bool hasLoadedDem() const { return europeDem.isLoaded(); }

    static constexpr double kNoRefY = -1e9;
    double sampleBaseRelief(double x, double z) const;
    double sampleBasePlusHydrology(double x, double z) const;
    double sampleTerrainBeforeRail(double x, double z) const;
    double sampleTerrainHeight(double x, double z) const;
    void sampleTerrainNormal(double x, double z, float* outNormal3) const;
    bool sampleGroundSurface(double x, double z, double refY, int32_t layerMask, GroundHit& outHit) const;

    void buildQuantizedTerrainCellMesh(double cellOriginX, double cellOriginZ,
                                       double cellSizeM, double stepM,
                                       TerrainCellPackage& outPkg) const;
    void buildFarContinentalTerrainMesh(RichMeshData& outMesh) const;

    bool isClearForPropPlacement(double wx, double wz, double halfX, double halfZ) const;
    void populateGroundedWorldProps(std::vector<MeshletCluster>& outProps) const;
};

} // namespace gwts
