#pragma once

#include "gwts_math.hpp"
#include "gwts_spatial.hpp"
#include "gwts_virtual_geo.hpp"
#include "gwts_world.hpp"
#include <GLES3/gl3.h>
#include <array>
#include <atomic>
#include <cstdint>
#include <string>
#include <unordered_map>
#include <vector>

namespace gwts {

namespace ShaderFeatures {
constexpr int32_t INSTANCING         = 1 << 0;
constexpr int32_t GRID_PATTERN       = 1 << 1;
constexpr int32_t FAR_HORIZON_HAZE   = 1 << 2;
constexpr int32_t TERRAIN_TRIPLANAR  = 1 << 3;
constexpr int32_t SINGLE_LAYER_WATER = 1 << 4;
constexpr int32_t ROAD_OR_RAIL       = 1 << 5;
constexpr int32_t POST_ACES_BLIT     = 1 << 6;
constexpr int32_t SKY_DOME           = 1 << 7;
constexpr int32_t NATIVE_SLATE_UI    = 1 << 8;
} // namespace ShaderFeatures

namespace InputActionType {
constexpr int32_t NONE = 0;
constexpr int32_t ORBIT_DELTA = 1;
constexpr int32_t ZOOM_DELTA = 2;
constexpr int32_t MOVE_INPUT = 3;
constexpr int32_t TELEPORT = 4;
constexpr int32_t TOGGLE_PAUSE = 5;
constexpr int32_t SET_CAMERA_PASS_MODE = 6;
constexpr int32_t SET_TARGET_FPS_MODE = 7;
constexpr int32_t TOUCH_DOWN = 8;
constexpr int32_t TOUCH_MOVE = 9;
constexpr int32_t TOUCH_UP = 10;
} // namespace InputActionType

struct NativeInputEvent {
    int32_t type = InputActionType::NONE;
    double arg0 = 0.0;
    double arg1 = 0.0;
    double arg2 = 0.0;
    int32_t intArg = 0;
};

class NativeLockFreeInputRing {
public:
    static constexpr int kCapacity = 256;
    static constexpr int kMask = kCapacity - 1;

    bool tryPush(int32_t type, double arg0, double arg1, double arg2, int32_t intArg) {
        const int tail = tail_.load(std::memory_order_relaxed);
        const int nextTail = (tail + 1) & kMask;
        if (nextTail == head_.load(std::memory_order_acquire)) return false;
        slots_[tail] = {type, arg0, arg1, arg2, intArg};
        tail_.store(nextTail, std::memory_order_release);
        return true;
    }

    template <typename Fn>
    void drainAll(Fn&& fn) {
        while (true) {
            const int head = head_.load(std::memory_order_relaxed);
            if (head == tail_.load(std::memory_order_acquire)) break;
            fn(slots_[head]);
            head_.store((head + 1) & kMask, std::memory_order_release);
        }
    }

private:
    std::array<NativeInputEvent, kCapacity> slots_{};
    std::atomic<int> head_{0};
    std::atomic<int> tail_{0};
};

class NativeShaderCache {
public:
    static constexpr GLuint kPerFrameUboBinding = 0;
    static constexpr int kPerFrameUboFloats = 28;

    static std::string buildVertexSource(int32_t featureMask);
    static std::string buildFragmentSource(int32_t featureMask);

    void precacheAll();
    GLuint getOrCompile(int32_t featureMask);
    void updatePerFrameUbo(const float* viewProj16,
                           float sunX, float sunY, float sunZ, float simTimeSec,
                           float fogR, float fogG, float fogB, float fogDensity,
                           float camOffX, float camOffY, float camOffZ, float passIndex);
    void release();

private:
    std::unordered_map<int32_t, GLuint> programs_;
    GLuint perFrameUboId_ = 0;
    float uboScratch_[kPerFrameUboFloats]{};

    static GLuint compileShader(GLenum type, const std::string& src);
    static GLuint compileFromSource(int32_t featureMask);
};

class NativeTbdrOffscreenTarget {
public:
    GLuint fboId = 0;
    GLuint colorTexId = 0;
    GLuint depthRboId = 0;
    int32_t width = 0;
    int32_t height = 0;
    int64_t invalidateCount = 0;

    void ensureSize(int32_t targetW, int32_t targetH);
    void bindForScene();
    void invalidateDepthAndUnbind();
    void release();
};

class NativeGpuMesh {
public:
    GLuint vaoId = 0;
    GLuint vboId = 0;
    GLuint iboId = 0;
    GLuint instanceVboId = 0;
    int32_t indexCount = 0;
    int32_t triangleCount = 0;
    bool useIntIndices = false;

    void uploadIndexedUnitMesh(const float* vertices6, int32_t vertexCount,
                               const uint16_t* indices, int32_t idxCount, int32_t maxInstances);
    void uploadRichMesh(const RichMeshData& mesh);
    void updateInstancesAndDraw(const InstanceBatcher& batcher);
    void drawSingle();
    void release();
};

struct NativeSlateVertex {
    float x, y;
    float u, v;
    float r, g, b, a;
    float mode;              // 0 = rect, 1 = circle/ring
    float innerRadiusRatio;  // inner/outer radius ratio for rings
};

class NativeSlateBatcher {
public:
    static constexpr int kMaxVertices = 4096;

    NativeSlateBatcher();
    ~NativeSlateBatcher();

    void init();
    void release();
    void begin(int32_t viewportW, int32_t viewportH);
    void addRect(float x, float y, float w, float h, float r, float g, float b, float a);
    void addRoundedRect(float x, float y, float w, float h, float cornerRadius, float r, float g, float b, float a);
    void addCircle(float cx, float cy, float radius, float r, float g, float b, float a, float innerRadius = 0.0f);
    void addLine(float x0, float y0, float x1, float y1, float thickness, float r, float g, float b, float a);
    void flush(GLuint prog, GLint locViewportSize);

    int32_t vertexCount() const { return static_cast<int32_t>(vertices_.size()); }

private:
    GLuint vaoId_ = 0;
    GLuint vboId_ = 0;
    int32_t viewportW_ = 1920;
    int32_t viewportH_ = 1080;
    std::vector<NativeSlateVertex> vertices_;

    void pushTri(const NativeSlateVertex& v0, const NativeSlateVertex& v1, const NativeSlateVertex& v2);
    void pushQuad(const NativeSlateVertex& v0, const NativeSlateVertex& v1, const NativeSlateVertex& v2, const NativeSlateVertex& v3);
};

struct NativeTelemetrySnapshot {
    float fps = 60.0f;
    int32_t targetFpsMode = 1;    // 0=30, 1=60, 2=120
    int32_t effectiveFpsMode = 1;
    float p50Ms = 16.67f;
    float p95Ms = 16.67f;
    float p99Ms = 16.67f;
    float physicsMs = 0.0f;
    float cullMs = 0.0f;
    float renderCpuMs = 0.0f;
    float streamMs = 0.0f;
    int32_t drawCalls = 0;
    int32_t activeTriangles = 0;
    int32_t pssMb = 64;
    double camWorldX = 0.0;
    double camWorldY = 14.0;
    double camWorldZ = 140.0;
    int32_t originTileX = 0;
    int32_t originTileZ = 0;
    int32_t activeFullCells = 9;
    int32_t activeHlodCells = 0;
    float renderScale = 0.85f;
    bool thermalThrottled = false;
    int32_t cameraPassMode = 0; // 0=Dual, 1=Near, 2=Far
    float raycastProbeDistM = -1.0f;
    int32_t lod0Count = 0;
    int32_t lod1Count = 0;
    int32_t lod2Count = 0;
    int32_t lod3Count = 0;
    int32_t coneCulledCount = 0;
    int32_t frustumCulledCount = 0;
    float groundY = 0.0f;
    float waterDepthM = 0.0f;
    float headingDeg = 0.0f;
    float speedKmh = 0.0f;
    bool isPaused = false;
    char surfaceName[32] = "ASPHALT_DRY";
    char regionName[48] = "Metro Central";
    char qualityTierLabel[48] = "Native C++20 Mali-G57 60FPS";
};

class GwtsNativeEngine {
public:
    GwtsNativeEngine();
    ~GwtsNativeEngine();

    void onSurfaceCreated(const std::string& gpuRendererName, int64_t totalRamMb);
    void onSurfaceChanged(int32_t width, int32_t height);
    void onDrawFrame(float thermalHeadroom);
    void onHostPause();
    void onHostResume();

    bool pushInput(int32_t type, double arg0, double arg1, double arg2, int32_t intArg);
    NativeTelemetrySnapshot readTelemetry() const;

    const ContinentalTerrainWorld& world() const { return world_; }

private:
    static constexpr int32_t kMaxResidentGpuCells = 12;
    static constexpr double kMaxRoamSpeedMps = 38.0;

    struct CellGpuBundle {
        int64_t cellKey = -1;
        double cellOriginX = 0.0;
        double cellOriginZ = 0.0;
        NativeGpuMesh terrainMesh, waterMesh, roadMesh, railMesh, structMesh, airportMesh, seaportMesh;
        bool hasTerrain = false, hasWater = false, hasRoad = false, hasRail = false;
        bool hasStruct = false, hasAirport = false, hasSeaport = false;
        int64_t lastUsedFrame = 0;

        void release();
    };

    EngineLoop engineLoop_;
    FloatingOrigin floatingOrigin_;
    SpatialGrid spatialGrid_{2048};
    RaycastHit raycastHit_;
    GroundHit groundHit_;

    NativeShaderCache shaderCache_;
    DualCameraMatrices dualCam_;
    VirtualGeoEvaluator virtualGeo_;
    NativeTbdrOffscreenTarget tbdrTarget_;

    std::array<InstanceBatcher, 4> nearBatchers_{
        InstanceBatcher(1024), InstanceBatcher(1024), InstanceBatcher(1024), InstanceBatcher(1024)
    };
    std::array<InstanceBatcher, 4> farBatchers_{
        InstanceBatcher(1024), InstanceBatcher(1024), InstanceBatcher(1024), InstanceBatcher(1024)
    };
    std::array<NativeGpuMesh, 4> propMeshes_{};
    NativeGpuMesh fullscreenQuadMesh_;
    NativeGpuMesh farContinentMesh_;
    std::array<CellGpuBundle, kMaxResidentGpuCells> cellBundles_{};

    ContinentalTerrainWorld world_;
    WorldPartitionManager worldPartition_{9, 40};
    std::vector<MeshletCluster> worldProps_;

    NativeLockFreeInputRing inputRing_;
    mutable std::atomic<int> activeTelemetryIdx_{0};
    NativeTelemetrySnapshot telemetryBuffers_[2]{};

    // Frame timing & P50/P95/P99 profiler ring
    std::array<float, 120> frameTimesMs_{};
    int frameTimeCursor_ = 0;
    int frameTimeCount_ = 0;

    // Game & camera runtime state
    double targetX_ = 0.0;
    double targetY_ = 14.0;
    double targetZ_ = 140.0;
    double moveStrafe_ = 0.0;
    double moveForward_ = 0.0;
    double speedMps_ = 0.0;
    bool playerHasInteracted_ = false;
    double orbitYawRad_ = 0.68;
    double orbitPitchRad_ = 0.26;
    double orbitDistM_ = 58.0;
    int32_t viewportWidth_ = 2400;
    int32_t viewportHeight_ = 1080;
    int32_t cameraPassMode_ = 0;
    int32_t targetFpsMode_ = 1;
    int32_t effectiveFpsMode_ = 1;
    float renderScale_ = 0.85f;
    float lodBias_ = 1.0f;
    bool thermalThrottled_ = false;
    int32_t thermalOverCount_ = 0;
    int32_t thermalCoolCount_ = 0;
    int64_t frameCounter_ = 0;
    int64_t prevPaceEndNs_ = 0;

    GLint locPostSceneTex_ = -1;
    GLint locSkyRight_ = -1, locSkyUp_ = -1, locSkyFwd_ = -1;
    GLint locFarModel_ = -1, locTerrainModel_ = -1, locRoadModel_ = -1, locWaterModel_ = -1;
    GLint locSlateViewport_ = -1;
    std::string gpuLabel_ = "Native C++20 Mali-G57 60FPS";

    NativeSlateBatcher slateBatcher_;

    bool touchStickActive_ = false;
    int32_t touchStickPointerId_ = -1;
    float touchStickOriginX_ = 140.0f;
    float touchStickOriginY_ = 820.0f;
    float touchStickKnobX_ = 140.0f;
    float touchStickKnobY_ = 820.0f;

    bool touchOrbitActive_ = false;
    int32_t touchOrbitPointerId_ = -1;
    float touchLastOrbitX_ = 0.0f;
    float touchLastOrbitY_ = 0.0f;

    bool showNativeProfiler_ = false;
    bool showNativeFastTravel_ = false;

    void buildPropUnitMeshes();
    void updateActiveCellsAndUpload(double camX, double camZ, int64_t frameStamp, int maxUploads);
    void buildAndUploadCell(CellGpuBundle& bundle, int cx, int cz, int64_t key, int64_t frameStamp);
    void renderFarPass(int32_t* outStats);
    void renderNearPass(int64_t frameStamp, int32_t* outStats);
    void evaluateGroundedProps(float projY);
    void handleTouchDown(int32_t pointerId, float x, float y);
    void handleTouchMove(int32_t pointerId, float x, float y);
    void handleTouchUp(int32_t pointerId, float x, float y);
    void renderNativeSlateHud();
    void publishTelemetry(float physMs, float cullMs, float renderCpuMs, float streamMs, float totalMs, int32_t draws, int32_t tris);
    static const char* resolveRegionName(double x, double z, bool inTunnel, bool onBridge);
};

} // namespace gwts
