#pragma once

#include "gwts_ai_driver_visuals.hpp"
#include "gwts_air_traffic.hpp"
#include "gwts_asset_budget.hpp"
#include "gwts_atmosphere.hpp"
#include "gwts_audio.hpp"
#include "gwts_braking.hpp"
#include "gwts_buoyancy.hpp"
#include "gwts_career.hpp"
#include "gwts_character_skin.hpp"
#include "gwts_class_bus.hpp"
#include "gwts_class_car.hpp"
#include "gwts_class_moto.hpp"
#include "gwts_class_plane.hpp"
#include "gwts_class_ship.hpp"
#include "gwts_class_train.hpp"
#include "gwts_class_truck.hpp"
#include "gwts_class_van.hpp"
#include "gwts_cloud_layer.hpp"
#include "gwts_crosswind.hpp"
#include "gwts_crowd_scheduler.hpp"
#include "gwts_decals.hpp"
#include "gwts_door_animator.hpp"
#include "gwts_entry_exit.hpp"
#include "gwts_flight_dynamics.hpp"
#include "gwts_foliage.hpp"
#include "gwts_foot_ik.hpp"
#include "gwts_footsteps.hpp"
#include "gwts_gltf_loader.hpp"
#include "gwts_hand_ik.hpp"
#include "gwts_input_context.hpp"
#include "gwts_interaction_ray.hpp"
#include "gwts_interactive_props.hpp"
#include "gwts_intersections.hpp"
#include "gwts_ktx2_loader.hpp"
#include "gwts_light_cluster.hpp"
#include "gwts_maritime_scheduler.hpp"
#include "gwts_math.hpp"
#include "gwts_meshlet_asset.hpp"
#include "gwts_mirror_renderer.hpp"
#include "gwts_moto_damage.hpp"
#include "gwts_moving_platform.hpp"
#include "gwts_narrowphase.hpp"
#include "gwts_pbr_post.hpp"
#include "gwts_pedestrian_mass.hpp"
#include "gwts_physics_rb.hpp"
#include "gwts_player_mover.hpp"
#include "gwts_power_grid.hpp"
#include "gwts_powertrain.hpp"
#include "gwts_rail_scheduler.hpp"
#include "gwts_shadow_csm.hpp"
#include "gwts_sky_atmosphere.hpp"
#include "gwts_skybounce_gi.hpp"
#include "gwts_slate_hud.hpp"
#include "gwts_spatial.hpp"
#include "gwts_street_furniture.hpp"
#include "gwts_suspension.hpp"
#include "gwts_terminal_machinery.hpp"
#include "gwts_time_of_day.hpp"
#include "gwts_tire_model.hpp"
#include "gwts_traffic_idm.hpp"
#include "gwts_traffic_law.hpp"
#include "gwts_traffic_mass.hpp"
#include "gwts_traffic_overtake.hpp"
#include "gwts_traffic_patterns.hpp"
#include "gwts_traffic_watchdog.hpp"
#include "gwts_trailer_coupling.hpp"
#include "gwts_train_dynamics.hpp"
#include "gwts_urban_builder.hpp"
#include "gwts_vehicle_registry.hpp"
#include "gwts_virtual_geo.hpp"
#include "gwts_walkaround.hpp"
#include "gwts_waterfall_fx.hpp"
#include "gwts_weather.hpp"
#include "gwts_wetness_fx.hpp"
#include "gwts_world.hpp"
#include <GLES3/gl3.h>
#include <array>
#include <atomic>
#include <cstdint>
#include <deque>
#include <mutex>
#include <string>
#include <thread>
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
constexpr int32_t SHADOW_DEPTH       = 1 << 9;
constexpr int32_t WEATHER_PARTICLES  = 1 << 10;
constexpr int32_t WATERFALL_FX       = 1 << 11;
constexpr int32_t MIRROR_BLIT        = 1 << 12;
constexpr int32_t FOLIAGE_WIND       = 1 << 13;
constexpr int32_t DECAL_OVERLAY      = 1 << 14;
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
constexpr int32_t SET_DISPLAY_METRICS = 11; // arg0=density, arg1=safeLeft, arg2=safeTop
constexpr int32_t SET_SAFE_INSETS = 12;     // arg0=safeRight, arg1=safeBottom
constexpr int32_t TILT_STEER_INPUT = 13;    // arg0=tiltRollRad
} // namespace InputActionType

struct NativeInputEvent {
    int32_t type = InputActionType::NONE;
    double arg0 = 0.0;
    double arg1 = 0.0;
    double arg2 = 0.0;
    int32_t intArg = 0;
};

struct LightingPbrUboData {
    float cascadeVP0[16]{};
    float cascadeVP1[16]{};
    float sunColorAndShadow[4]{};     // rgb = sunColor * intensity, w = shadowStrength
    float skyMoodAndCloud[4]{};       // x = starVisibility, y = cloudCoverage, z = windOffX, w = windOffZ
    float moonDirAndIntensity[4]{};   // xyz = moonDir, w = moonIntensity
    float weatherFx[4]{};             // x = wetness, y = blackIceMask, z = ripplePhase, w = rainIntensity
    float underwaterAndFog[4]{};      // x = heightFalloff, y = mieInscatter, z = causticsStrength, w = abyssDarkness
    float probeOriginAndSpan[4]{};    // x = volOriginX, y = volMinY, z = volOriginZ, w = spanXZ
    float probeVertAndLights[4]{};    // x = spanY, y = activeLightCount, z = giScale, w = adaptedExposure
    float sh9[9 * 4]{};               // 9 * vec4(rgb, 0)
    float lights[8 * 12]{};           // 8 lights * 3 vec4(posRange, dirSpot, colorInt)
    float colorGrade[4]{};            // totalExposure, contrast, saturation, invGamma
    float wiperParams[4]{};           // wiperAngleRad, dropletIntensity, isSubmerged, snowIntensity
};
static_assert(sizeof(LightingPbrUboData) == 200 * sizeof(float), "LightingPbrUboData must be 200 floats");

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
    static constexpr GLuint kLightingPbrUboBinding = 1;
    static constexpr int kPerFrameUboFloats = 28;

    static std::string buildVertexSource(int32_t featureMask);
    static std::string buildFragmentSource(int32_t featureMask);

    void precacheAll();
    void precacheBootFrame1();
    void precacheCoreFrame1();
    bool prewarmOneSecondary();
    GLuint getIfCompiled(int32_t featureMask) const;
    GLuint getOrCompile(int32_t featureMask);
    void updatePerFrameUbo(const float* viewProj16,
                           float sunX, float sunY, float sunZ, float simTimeSec,
                           float fogR, float fogG, float fogB, float fogDensity,
                           float camOffX, float camOffY, float camOffZ, float passIndex);
    void updateLightingPbrUbo(const LightingPbrUboData& data);
    void release();

private:
    std::unordered_map<int32_t, GLuint> programs_;
    std::vector<int32_t> secondaryPrewarmQueue_;
    GLuint perFrameUboId_ = 0;
    GLuint lightingPbrUboId_ = 0;
    float uboScratch_[kPerFrameUboFloats]{};

    void ensureUniformBuffers();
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
    void drawSingle() const;
    void release();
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
    float airPressureBar = 9.2f;
    bool absActive = false;
    int32_t retarderStage = 0;
    bool parkingBrake = false;
    float engineRpm = 600.0f;
    int32_t currentGear = 1;
    bool needsTowRecovery = false;
    float engineHealth = 1.0f;
};

class GwtsNativeEngine {
public:
    GwtsNativeEngine();
    ~GwtsNativeEngine();

    void beginAsyncWorldInit(int64_t totalRamMb, std::vector<uint8_t> demBytes);
    bool hasStartedAsyncWorldInit() const { return worldInitStarted_.load(std::memory_order_acquire); }
    void onSurfaceCreated(const std::string& gpuRendererName, int64_t totalRamMb,
                          const uint8_t* demData = nullptr, size_t demSize = 0);
    void onSurfaceChanged(int32_t width, int32_t height);
    void onDrawFrame(float thermalHeadroom);
    void onHostPause();
    void onHostResume();

    bool pushInput(int32_t type, double arg0, double arg1, double arg2, int32_t intArg);
    NativeTelemetrySnapshot readTelemetry() const;

    void stageSplashRgba(std::vector<uint8_t> rgba, int32_t w, int32_t h);
    void stageFontAtlasRgba(std::vector<uint8_t> rgba, int32_t w, int32_t h, const float* advances96, int32_t advCount);
    void stageCareerJson(std::string json);
    void stageAuthState(bool signedIn, std::string uid, std::string displayName, bool hasSave);
    std::string snapshotCareerJson() const;
    std::string pollCareerAction();

    const ContinentalTerrainWorld& world() const { return world_; }

private:
    static constexpr int32_t kMaxResidentGpuCells = 12;
    static constexpr double kMaxRoamSpeedMps = 38.0;

    std::atomic<bool> worldInitStarted_{false};
    std::atomic<bool> worldInitDone_{false};
    bool worldPostInitApplied_ = false;
    std::thread worldInitThread_;
    RichMeshData farContinentCpuMesh_;
    bool farContinentUploaded_ = false;
    int32_t gpuWarmupStage_ = 0;
    int64_t totalRamMb_ = 6144;

    struct CellGpuBundle {
        int64_t cellKey = -1;
        double cellOriginX = 0.0;
        double cellOriginZ = 0.0;
        NativeGpuMesh terrainMesh, waterMesh, roadMesh, railMesh, structMesh, airportMesh, seaportMesh;
        NativeGpuMesh buildingMesh, foliageMesh, powerGridMesh, furnitureMesh, interactiveMesh, decalMesh;
        bool hasTerrain = false, hasWater = false, hasRoad = false, hasRail = false;
        bool hasStruct = false, hasAirport = false, hasSeaport = false;
        bool hasBuilding = false, hasFoliage = false, hasPowerGrid = false;
        bool hasFurniture = false, hasInteractive = false, hasDecal = false;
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

    // Phase 03: Physically based lighting, GI, Weather, Mirrors & Hydrology FX
    WorldClock worldClock_;
    WeatherPreset weatherPreset_ = WeatherPreset::CLEAR;
    SkyAtmosphereLut skyLut_;
    CloudLayerSystem cloudLayer_;
    CascadedShadowMap shadowCsm_;
    PostColorParams postColorParams_;
    AutoExposureController autoExposure_;
    SkyBounceGiSystem skyBounceGi_;
    ClusteredLightSystem lightCluster_;
    WeatherEngine weatherEngine_;
    WetnessAndWiperSystem wetnessFx_;
    SideMirrorRenderer sideMirrorRenderer_;
    WaterfallAndUnderwaterFx waterfallFx_;

    // Phase 04: European Urban City, Foliage Wind, Power Grid, Street Furniture, Props & Road Decals
    UrbanBuilder urbanBuilder_;
    FoliageSystem foliageSystem_;
    PowerGridSystem powerGrid_;
    StreetFurnitureSystem streetFurniture_;
    InteractivePropsSystem interactiveProps_;
    DecalSystem decalSystem_;

    // Phase 05: Chaos-grade 6-DOF Rigid Body, Suspension, Pacejka Tire, Powertrain, Braking, Buoyancy & Crosswind
    RigidBody playerBody_{};
    VehicleSuspensionSystem playerSuspension_;
    PowertrainProfile playerPowertrainProf_{};
    PowertrainState playerPowertrain_{};
    BrakeSystemState playerBrakes_{};
    HydroProfile playerHydroProf_{};
    HydroState playerHydro_{};
    VehicleDamageState playerDamage_{};
    CrosswindSample playerCrosswind_{};
    bool crosswindsEnabled_ = true;
    float simWheelDust_ = 0.0f;
    float simWheelSnowSpray_ = 0.0f;
    double lastGoodRoadX_ = GwtsCareerSystem::kHqSpawnX;
    double lastGoodRoadZ_ = GwtsCareerSystem::kHqSpawnZ;
    bool playerPhysicsInitialized_ = false;

    // Phase 06: Multi-Modal Fleet Controllers, Door Animator, Climb-In Transition & ETS2 InputMapper
    FleetVehicleClass activeVehicleClass_ = FleetVehicleClass::SEMI_TRUCK;
    VehicleDoorAnimator doorAnimator_;
    VehicleEntryExitController entryExit_;
    InputMapper inputMapper_;
    RawInputFrame rawInput_{};
    MappedControlOutput mappedInput_{};
    double latestTiltRollRad_ = 0.0;
    ScaniaTruckController truckCtrl_;
    DeliveryVanController vanCtrl_;
    ExecutiveCarController carCtrl_;
    CityBusController busCtrl_;
    TourerMotoController motoCtrl_;
    FreightTrainController trainCtrl_;
    FerryShipController ferryCtrl_;
    RegionalPlaneController planeCtrl_;
    RigidBody shipCarryBackupTruck_{};
    bool shipCarryingTruck_ = false;

    // Pure C++ OpenSL ES Audio & Phase 07 Character / IK / Living Crowd Systems
    GwtsAudioEngine audioEngine_;
    CharacterSkinRig playerSkinRig_;
    std::array<CharacterSkinRig, 4> crowdSkinRigs_{};
    GwtsPlayerMover playerMover_;
    HumanBonePoseOverride playerPoseOverride_{};
    GwtsHandIK handIk_;
    GwtsInteractionRaycaster interactionRay_;
    std::vector<WorldInteractableCandidate> interactCandidates_;
    InteractionRayResult currentInteractTarget_{};
    GwtsWalkaroundSystem walkaround_;
    GwtsPedestrianMassSystem pedMass_;
    GwtsCrowdScheduler crowdScheduler_;
    CrowdScheduleSnapshot crowdSnapshot_{};
    std::vector<VisibleAiDriverInstance> visibleAiDrivers_;
    MovingPlatformTracker movingPlatform_;
    GwtsFootstepTracker footstepTracker_;
    bool pedCrowdInitialized_ = false;
    bool sprintToggled_ = false;
    bool interactBtnHeld_ = false;
    int32_t interactBtnPtrId_ = -1;
    double playerFuelLevel01_ = 0.78;
    int32_t prevAudioGear_ = 1;
    bool prevAudioOnFoot_ = false;

    // Phase 08: Mass-Scale Autonomous World Simulation (Traffic, Intersections, Trains, Ferries, Airplanes, Law, Cranes, Watchdog)
    TrafficMassSoA trafficMass_;
    TrafficIdmSolver trafficIdm_;
    TrafficOvertakeSolver trafficOvertake_;
    IntersectionController intersections_;
    RailSchedulerSystem railScheduler_;
    MaritimeSchedulerSystem maritimeScheduler_;
    AirTrafficSystem airTraffic_;
    TrafficLawSystem trafficLaw_;
    TerminalMachinerySystem terminalMachinery_;
    TrafficWatchdogSystem trafficWatchdog_;
    TrafficEnvCurveOutput trafficEnvCurve_{};
    bool phase08Initialized_ = false;
    float trafficDensitySetting_ = 1.0f; // Adjustable via Settings Tab 2 (0.50 .. 1.50)
    int32_t prevCrossingBellCount_ = 0;
    int32_t prevRadarShutterCount_ = 0;
    int32_t prevAiHornCount_ = 0;
    int32_t prevShipHornCount_ = 0;
    int32_t prevTrainHornCount_ = 0;
    int32_t attachedFerryVesselId_ = -1;
    double prevAttachedFerryX_ = 0.0;
    double prevAttachedFerryZ_ = 0.0;
    double prevAttachedFerryYaw_ = 0.0;

    // Road-following GPS Route Cache
    std::vector<std::array<double, 2>> cachedRoutePts_;
    double cachedRouteDistM_ = 0.0;
    double cachedRouteStartX_ = -99999.0;
    double cachedRouteStartZ_ = -99999.0;
    double cachedRouteDestX_ = -99999.0;
    double cachedRouteDestZ_ = -99999.0;
    bool cachedRouteValid_ = false;

    float dynamicPropsRefreshTimer_ = 0.0f;
    size_t lastSkidCount_ = 0;
    double prevSkidX_ = GwtsCareerSystem::kHqSpawnX;
    double prevSkidZ_ = GwtsCareerSystem::kHqSpawnZ;
    bool prevSkidValid_ = false;
    double prevSpeedMps_ = 0.0;
    float simWindDirX_ = 0.85f;
    float simWindDirZ_ = 0.52f;
    float simWindSpeed_ = 1.6f;

    std::array<InstanceBatcher, 4> nearBatchers_{
        InstanceBatcher(1024), InstanceBatcher(1024), InstanceBatcher(1024), InstanceBatcher(1024)
    };
    std::array<InstanceBatcher, 4> farBatchers_{
        InstanceBatcher(1024), InstanceBatcher(1024), InstanceBatcher(1024), InstanceBatcher(1024)
    };
    std::array<NativeGpuMesh, 4> propMeshes_{};
    NativeGpuMesh playerRigMesh_;
    NativeGpuMesh driverRigMesh_;
    NativeGpuMesh pedLod1Mesh_;
    NativeGpuMesh aiDriverMesh_;
    NativeGpuMesh fuelHoseMesh_;
    NativeGpuMesh wheelMesh_;
    NativeGpuMesh bayMarkerMesh_;
    NativeGpuMesh showroomHouseMesh_;
    NativeGpuMesh aiTrainLocoMesh_;
    NativeGpuMesh aiTrainCarMesh_;
    NativeGpuMesh aiSedanMesh_;
    NativeGpuMesh aiTruckMesh_;
    NativeGpuMesh aiBusMesh_;
    NativeGpuMesh aiMotoMesh_;
    NativeGpuMesh aiFerryShipMesh_;
    NativeGpuMesh aiCargoShipMesh_;
    NativeGpuMesh aiBargeMesh_;
    NativeGpuMesh aiAirlinerMesh_;
    NativeGpuMesh aiContainerBoxMesh_;
    NativeGpuMesh aiCraneFrameMesh_;
    NativeGpuMesh aiSpeedCamMesh_;
    NativeGpuMesh aiSignalLampMesh_;
    NativeGpuMesh fullscreenQuadMesh_;
    NativeGpuMesh farContinentMesh_;
    std::array<CellGpuBundle, kMaxResidentGpuCells> cellBundles_{};

    ContinentalTerrainWorld world_{false};
    WorldPartitionManager worldPartition_{9, 128};
    std::vector<MeshletCluster> worldProps_;
    TrainDynamicsSystem ambientTrain_{};
    bool ambientTrainInitialized_ = false;
    GwtsCareerSystem career_{};
    CareerHudRects careerHudRects_{};
    FleetVehicleClass showroomPreviewClass_ = FleetVehicleClass::SEMI_TRUCK;

    NativeLockFreeInputRing inputRing_;
    mutable std::atomic<int> activeTelemetryIdx_{0};
    NativeTelemetrySnapshot telemetryBuffers_[2]{};

    // Frame timing & P50/P95/P99 profiler ring
    std::array<float, 120> frameTimesMs_{};
    int frameTimeCursor_ = 0;
    int frameTimeCount_ = 0;

    // Game & camera runtime state
    double targetX_ = GwtsCareerSystem::kHqSpawnX;
    double targetY_ = 14.0;
    double targetZ_ = GwtsCareerSystem::kHqSpawnZ;
    double moveStrafe_ = 0.0;
    double moveForward_ = 0.0;
    double speedMps_ = 0.0;
    bool playerHasInteracted_ = false;
    double orbitYawRad_ = 0.68;
    double orbitPitchRad_ = 0.26;
    double orbitDistM_ = 28.0;
    double playerYawRad_ = 0.0;
    int32_t viewportWidth_ = 2400;
    int32_t viewportHeight_ = 1080;
    float displayDensity_ = 2.75f;
    float safeLeft_ = 0.0f;
    float safeTop_ = 0.0f;
    float safeRight_ = 0.0f;
    float safeBottom_ = 0.0f;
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
    bool headlightsOn_ = true;
    bool highBeamOn_ = false;
    int32_t drivingCamView_ = 0; // 0=C1 CHASE, 1=C2 FAR, 2=C3 CABIN, 3=C4 BUMPER, 4=C5 HOOD, 5=C6 QUARTER
    int32_t onFootCamView_ = 0;  // 0=P1 3RD, 1=P2 1ST, 2=P3 WIDE
    bool engineIgnitionOn_ = true;
    bool engineStarterCranking_ = false;
    float engineCrankTimer_ = 0.0f;
    TransmissionMode preferredTransMode_ = TransmissionMode::REAL_AUTO;
    std::vector<int32_t> gpsSegScratch_;

    GLint locPostSceneTex_ = -1;
    GLint locSkyRight_ = -1, locSkyUp_ = -1, locSkyFwd_ = -1;
    GLint locFarModel_ = -1, locTerrainModel_ = -1, locRoadModel_ = -1, locWaterModel_ = -1;
    GLint locShadowModel_ = -1, locShadowInstVP_ = -1, locShadowMeshVP_ = -1;
    GLint locFoliageModel_ = -1, locWindParams_ = -1, locDecalModel_ = -1;
    GLint locShadowFoliageModel_ = -1, locShadowFoliageVP_ = -1, locShadowFoliageWind_ = -1;
    GLint locMirrorTex_ = -1, locMirrorRect_ = -1;
    GLint locSlateViewport_ = -1;
    GLint locSlateFontTex_ = -1;
    std::string gpuLabel_ = "Native C++20 Mali-G57 60FPS";

    NativeSlateBatcher slateBatcher_;
    SlateHudLayout hudLayout_;

    bool touchStickActive_ = false;
    int32_t touchStickPointerId_ = -1;
    float touchStickOriginX_ = 240.0f;
    float touchStickOriginY_ = 820.0f;
    float touchStickKnobX_ = 240.0f;
    float touchStickKnobY_ = 820.0f;

    bool touchOrbitActive_ = false;
    int32_t touchOrbitPointerId_ = -1;
    float touchLastOrbitX_ = 0.0f;
    float touchLastOrbitY_ = 0.0f;
    float touchOrbitStartX_ = 0.0f;
    float touchOrbitStartY_ = 0.0f;
    bool touchOrbitDragged_ = false;
    double manualOrbitCooldownSec_ = 0.0;

    bool turnLeftHeld_ = false;
    int32_t turnLeftPtrId_ = -1;
    bool turnRightHeld_ = false;
    int32_t turnRightPtrId_ = -1;
    bool accelPedalHeld_ = false;
    int32_t accelPedalPtrId_ = -1;
    bool brakePedalHeld_ = false;
    int32_t brakePedalPtrId_ = -1;

    bool showNativeProfiler_ = false;
    bool showNativeFastTravel_ = false;
    bool showNativeEnvPanel_ = false;
    bool showNativeSettings_ = false;
    bool showDevToolbarInHud_ = false;
    int32_t settingsTab_ = 0; // 0=CTRL, 1=GFX, 2=WORLD, 3=CLOUD
    bool confirmResetArmed_ = false;
    CareerScreenMode europeMapReturnMode_ = CareerScreenMode::HOME_HUB;

    mutable std::mutex careerSyncMutex_;
    std::vector<uint8_t> pendingSplashRgba_;
    int32_t pendingSplashW_ = 0;
    int32_t pendingSplashH_ = 0;
    bool hasPendingSplash_ = false;
    std::vector<uint8_t> pendingFontAtlasRgba_;
    int32_t pendingFontAtlasW_ = 0;
    int32_t pendingFontAtlasH_ = 0;
    std::array<float, 96> pendingFontAdvance_{};
    bool hasPendingFontAtlas_ = false;
    std::string pendingCareerJson_;
    bool hasPendingCareerJson_ = false;
    bool pendingAuthDirty_ = false;
    bool pendingSignedIn_ = false;
    bool pendingHasSave_ = false;
    std::string pendingUid_;
    std::string pendingDisplayName_;
    std::string cachedCareerJson_;
    std::deque<std::string> outgoingCareerActions_;

    void buildPropUnitMeshes();
    void rebuildPlayerVehicleMesh(FleetVehicleClass cls);
    void switchFleetClass(FleetVehicleClass cls, bool repositionToHubIfNeeded = true);
    void refreshHudLayout();
    void updateActiveCellsAndUpload(double camX, double camZ, int64_t frameStamp, int maxUploads);
    void buildAndUploadCell(CellGpuBundle& bundle, int cx, int cz, int64_t key, int64_t frameStamp);
    void refreshCenterCellDynamicMeshes(double camX, double camZ, bool refreshInteractives, bool refreshDecals);
    void bindSceneLightingTextures();
    void updateLightingAndEnvironment(double dtSec, double camX, double camY, double camZ,
                                      const EphemerisState& ephem, const HeightFogProfile& fogProf,
                                      const UnderwaterAbyssState& uwState);
    void renderShadowCsmPass(int32_t* outStats);
    void renderMirrorCapturePass(double camX, double camY, double camZ,
                                 const EphemerisState& ephem, const HeightFogProfile& fogProf,
                                 int32_t* outStats);
    void renderWingMirrorOverlays();
    void renderFarPass(int32_t* outStats);
    void renderNearPass(int64_t frameStamp, float offX, float offY, float offZ, int32_t* outStats);
    double computeDesiredVehicleMassKg() const;
    void syncVehicleMassAndSuspension();
    void initPlayerPhysicsAt(double x, double groundY, double z, double yawRad);
    void recoverSubmergedPlayerVehicle();
    void stepPlayerPhysics(double dtSec);
    void buildPlayerRigModelMatrix(float offX, float offY, float offZ, float out16[16]) const;
    void buildWheelModelMatrix(const WheelSpec& sp, const WheelState& ws, float offX, float offY, float offZ, float out16[16]) const;
    static void buildWorldYawPitchModelMatrix(double wx, double wy, double wz, double yawRad, double pitchRad,
                                              float offX, float offY, float offZ, float out16[16]);
    void evaluateGroundedProps(float projY);
    void handleTouchDown(int32_t pointerId, float x, float y);
    void handleTouchMove(int32_t pointerId, float x, float y);
    void handleTouchUp(int32_t pointerId, float x, float y);
    bool handleSettingsPanelTouch(float x, float y);
    void renderSettingsModalOverlay();
    void renderCockpitCabinOverlay();
    void renderHudSpeedTachCluster();
    void renderHudGpsMiniMap();
    void renderNativeSlateHud();
    void enqueueCareerAction(const std::string& action);
    void enqueueCareerSave();
    void refreshCareerJsonCache();
    void spawnInWorldAtCity(int32_t cityIdx, FleetVehicleClass cls);
    void syncShowroomIndexToClass(FleetVehicleClass cls);
    void publishTelemetry(float physMs, float cullMs, float renderCpuMs, float streamMs, float totalMs, int32_t draws, int32_t tris);
    static const char* resolveRegionName(double x, double z, bool inTunnel, bool onBridge);
    static const char* fleetClassShortName(FleetVehicleClass cls);
};

} // namespace gwts
