# GWTS (Grand World Transit Simulator) — Master Engine & World Architecture Plan

## 0. Executive Summary, Hardware Target & Strict Execution Protocol

### 0.1 Target Hardware & Performance Contract
- **Primary Baseline Device:** Xiaomi Redmi Note 14 (4G: Helio G99 Ultra, Mali-G57 MC2, 6 GB LPDDR4X; 5G: Dimensity 7025 Ultra, IMG BXM-8-256, 6 GB+ RAM; 1080×2400 120 Hz AMOLED).
- **Selectable Frame Rate Profiles:**
  - **30 FPS (Battery / Cool Profile):** `33.33 ms` frame budget, `540p–720p` render resolution (`0.50x–0.67x`), ultra-low thermal footprint for multi-hour hauls.
  - **60 FPS (Default Performance on Redmi Note 14 4G / Mali-G57 MC2):** `16.67 ms` frame budget using `0.75x–0.90x` dynamic render scale and TBDR single-pass forward shading.
  - **120 FPS (Flagship GPU Tier):** `8.33 ms` frame budget for high-tier Adreno 7xx / Immortalis / Xclipse GPUs with full high-refresh panel pacing.
- **Memory & Draw-Call Budgets:** `<= 650 MB` active PSS RAM, `<= 400` GPU draw calls per frame, `<= 350k` visible triangles in near-view, zero per-frame heap allocations in the simulation hot loop.
- **World Scale:** Continuous **20 km × 20 km (400 km²)** European multi-biome landmass with motorways, cities, farms, forests, 2,800 m snow-capped Alpine peaks, waterfalls, rivers, `-250 m` deep ocean abyss, tunnels, bridges, ports, airports, and grounded railways.
- **Time Scale:** Real-world continuous ephemeris compressed to **1 real hour = 24 in-game hours** (1:24 scale, configurable for long-haul realism).

### 0.2 Hybrid Engine Architecture & Runtime Pipeline
- **Native C++20 Engine Core (`app/src/main/cpp/*.cpp` -> `libgwts_engine.so` via Android NDK r27c + CMake 3.22.1 + OpenGL ES 3.0):** Fixed-timestep loop (`EngineLoop`), double-precision `FloatingOrigin`, `SpatialGrid` two-level DDA + raycast kernel, `VirtualGeoEvaluator` (`zeux/meshoptimizer` normal-cone + Gribb-Hartmann 6-plane frustum culling), `ContinentalTerrainWorld`, `HydrologySystem`, `RoadNetwork`, `RailNetwork`, `TunnelAndBridgeManager`, `NativeShaderCache` (`sebh/UnrealEngineSkyAtmosphere` Hillaire Rayleigh/Mie + Filament TBDR ACES + Beer-Lambert `SingleLayerWater`), and `GwtsNativeEngine` GLES 3.0 TBDR RHI.
- **Data-Driven Asset & Scripting Layer (`glTF 2.0 / .glb + KTX2 + .gwtmeshlet + JSON/Binary Registry`):** Replaces all primitive boxes with real-world meshes and PBR textures exported from Fab.com / Quixel Megascans / Poly Haven.
- **Android Shell & Playable Game HUD (`Kotlin + Jetpack Compose + ViewModel + StateFlow + GLSurfaceView`):** Strictly manages Android lifecycle, EGL surface hosting (`GwtsRenderer` -> JNI `GwtsNativeEngine`), landscape orientation lock, virtual analog roam thumbstick, compass pill, collapsible Fast Travel / FPS Settings drawers, and opt-in telemetry overlay (not an editor).
- **Lock-Free Native JNI Bridge:** Lock-free SPSC `NativeLockFreeInputRing` (`Compose/Touch -> JNI -> C++ Engine`) and double-buffered `NativeTelemetrySnapshot` (`C++ Engine -> JNI -> Compose`) ensuring zero UI-thread blocking or GC stutter.

### 0.3 Mobile-First Upgraded Rendering Architecture (Dual-Camera + GWTS-VirtualGeo v2 + GWTS-SkyBounce GI v2)
- **Camera-Relative Floating Origin:** World coordinates stored in `double` (`f64`) across 20×20 km; rebases every frame relative to active camera eye in `float` (`f32`) to eliminate vertex wobble.
- **Dual-Camera Depth Partitioning:**
  - **Near High-Fidelity Camera (`0.12 m – 550 m`):** Renders cockpit interior, animated character, active vehicle, nearby traffic, detailed curbs, road markings, pedestrians, waterfalls, and close foliage in a single TBDR forward pass with Cascaded Shadows.
  - **Far Environment Camera (`480 m – 25,000 m`):** Renders distant 2,800 m Alpine mountain silhouettes, regional highways, HLOD city blocks, wind-farm/pylon horizons, maritime ships, and atmospheric scattering—clearing only depth between passes so distant 20 km vistas never consume mobile fragment overdraw or cause Z-fighting.
- **GWTS-VirtualGeo v2 (Mobile-Nanite Upgrade):**
  - Engineered explicitly to avoid UE5 Nanite's 64-bit atomic Visibility Buffer that breaks Mali TBDR on-chip tile memory and blows LPDDR4X memory bandwidth.
  - Offline **64-triangle cluster/meshlet builder** with backface normal cones -> **CPU cache-linear + GPU-instanced Hi-Z / frustum culling** -> **single-pass TBDR native hardware rasterization** + **dithered screen-door geomorph transitions** + **8-angle octahedral impostors** (`<= 400` draw calls, `~40%` less LPDDR4X bandwidth, native support for wind-animated foliage and skinned characters).
  - **4-Tier Cluster Ring:** Ring 0 (`0–65 m`, full clusters + colliders), Ring 1 (`65–260 m`, decimated clusters + geomorph), Ring 2 (`260–950 m`, instanced meshlet batches), Ring 3 (`950 m–20 km`, merged HLODs & 8-angle octahedral impostors).
- **GWTS-SkyBounce GI v2 (Mobile-Lumen Upgrade):**
  - Engineered explicitly to avoid UE5 Lumen's costly SDF raytracing and temporal ghosting on mobile GPUs.
  - Combines **analytic Sky-LUT SH9 sky/ground bounce** + **sparse 3D per-cell tunnel/urban irradiance probe volumes** + **precomputed Bent-Normal Horizon AO** + **parallax-corrected specular IBL** (`< 0.3 ms` GPU, zero raytrace noise, zero temporal ghosting).

### 0.4 Anti-Hallucination & One-Phase-Per-Prompt Execution Protocol
1. **Strictly One Phase Per Prompt:** Never implement multiple phases in a single prompt. Work begins on Phase `N+1` ONLY after Phase `N` is 100% ticked `[x]`.
2. **Evidence-Based Ticking Only:** A task `- [ ]` may be changed to `- [x]` ONLY after the code compiles cleanly, unit/physics tests pass, and zero placeholder stubs remain for that task.
3. **Mandatory End-of-Turn Gate Report:** After each phase prompt, report: (a) Tasks ticked `[x]`, (b) Tasks still `[ ]` with exact blockers, (c) Build & test command outputs, and (d) Explicit `READY FOR NEXT PHASE: YES / NO`. If `NO`, user replies `"continue"` before advancing.

---

## Phase 01: Core Engine Foundation, TBDR RHI, GWTS-VirtualGeo v2 Culling & 30/60/120 FPS Pacing
**Phase Goal:** Establish the deterministic fixed-timestep engine loop, `f64->f32` floating-origin math, World Partition 20×20 km cell streamer, TBDR single-pass Dual-Camera RHI, GWTS-VirtualGeo v2 meshlet/cluster culling, runtime 30/60/120 FPS switcher, and lock-free UI bridge before rendering ground or world geometry.
**Dependencies:** None (Project Bootstrap).

- [x] **Task 01.01 — Native C++20 Engine Core Loop & Fixed-Timestep Accumulator**
  - **Objective:** Build the deterministic C++ engine loop separating 60/120 Hz simulation ticks from variable display rendering.
  - **UE5.8 Reference:** `FEngineLoop` / `FTickTaskManager` fixed physics substepping.
  - **Module Targets:** `app/src/main/cpp/gwts_math.hpp`, `app/src/main/cpp/gwts_math.cpp` (`EngineLoop`).
  - **Data & Math:** `std::chrono::steady_clock` delta clamping (`dt <= 0.05s`), accumulator substepping (`fixedDt = 1.0/60.0`), interpolation alpha `[0..1]`.
  - **Runtime Invariant:** Physics state never advances faster than real time on lag spikes; render transforms interpolate smoothly between `prevState` and `currState`.
  - **Performance Budget:** Engine tick overhead `< 0.2 ms` per frame in C++ (`-O3`).
  - **Asset/Data Spec:** `EngineLoop::configure(targetHz, maxSubsteps=4)`.
  - **Edge Cases:** App pause/resume (`onHostPause`/`onHostResume`) cleanly freezes accumulator without catch-up bursts.
  - **Mobile Constraint:** Zero heap allocations inside `tickWallClock` and `step` hot loops.
  - **Verification:** Native C++ test suite + `task01_01_fixedTimestepDeterministicOver1000IrregularFrames` verify `1000` irregular frames produce deterministic output within `1e-5`.

- [x] **Task 01.02 — Double-Precision (`f64`) World Coordinates & Camera-Relative (`f32`) Rebasing**
  - **Objective:** Eliminate floating-point vertex jitter anywhere inside the 20,000 m × 20,000 m Europe map.
  - **UE5.8 Reference:** Large World Coordinates (LWC) `FVector` (`double`) to relative GPU `float3`.
  - **Module Targets:** `app/src/main/cpp/gwts_math.hpp`, `app/src/main/cpp/gwts_math.cpp` (`Vec3d`, `TransformD`, `FloatingOrigin`, `Mat4f`).
  - **Data & Math:** `Vec3d { double x, y, z; }`, `TransformD`, `FloatingOrigin::toRenderSpace()`, and stack-allocated column-major `Mat4f`.
  - **Runtime Invariant:** All world transforms, splines, and physics bodies compute in `f64` and subtract `cameraWorldPos` before uploading `MVP` matrices.
  - **Performance Budget:** Zero measurable overhead (`< 0.05 ms` for 2,000 active transforms).
  - **Asset/Data Spec:** World bounds `[-10000.0, +10000.0]` meters on X/Z, `[-250.0, +3500.0]` on Y.
  - **Edge Cases:** Smooth origin tile snapping when camera crosses `256 m` tile thresholds without visual pop.
  - **Mobile Constraint:** Keeps all GLSL vertex math in `highp float` cleanly within 24-bit mantissa precision.
  - **Verification:** Native C++ test + `task01_02_floatingOriginRebasingPrecisionAtWorldEdges` at `(9850.123, 120.5, -9910.456)` confirm `< 0.0001 m` error.

- [x] **Task 01.03 — Stack/Pool Memory Reuse for Zero-Stutter Native Runtime**
  - **Objective:** Eliminate dynamic heap fragmentation and GC stalls during high-speed highway driving.
  - **UE5.8 Reference:** `FMallocBinned` / linear frame scratch arena (`FMemStack`).
  - **Module Targets:** `app/src/main/cpp/gwts_rhi_gles3.hpp` (pre-allocated fixed GPU cell slots & batch arrays), `gwts/core/MemoryPools.kt`.
  - **Data & Math:** Pre-allocated `std::array<CellGpuBundle, 12>`, pre-sized `InstanceBatcher` float buffers, and 16-byte aligned `FloatFrameArena` + `SlotPool`.
  - **Runtime Invariant:** Zero heap allocations inside C++ `onDrawFrame()` and simulation loops.
  - **Performance Budget:** Peak native+JVM PSS `<= 220 MB` on 6 GB baseline devices (`RamTier`).
  - **Asset/Data Spec:** `RamTier` (`4GB`, `6GB`, `8GB+`) scaling active cell & prop budgets.
  - **Edge Cases:** Slot exhaustion triggers graceful LRU eviction of oldest `lastUsedFrame` cell bundle rather than stalling.
  - **Mobile Constraint:** Respects Redmi Note 14 4G 6 GB LPDDR4X RAM ceiling.
  - **Verification:** Native C++ LRU/ring checks + `task01_03_arenaAndSlotPoolZeroStutter` verify zero-allocation frame reuse.

- [x] **Task 01.04 — World Partition 20×20 km Grid & Async Cell Streaming Manager**
  - **Objective:** Stream terrain, roads, buildings, and props dynamically across 1,600 cells (`500 m × 500 m` each).
  - **UE5.8 Reference:** `UWorldPartition` Grid + Streaming Source around active player/vehicle.
  - **Module Targets:** `app/src/main/cpp/gwts_world.hpp`, `app/src/main/cpp/gwts_world.cpp` (`WorldPartitionManager`), `app/src/main/cpp/gwts_rhi_gles3.cpp` (`updateActiveCellsAndUpload`).
  - **Data & Math:** `40 × 40` spatial cell grid (`key = (cz << 16) | cx`), amortized GPU upload cap (`2/frame` normal, `9/frame` on teleport barrier), ring states (`UNLOADED`, `HLOD`, `FULL`).
  - **Runtime Invariant:** Active player cell + immediate 3×3 neighborhood (`1.5 km × 1.5 km`) always resident in `FULL` before physics step.
  - **Performance Budget:** Amortized upload budget `< 2.0 ms/frame`.
  - **Asset/Data Spec:** `.gwtcell` compatible quantized height+biome streaming per `500 m` cell.
  - **Edge Cases:** Fast travel invokes `teleportAndBarrier()` to mount the 3×3 neighborhood immediately.
  - **Mobile Constraint:** Caps resident GPU cells to `12` LRU slots and CPU partition slots to `9 Full + 40 HLOD` on 6 GB devices.
  - **Verification:** Native C++ fly-through + `task01_04_worldPartitionDiagonalFlyThroughBoundedCells` sweep `-9900 -> +9900` confirming `0` missing floor cells.

- [x] **Task 01.05 — Native C++ OpenGL ES 3.0 TBDR Forward RHI, `glInvalidateFramebuffer` & Dual-Camera Frame Graph**
  - **Objective:** Implement a native C++ TBDR RHI supporting Dual-Camera Near/Far passes without VisBuffer 64-bit atomic round-trips that stall Mali GPUs.
  - **UE5.8 / Open-Source Reference:** UE Mobile TBDR Forward + Google `Filament` RenderGraph (`glInvalidateFramebuffer`) + Dual-Camera depth partitioning.
  - **Module Targets:** `app/src/main/cpp/gwts_rhi_gles3.hpp`, `app/src/main/cpp/gwts_rhi_gles3.cpp` (`NativeTbdrOffscreenTarget`, `DualCameraMatrices`), `gwts/render/GwtsRenderer.kt`.
  - **Data & Math:** Explicit pass DAG: `OffscreenHDR(SkyDome[Hillaire] -> FarCamera[480m..25km] -> DepthClear -> NearCamera[0.12m..550m]) -> glInvalidateFramebuffer(GL_DEPTH_ATTACHMENT) -> PostACES -> Compose HUD`.
  - **Runtime Invariant:** Far and Near cameras share exact `FloatingOrigin` orientation with zero seam gaps and no VisBuffer atomic memory writebacks.
  - **Performance Budget:** `glInvalidateFramebuffer` discards transient offscreen depth/stencil in tile SRAM, saving ~35% LPDDR4X bandwidth on Mali-G57 MC2.
  - **Asset/Data Spec:** Offscreen HDR-ready FBO (`RGBA8` + `DEPTH_COMPONENT24` RBO) + dynamic resolution scaling viewport (`0.50x..1.00x`).
  - **Edge Cases:** EGL context loss on Android backgrounding cleanly releases and rebuilds native GL FBOs/VAOs/UBOs.
  - **Mobile Constraint:** Strictly avoids multi-pass deferred G-buffer and atomic 64-bit Visibility Buffers incompatible with Mali TBDR tile SRAM.
  - **Verification:** Native C++ Dual-Camera + `task01_05_dualCameraMatricesAndTbdrPassDagValid` pass cleanly; device APK builds and links `libgwts_engine.so`.

- [x] **Task 01.06 — Native Shader PSO Cache, PerFrameUBO & Researched SkyAtmosphere Scattering**
  - **Objective:** Precompile and cache all GLSL ES 3.00 shaders at surface init with zero variable redefinitions and physically researched atmospheric sky scattering.
  - **UE5.8 / Open-Source Reference:** `USkyAtmosphereComponent` / `sebh/UnrealEngineSkyAtmosphere` (Hillaire 2020 Rayleigh + Cornette-Shanks Mie + Ozone + Cirrus FBM).
  - **Module Targets:** `app/src/main/cpp/gwts_rhi_gles3.cpp` (`NativeShaderCache`).
  - **Data & Math:** Shared `PerFrameUBO` (`std140`, binding 0), Rayleigh phase `3/(16pi)*(1+cos^2)`, Cornette-Shanks Mie `g=0.76`, ACES filmic curve (`acesFilm`), and analytic sun/cirrus dome.
  - **Runtime Invariant:** Zero GLSL compile errors or symbol redefinitions across all 9 shader permutations.
  - **Performance Budget:** Single UBO update per camera pass; boot-time shader precache avoids runtime hitching.
  - **Asset/Data Spec:** GLSL ES 3.00 vertex & fragment permutations (`SKY_DOME`, `TERRAIN_TRIPLANAR`, `SINGLE_LAYER_WATER`, `ROAD_OR_RAIL`, `INSTANCING`, `POST_ACES_BLIT`).
  - **Edge Cases:** Context recreation clears and recompiles shader cache cleanly without stale GL handles.
  - **Mobile Constraint:** Compact ALU budget (`<= 42` ops/pixel on baseline shaders) for Mali-G57 MC2.
  - **Verification:** `task01_06_shaderPermutationsContainValidGles300Headers` & `task02_12` variable-uniqueness audit confirm zero GLSL redefinitions across all masks.

- [x] **Task 01.07 — GWTS-VirtualGeo v2: 64-Tri Meshlet Normal-Cone & Gribb-Hartmann Frustum Culling (`meshoptimizer`-inspired)**
  - **Objective:** Implement mobile-Nanite replacement (**GWTS-VirtualGeo v2**) in C++ with 6-plane Gribb-Hartmann frustum sphere culling, `zeux/meshoptimizer` backface normal-cone culling, ±8% LOD hysteresis, Bayer geomorph dithering, and octahedral impostor batching.
  - **UE5.8 / Open-Source Reference:** `zeux/meshoptimizer` (`clusterlod.h` normal cone formula) + Gribb-Hartmann frustum extraction + single-pass hardware instancing.
  - **Module Targets:** `app/src/main/cpp/gwts_virtual_geo.hpp`, `app/src/main/cpp/gwts_virtual_geo.cpp` (`VirtualGeoEvaluator`, `InstanceBatcher`).
  - **Data & Math:** 6-plane Gribb-Hartmann extraction from `viewProj`, sphere-plane test `dot(plane, center) + radius < 0`, backface cone `dot(clusterCenter - cam, coneAxis) >= coneCutoff * dist + boundRadius`, screen-height ±8% hysteresis, 24-float packed instance buffer.
  - **Runtime Invariant:** Off-frustum and back-facing clusters reject in C++ before GPU submission; `frustumCulledCount` and `coneCulledCount` publish live to telemetry.
  - **Performance Budget:** `< 1.0 ms` C++ evaluation for 5,000+ clusters; `<= 400` GPU draw calls per frame.
  - **Asset/Data Spec:** Packed 24-float stride (`mat4` + `rgba` + `vec4(morphFactor, impostorAtlasIdx, octAngleX, octAngleY)`).
  - **Edge Cases:** Double-sided/foliage clusters bypass backface cone rejection while still honoring frustum & horizon bounds.
  - **Mobile Constraint:** Rejects sub-pixel clusters (`< 1.5 px`) before draw call submission.
  - **Verification:** Native C++ benchmark verifies 5,000 clusters `< 1.0 ms`, Gribb-Hartmann frustum rejection, backface cone accuracy, hysteresis, and 8 octahedral sectors.

- [x] **Task 01.08 — Lock-Free Native JNI Input Ring & Double-Buffered Telemetry Bridge**
  - **Objective:** Connect Compose game HUD & multi-touch gestures to the C++ render thread lock-free without mutexes or per-frame JNI allocations.
  - **UE5.8 Reference:** `GameThread <-> RenderThread` command ring & Enhanced Input action mapping.
  - **Module Targets:** `app/src/main/cpp/gwts_jni.cpp`, `app/src/main/cpp/gwts_rhi_gles3.hpp` (`NativeLockFreeInputRing`), `gwts/bridge/GwtsNativeEngine.kt`, `gwts/bridge/EngineBridge.kt`.
  - **Data & Math:** `std::atomic` SPSC power-of-2 ring buffer (`ORBIT_DELTA`, `ZOOM_DELTA`, `MOVE_INPUT`, `TELEPORT`, `TOGGLE_PAUSE`, `SET_CAMERA_PASS_MODE`, `SET_TARGET_FPS_MODE`) + `std::atomic` double-buffered `NativeTelemetrySnapshot`.
  - **Runtime Invariant:** UI thread never blocks waiting for C++ GL/physics thread; native simulation thread drains input zero-alloc.
  - **Performance Budget:** `< 0.03 ms` per frame.
  - **Asset/Data Spec:** Pre-allocated JNI transfer arrays (`FloatArray(14)`, `DoubleArray(3)`, `IntArray(18)`).
  - **Edge Cases:** Safe `isNativeLoaded` guard prevents host JVM/Robolectric tests from crashing on `System.loadLibrary`.
  - **Mobile Constraint:** Zero lock contention between Compose UI and `GLThread`.
  - **Verification:** `task01_08_lockFreeInputRing10000EventsRoundTrip` + native C++ ring test verify 10,000 FIFO events.

- [x] **Task 01.09 — Hardware Tier Auto-Detector, Redmi Note 14 4G (30/60 FPS) Presets & Frame Pacing**
  - **Objective:** Profile Mali-G57 MC2 / IMG BXM / Adreno GPUs at startup, tune 30/60/120 FPS presets, and synchronize `Surface.setFrameRate` with C++ hybrid pacing.
  - **UE5.8 Reference:** Scalability Groups + Android Frame Pacing (`Swappy` / `Surface.setFrameRate`).
  - **Module Targets:** `app/src/main/cpp/gwts_rhi_gles3.cpp` (native hybrid pacer & RAM/GPU tiering), `gwts/core/DeviceProfile.kt`, `gwts/core/FramePacer.kt`.
  - **Data & Math:** GPU/RAM matcher (`Mali-G57 MC2`, 6 GB -> `60 FPS` default `0.72x–0.92x` dynamic scale), `Surface.setFrameRate(hz)`, and C++ `steady_clock` hybrid sleep pacer.
  - **Runtime Invariant:** Frame pacing aligns presentation intervals cleanly to `33.33 ms`, `16.67 ms`, or `8.33 ms`.
  - **Performance Budget:** `< 0.02 ms` pacer overhead.
  - **Asset/Data Spec:** `TargetFpsMode` (`FPS_30`, `FPS_60`, `FPS_120`).
  - **Edge Cases:** Devices on API < 30 without `Surface.setFrameRate` use C++ `steady_clock` hybrid pacer cleanly.
  - **Mobile Constraint:** Reads `PowerManager.getThermalHeadroom()` (API 30+) and passes headroom cleanly into C++ `nativeOnDrawFrame(thermal)`.
  - **Verification:** `task01_09_and_01_12_deviceProfileFramePacerAndThermalProtection` + native C++ tests pass.

- [x] **Task 01.10 — Native C++ Spatial BVH / Hierarchical Grid & Raycast Query Kernel**
  - **Objective:** Provide sub-millisecond raycasts and AABB overlap queries in C++ for terrain, props, buildings, traffic, and interaction.
  - **UE5.8 Reference:** Chaos Spatial Acceleration (`FAABBTree` / `FSpatialAccelerationGrid`).
  - **Module Targets:** `app/src/main/cpp/gwts_spatial.hpp`, `app/src/main/cpp/gwts_spatial.cpp` (`SpatialGrid`).
  - **Data & Math:** Two-level flat vector SoA hash (`64 m` cell buckets) + 2D DDA traversal + slab ray-AABB intersection + inside-AABB `t=0` depenetration.
  - **Runtime Invariant:** Raycasts return deterministic hit point, surface normal, material ID, and collider handle.
  - **Performance Budget:** `1,000` raycasts complete in `< 0.4 ms` total in C++ with zero heap allocations.
  - **Asset/Data Spec:** Collider bitmasks (`TERRAIN`, `ROAD`, `RAIL`, `VEHICLE`, `HUMAN`, `BUILDING`).
  - **Edge Cases:** Rays starting inside a convex volume report immediate `t = 0` depenetration normal safely.
  - **Mobile Constraint:** Flat SoA arrays maximize L1/L2 cache locality on ARMv8 CPUs.
  - **Verification:** Native C++ test + `task01_10_spatialGridRaycast2000CollidersAndInsideOrigin` verify 1,000 random rays vs 2,000 colliders and inside-AABB depenetration.

- [x] **Task 01.11 — Playable Landscape Game HUD, Virtual Roam Thumbstick & Opt-In Frame Profiler**
  - **Objective:** Deliver a clean, responsive **landscape game UI** (not a developer/editor overlay) with interactive analog movement, compass pill, collapsible Fast Travel / Settings, and opt-in P50/P95/P99 telemetry profiler.
  - **UE5.8 Reference:** Gameplay Touch Controls + Opt-In `stat unit` Profiler Overlay.
  - **Module Targets:** `app/src/main/AndroidManifest.xml` (`sensorLandscape`), `app/src/main/java/com/example/MainActivity.kt`, `gwts/ui/GwtsHud.kt`, `gwts/ui/GwtsViewModel.kt`.
  - **Data & Math:** `VirtualRoamThumbstick` emitting normalized `(strafe, forward)` `MOVE_INPUT`, C++ 120-frame ring sorting `P50 / P95 / P99`, camera yaw-relative ground movement clamped to terrain/bridge/tunnel surface.
  - **Runtime Invariant:** App opens in landscape with uncluttered 3D viewport (profiler & drawers hidden by default until tapped); touch drag orbits camera, thumbstick walks/roams across roads/bridges/tunnels/water/terrain.
  - **Performance Budget:** `< 0.03 ms` profiler overhead; `>= 48 dp` Material 3 touch targets respecting `WindowInsets.safeDrawing`.
  - **Asset/Data Spec:** `LocationCompassPill` (`regionName`, compass cardinal/deg, elevation, surface, speed km/h), collapsible `fast_travel_sheet`, `game_settings_card`, and `profiler_overlay_card`.
  - **Edge Cases:** Drag release/cancel on thumbstick guarantees `(0, 0)` stop velocity; safe Robolectric UI fallback.
  - **Mobile Constraint:** Keeps > 85% of landscape viewport unobstructed during active gameplay.
  - **Verification:** `task01_11_profilerPercentileAccuracy` + Robolectric `MainActivity` HUD verification.

- [x] **Task 01.12 — Live Runtime FPS Switcher (30 / 60 / 120 FPS) & Thermal Protection Scaler**
  - **Objective:** Allow instant runtime switching between **30 FPS**, **60 FPS**, and **120 FPS** modes from Settings while automatically protecting the device from thermal throttling in C++.
  - **UE5.8 Reference:** Runtime Scalability & `t.MaxFPS` Dynamic Frame Budget Controller.
  - **Module Targets:** `app/src/main/cpp/gwts_rhi_gles3.cpp`, `gwts/core/FramePacer.kt`, `gwts/core/DeviceProfile.kt`, `gwts/ui/GwtsHud.kt`.
  - **Data & Math:** Native `targetFpsMode_` / `effectiveFpsMode_`, render-scale clamping (`[0.50..0.67]` 30Hz, `[0.72..0.92]` 60Hz, `[0.85..1.00]` 120Hz), and 45-hot / 120-cool frame thermal hysteresis.
  - **Runtime Invariant:** Switching FPS mode updates C++ pacer, dynamic scaler, `Surface.setFrameRate`, and HUD seamlessly without EGL context teardown.
  - **Performance Budget:** `< 0.01 ms` mode switch overhead.
  - **Asset/Data Spec:** `SET_TARGET_FPS_MODE` event bridged lock-free into C++ `GwtsNativeEngine`.
  - **Edge Cases:** Under `thermalHeadroom >= 0.95`, thermal scaler steps down FPS tier cleanly and restores once cooled (`<= 0.80`).
  - **Mobile Constraint:** Protects Redmi Note 14 4G Helio G99 / Mali-G57 MC2 during sustained sessions.
  - **Verification:** `task01_09_and_01_12_deviceProfileFramePacerAndThermalProtection` + native C++ thermal tests pass.

**Phase 01 Exit Gate:**
- [x] All Tasks `01.01`–`01.12` implemented in **Native C++20 (`libgwts_engine.so`) + Compose Game Shell**, compiled, and verified `[x]`.
- [x] TBDR Dual-Camera + Hillaire SkyAtmosphere + `meshoptimizer` VirtualGeo v2 culling + 30/60/120 FPS runtime switcher compile & verify cleanly.
- [x] **Phase 01 Complete Status:** `[x] COMPLETE` -> Move to Phase 02 ONLY when `12/12` tasks pass.

---

## Phase 02: Real-World Ground, 20×20 km Alpine Mesh Terrain, Connected Hydrology, Abyss & Grounded Rails
**Phase Goal:** Build the entire real-world ground foundation in **Native C++20**—a 20×20 km European continent terrain with snow-capped 2,800 m Alpine mountains, true 3D Mesh Terrain cutouts for tunnels/bridges, 100% terrain-carved connected hydrology (streams -> waterfalls -> rivers -> lakes -> coastal surf -> `-250 m` ocean abyss), > 180 km highways, grounded railways, prop/building collision clearances (zero buildings on roads/rails/water), and `SampleGroundSurface()`.
**Dependencies:** Phase 01 Complete `[x]`.

- [x] **Task 02.01 — Native C++ 20×20 km Multi-Biome Continental Terrain & 2,800 m Snow-Capped Alps**
  - **Objective:** Author a realistic 20,000 m × 20,000 m European terrain in C++ spanning coastal harbor, river basin, farmlands, metro plain, and multi-peak snow-capped Alpine mountain ranges up to `2,800 m`.
  - **UE5.8 Reference:** UE5.8 **Mesh Terrain** & `ALandscape` multi-biome composition.
  - **Module Targets:** `app/src/main/cpp/gwts_world.hpp`, `app/src/main/cpp/gwts_world.cpp` (`ContinentalTerrainWorld`).
  - **Data & Math:** Multi-octave ridged multifractal (`WorldNoise::ridgedFbm`) + Gaussian Alpine massifs (`2,700–2,800 m`) + deterministic biome splatting + `int16` quantized terrain cell packages (`quantScaleY = (maxY - minY)/65534`).
  - **Runtime Invariant:** Height function `sampleTerrainHeight(x, z)` in C++ is 100% identical between GPU terrain mesh generation and ground physics collision.
  - **Performance Budget:** C++ terrain cell generation `< 0.5 ms` amortized (`10 m` high-detail vertex spacing); far terrain ring renders 20 km vistas in 1 draw call.
  - **Asset/Data Spec:** Pre-quantized `int16` height arrays streamed per `500 m` cell.
  - **Edge Cases:** Coastal sea level locked at `Y = 0.0 m`; ocean abyss plunges smoothly to `-250.0 m` offshore.
  - **Mobile Constraint:** `int16` height encoding + indexed `10 m` per-cell tessellation saves ~50% terrain RAM.
  - **Verification:** Native C++ test + `task02_01` sample 10,000 points verifying `[-250, 2800]` bounds, `< 0.05 m` `int16` fidelity, and `2,600–2,800 m` Alpine peaks.

- [x] **Task 02.02 — True 3D Mesh Terrain Cutouts for 1.2 km Alpine Tunnel & Underpasses**
  - **Objective:** Support real-world drive-through Alpine tunnels in C++ without 2.5D heightfield blocking.
  - **UE5.8 Reference:** UE5.8 **Mesh Terrain** 3D overhangs & `LandscapeVisibilityMask` tunnel apertures.
  - **Module Targets:** `app/src/main/cpp/gwts_world.cpp` (`TunnelAndBridgeManager::shouldCutTerrainAt`, `buildStructuralMeshes`).
  - **Data & Math:** `TunnelVolume` `(4600..5800, z=6200, width=14 m, height=6.8 m)` punching quad cutouts around both portals + building CCW concrete arch lining, road floor, and entrance wingwalls anchored into slope.
  - **Runtime Invariant:** `sampleGroundSurface()` switches seamlessly onto `CONCRETE` tunnel deck while `900 m+` Alpine mountain ridge remains solid overhead.
  - **Performance Budget:** Portal cutout rejects blocked terrain quads at cell build time (`0 ms` runtime overhead).
  - **Asset/Data Spec:** Concrete portal headwalls, inner arch barrel, and flat tunnel deck.
  - **Edge Cases:** Both `x=4605` (west) and `x=5795` (east) portals open cleanly without blocking terrain quads.
  - **Mobile Constraint:** Portal triangles cull strictly against cell bounds with zero overdraw.
  - **Verification:** Native C++ test + `task02_02` step across `x = 4600..5800` verifying continuous `CONCRETE` tunnel floor contact and `> 900 m` overhead mountain ridge.

- [x] **Task 02.03 — Continuous > 180 km European Highway, City Grid & Rural Road Graph**
  - **Objective:** Generate a complete 20×20 km C++ road network connecting Metro, Seaport, Airport, Farmland, Alpine Gateway, and Alpine High Pass with realistic asphalt lanes, curbs, and switchbacks.
  - **UE5.8 Reference:** UE `ULandscapeSplinesComponent` & PCG Road Graph.
  - **Module Targets:** `app/src/main/cpp/gwts_world.cpp` (`RoadNetwork`).
  - **Data & Math:** Smooth Hermite/polyline `RoadSegment` graph (`> 180 lane-km`, 6 connected hubs, `maxGrade <= 8%`, multi-lane divided motorways `21 m` wide, city avenues `15 m`, Alpine passes & dirt roads `10–12 m`).
  - **Runtime Invariant:** All 6 hubs connect cleanly with `G1` grade transitions; road meshes emit verified CCW `+Y` upward normals.
  - **Performance Budget:** Single spatial road mesh batch per `500 m` cell (`1` draw call/cell).
  - **Asset/Data Spec:** Dual-scale procedural asphalt grain + dashed/solid centerlines + median barrier + stone curbs + roadside guardrails + compacted gravel shoulders.
  - **Edge Cases:** Bridge segments (`isBridge = true`) suppress terrain carving underneath so valley floor/river stays open.
  - **Mobile Constraint:** Merges asphalt, markings, shoulders, curbs, and guardrails per cell to minimize draw calls.
  - **Verification:** Native C++ test + `task02_03` verify `> 180 lane-km`, `100%` hub connectivity, `<= 8%` max grade, and CCW `+Y` triangle winding.

- [x] **Task 02.04 — Anti-Climb Roadbed Carving, Embankments & Zero Terrain Protrusions**
  - **Objective:** Ensure C++ height evaluation cleanly embeds road prisms into hills—never protruding through asphalt or floating mid-air.
  - **UE5.8 Reference:** `LandscapeSpline` Flatten-to-Terrain + Embankment Deformer.
  - **Module Targets:** `app/src/main/cpp/gwts_world.cpp` (`ContinentalTerrainWorld::sampleTerrainHeight` + `RoadNetwork::sampleRoadAt`).
  - **Data & Math:** Cell-bucketed distance check `d_road(x, z)` carving terrain `<= roadDeckY - 0.04 m` inside prism and smoothstep-blending embankments across `halfWidth + 8 m`.
  - **Runtime Invariant:** Zero terrain vertices poke above paved road decks outside bridge/tunnel spans; sloped gravel embankment skirts seal edges down `2.5 m`.
  - **Performance Budget:** Pre-evaluated during `500 m` cell generation; `0 ms` runtime deformer cost.
  - **Asset/Data Spec:** Embankment gravel skirts, raised stone curbs, and W-beam guardrails.
  - **Edge Cases:** Airport runway & Seaport quay zones apply independent flat-grade masks cleanly.
  - **Mobile Constraint:** Uses O(1) cell road segment buckets instead of scanning all segments per vertex.
  - **Verification:** Native C++ audit + `task02_04` verify zero terrain protrusions across all non-bridge road segments.

- [x] **Task 02.05 — Structural Bridges, River Viaduct & Grounded Pier Columns**
  - **Objective:** Span rivers, valleys, and rail corridors with structural concrete viaducts whose piers embed into the riverbed/ground below.
  - **UE5.8 Reference:** Spline-Deformed Structural Bridge Modules with Grounded Piers.
  - **Module Targets:** `app/src/main/cpp/gwts_world.cpp` (`TunnelAndBridgeManager`).
  - **Data & Math:** 5 bridges (`River Viaduct` at `Y=48 m`, coastal/valley/rail bridges) with CCW concrete decks, box-girder undersides, parapets, and piers extending down to `sampleTerrainHeight(px, pz) - 2.5 m`.
  - **Runtime Invariant:** Every bridge pier embeds solids into terrain/riverbed (`0` floating piers), and `sampleGroundSurface(..., refY)` cleanly disambiguates bridge deck vs valley/river water underneath.
  - **Performance Budget:** Combined into `1` structural batch per owning cell (without duplicating into non-overlapping neighbors).
  - **Asset/Data Spec:** Concrete deck slab, parapet safety walls, box girder spine, and pier columns.
  - **Edge Cases:** Passing underneath `River Viaduct` at `refY = 27 m` resolves river water (`26 m`), while driving on deck (`refY = 50 m`) resolves `48 m` deck.
  - **Mobile Constraint:** Emits bridge geometry strictly in owning spatial bounds.
  - **Verification:** Native C++ test + `task02_05` verify grounded piers, CCW `+Y` normals, and `refY` deck vs river disambiguation.

- [x] **Task 02.06 — Strictly Grounded > 25 km Railway Network & Flush Level Crossings**
  - **Objective:** Build a 25+ km standard-gauge (1,435 mm) European railway in C++ anchored on granite ballast embankments with level crossings.
  - **UE5.8 Reference:** Spline Track Generator with Grounded Ballast Skirt.
  - **Module Targets:** `app/src/main/cpp/gwts_world.cpp` (`RailNetwork`).
  - **Data & Math:** Continuous rail spline (`> 25 km`, `maxGrade <= 2.5%`), ballast embankment anchored `-1.2 m` below `groundY`, steel railheads `+0.17 m`, and flush level crossings where roads intersect.
  - **Runtime Invariant:** `|ballastBaseY - groundY| < 0.05 m` everywhere outside bridges—rails never hover in mid-air.
  - **Performance Budget:** Merged ballast + steel rail ribbons (`1` draw call per rail cell).
  - **Asset/Data Spec:** Crushed granite ballast trapezoid + 1,435 mm dual steel rails + timber sleepers/ties.
  - **Edge Cases:** River rail viaduct span (`isBridge=true`) lifts cleanly above river valley on trestle decks.
  - **Mobile Constraint:** Batched ribbon geometry keeps rail triangle budget under 1,500 tris/cell.
  - **Verification:** Native C++ audit + `task02_06` verify `>= 25 km`, `<= 2.5%` grade, `< 0.05 m` ballast grounding, and CCW normals.

- [x] **Task 02.07 — Multi-Layer Triplanar Cliff & Furrow PBR Terrain Shading**
  - **Objective:** Replace flat terrain colors with procedural multi-layer soil, grass, stratified granite cliff triplanar mapping, farmland furrows, sand beaches, and snowline.
  - **UE5.8 Reference:** UE Landscape Layer Blend + Triplanar World-Aligned Cliff Shader.
  - **Module Targets:** `app/src/main/cpp/gwts_rhi_gles3.cpp` (`TERRAIN_TRIPLANAR`).
  - **Data & Math:** 3-octave macro/micro `fbmTerrain`, triplanar `triXY` + `triZY` cliff strata (`slopeRock`), `snowMask` modulated by elevation & slope normal, coastal sand, deep abyss darkening, and farmland furrow modulation.
  - **Runtime Invariant:** Steep mountain cliffs display crisp triplanar rock strata with zero UV stretching.
  - **Performance Budget:** Single-pass GLES 3.00 fragment shader (`< 2.0 ms` on Mali-G57 MC2).
  - **Asset/Data Spec:** Integrated procedural triplanar PBR shader inside `NativeShaderCache`.
  - **Edge Cases:** Snow caps accumulate gently on horizontal ledges above `1,660 m` while shedding naturally off vertical rock walls.
  - **Mobile Constraint:** Zero extra texture sample stalls; uses fast ALU hash/noise triplanar evaluation.
  - **Verification:** `task02_07_terrainTriplanarShaderFeatures` + native shader compilation verify `triXY`, `triZY`, `slopeRock`, `snowMask` with zero compile errors.

- [x] **Task 02.08 — 100% Terrain-Carved Connected Hydrology: Streams, Waterfalls, Rivers, Lakes & Surf**
  - **Objective:** Carve an unbroken, monotonically descending European water network in C++ from Alpine snowmelt (`2,150 m`) down cliff waterfall & plunge pool to river, lake, estuary, and ocean (`0.0 m`).
  - **UE5.8 / Open-Source Reference:** UE5.8 `WaterBrushManager` + Filament `SingleLayerWater` Beer-Lambert shader.
  - **Module Targets:** `app/src/main/cpp/gwts_world.cpp` (`HydrologySystem`), `app/src/main/cpp/gwts_rhi_gles3.cpp` (`SINGLE_LAYER_WATER`).
  - **Data & Math:** Strictly descending spline DAG (`waterY[i] >= waterY[i+1]`), explicit channel carving guaranteeing `riverbedY < waterY < bankY` on left & right banks, plus dual-wave vertex displacement, Fresnel reflection, and shoreline foam.
  - **Runtime Invariant:** Water NEVER floats above dry terrain banks anywhere across the 20×20 km continent.
  - **Performance Budget:** `< 1.0 ms` single-pass transparent water shading.
  - **Asset/Data Spec:** Waterfall chute foam mask + plunge pool + coastal ocean surface tiles.
  - **Edge Cases:** Bridges clear river water by `>= 6 m`.
  - **Mobile Constraint:** Analytical `depthM = waterY - seabedY` stored per vertex in `vColor.w` avoids expensive depth-copy passes on TBDR Mali GPUs.
  - **Verification:** Native C++ hydrology audit + `task02_08` assert `riverbedY < waterY` and `bankY >= waterY` across every segment.

- [x] **Task 02.09 — Regional Airport (2.2 km Runway) & West Seaport Maritime Quay**
  - **Objective:** Build a precision flat-graded 2,200 m airport runway (`-3500..-1300`) and `+2.40 m` Seaport quay overlooking a `>= 14 m` deep harbor channel in C++.
  - **UE5.8 Reference:** Graded Transportation Hubs integrated into World Partition terrain.
  - **Module Targets:** `app/src/main/cpp/gwts_world.cpp` (`HubAirport`, `HubSeaport`).
  - **Data & Math:** Exact runway pad mask (`AIRPORT_ELEVATION_Y = 18.0 m`, variance `< 1 mm`), Seaport quay plateau (`QUAY_Y = 2.4 m`) shielded from coastal sea carving, plus CCW runway markings, taxiways, and Ro-Ro ferry ramps.
  - **Runtime Invariant:** Runway remains flat within `< 1 mm` along all `2,200 m`; harbor shipping channel depth `>= 14 m` at `(-6600, -50)`.
  - **Performance Budget:** Hub visuals render inside their enclosing `500 m` cell bundles.
  - **Asset/Data Spec:** Threshold stripes, centerline markings, terminal apron, quay deck, and concrete Ro-Ro ramp.
  - **Edge Cases:** Seaport quay retains solid terrain foundation at `+2.40 m` adjacent to the `-16 m` harbor basin.
  - **Mobile Constraint:** Zero per-vertex overhead outside hub bounding boxes.
  - **Verification:** Native C++ test + `task02_09` confirm `< 1 mm` runway variance, `+2.40 m` quay elevation, and `>= 14 m` channel depth.

- [x] **Task 02.10 — Native `sampleGroundSurface()` Multi-Layer Query & Zero-Overlap Building Placement**
  - **Objective:** Provide a single zero-alloc C++ ground-truth query (`sampleGroundSurface`) and enforce **zero buildings or props overlapping roads, rails, water, bridges, tunnels, or airport pads**.
  - **UE5.8 Reference:** Chaos Collision Channel Trace (`ECC_WorldStatic`) + PCG Exclusion Masks.
  - **Module Targets:** `app/src/main/cpp/gwts_world.cpp` (`ContinentalTerrainWorld::sampleGroundSurface`, `isClearForPropPlacement`, `populateGroundedWorldProps`).
  - **Data & Math:** `sampleGroundSurface(x, z, refY, layerMask, outHit)` resolving `tunnel deck -> bridge deck -> roadbed -> railbed -> water/seabed -> terrain`; `isClearForPropPlacement` checks 5 footprint points (`center` + 4 AABB corners) against roads (`dist < 20 m`), rails (`dist < 10 m`), water (`depth > 0.01 m`), airport, bridges, and tunnels before embedding foundations (`-0.25 m` to `-0.85 m`).
  - **Runtime Invariant:** **Zero buildings or trees ever spawn on roads, rails, or rivers**, and 100% of props sit firmly embedded in solid ground.
  - **Performance Budget:** `< 0.001 ms` per C++ query; `populateGroundedWorldProps()` runs once at engine boot.
  - **Asset/Data Spec:** 14-surface `SurfaceType` enum (`ASPHALT_DRY`..`SEABED`).
  - **Edge Cases:** Stacked bridge decks resolve cleanly via `refY` vertical proximity.
  - **Mobile Constraint:** Zero allocations during per-frame roam/physics ground queries.
  - **Verification:** Native C++ audit (`50,000` ground queries + full footprint overlap scan across every spawned prop) verifies `0` road/rail/water overlaps and `0` floating foundations.

- [x] **Task 02.11 — Ground-Snapped Voronoi Farmland Plots, Urban Skyscrapers & Forest Clusters**
  - **Objective:** Populate open European countryside, Metro city blocks, and Alpine foothills in C++ with contoured farmland furrows, barns, city towers, and conifer trees.
  - **UE5.8 Reference:** UE PCG Biome Spawner conformed to terrain & urban setback grids.
  - **Module Targets:** `app/src/main/cpp/gwts_world.cpp` (`FarmlandGenerator`, `populateGroundedWorldProps`).
  - **Data & Math:** Deterministic Voronoi farmland plots (`WHEAT`, `BARLEY`, `PLOWED_SOIL`, `PASTURE`), urban tower grid inside setback-cleared city blocks (filtering out all roads & avenues via `isClearForPropPlacement`), and slope-embedded `-0.35 m..-0.85 m` foundations.
  - **Runtime Invariant:** Every skyscraper, barn, warehouse, and pine tree sits flush on terrain with zero overlap onto any carriageway.
  - **Performance Budget:** All props feed `VirtualGeoEvaluator` -> `InstanceBatcher` (`4` GPU draw calls total for towers/barns/conifers/boxes!).
  - **Asset/Data Spec:** Procedural tower facade windows (`TERRAIN`/`INSTANCING` shaders), pitched-roof barns, multi-tier conifers.
  - **Edge Cases:** Sloped hills embed tower/barn bases by extra `-0.85 m` so downhill corners never hover.
  - **Mobile Constraint:** 4 instanced `glDrawElementsInstanced` calls render hundreds of buildings & trees across 20 km.
  - **Verification:** Native C++ test + `task02_11` confirm 4 Voronoi crop types, `> 250` grounded props, and `0` road/rail/water overlaps.

- [x] **Task 02.12 — Ocean Abyss Seabed (`-250 m` Trench), Beer-Lambert Absorption & Breaking Surf**
  - **Objective:** Model a sculpted continental shelf dropping to a `-250 m` deep ocean abyss trench in C++, with physical Beer-Lambert water absorption, animated coastal breaking surf, and underwater seabed collision.
  - **UE5.8 Reference:** Underwater Terrain Heightfield + Filament `SingleLayerWater` Absorption.
  - **Module Targets:** `app/src/main/cpp/gwts_world.cpp`, `app/src/main/cpp/gwts_rhi_gles3.cpp` (`SINGLE_LAYER_WATER`).
  - **Data & Math:** Smooth shelf transition (`0 m -> -35 m` offshore lanes -> `-250 m` trench beyond `x < -6400`), `exp(-depthM * vec3(0.28, 0.09, 0.045))` Beer-Lambert turquoise-to-indigo attenuation, and `shoreFoam` breaking surf in `[0.05..2.1 m]`.
  - **Runtime Invariant:** `sampleGroundSurface()` returns exact `SEABED` floor (`-250 m`) when `refY` is submerged so vehicles/objects never fall through into void.
  - **Performance Budget:** Single-pass GLSL ES 3.00 water shader (`< 0.1 ms` extra cost for Beer-Lambert + surf).
  - **Asset/Data Spec:** Coastal sand shelf, abyssal silt darkening, and surf foam wave crests.
  - **Edge Cases:** Harbor channel (`x = -6600, z = -50`) preserves `>= 14 m` navigable depth.
  - **Mobile Constraint:** Zero extra full-scene depth pre-passes on TBDR mobile GPUs.
  - **Verification:** Native C++ bathymetry test + `task02_12` verify `-250 m` trench, `SEABED` collision, Beer-Lambert transmittance, and zero GLSL redefinitions.

**Phase 02 Exit Gate:**
- [x] All Tasks `02.01`–`02.12` implemented in **Native C++20 (`libgwts_engine.so`)**, compiled, and verified `[x]`.
- [x] Automated validator confirms `0` buildings on roads/rails/water, `0` floating rails, `0` floating water, `0` floating bridges/props, `2,800 m` snow peaks, and `-250 m` ocean abyss seabed collision.
- [x] **Phase 02 Complete Status:** `[x] COMPLETE` -> Move to Phase 03 ONLY when `12/12` tasks pass.

---

## Phase 02: Real-World Ground, 20×20 km Alpine Mesh Terrain, Connected Hydrology, Abyss & Grounded Rails
**Phase Goal:** Build the real-world ground foundation first—a 20×20 km European continent terrain with snow-capped 2,800 m Alpine mountains, true 3D Mesh Terrain cutouts for tunnels/bridges, 100% terrain-carved connected hydrology (streams -> waterfalls -> rivers -> lakes -> coastal surf -> `-250 m` ocean abyss), multi-lane highways, grounded railways, and `SampleGroundSurface()`.
**Dependencies:** Phase 01 Complete `[x]`.

- [x] **Task 02.01 — 20×20 km Multi-Biome Continental Terrain & 2,800 m Snow-Capped Alpine Mountain Ranges**
  - **Objective:** Author a realistic 20,000 m × 20,000 m European terrain spanning coastal harbor, river basin, farmlands, metro plain, and multi-peak snow-capped Alpine mountain ranges up to `2,800 m`.
  - **UE5.8 Reference:** UE5.8 **Mesh Terrain** & Landscape multi-biome composition.
  - **Module Targets:** `gwts/world/TerrainHeightfield.kt`, `gwts/world/TerrainGenerator.kt`.
  - **Data & Math:** Multi-octave ridged multifractal + hydraulic erosion + deterministic biome masks (`Coast`, `Plains`, `Forest`, `Metro`, `Alpine`), glacial mountain passes (`1,100–2,100 m`), jagged rock cliff faces (`slope > 42°`), and permanent snowline above `1,850 m` up to `2,800 m` summits.
  - **Runtime Invariant:** Height function `H(x, z)` is deterministic and synchronized identically between GPU mesh & physics solver.
  - **Performance Budget:** Terrain chunk generation/load `< 1.2 ms` amortized; terrain render `< 1.8 ms` via GWTS-VirtualGeo v2 terrain clusters.
  - **Asset/Data Spec:** Pre-baked 16-bit height tiles + biome splatmap (`R:Grass, G:Soil, B:Rock, A:Snow/Sand`) streamed per `500 m` cell.
  - **Edge Cases:** Coastal sea level locked strictly at `Y = 0.0 m`; ocean abyss plunges cleanly to `-250.0 m` offshore.
  - **Mobile Constraint:** Terrain vertex buffers quantized to `int16` local cell heights to cut terrain VRAM by 50%.
  - **Verification:** Height consistency test sampling 10,000 `(x, z)` points verifies `|PhysicsHeight - RenderVertexHeight| < 0.002 m` and confirms multi-peak Alpine summits reaching `2,600–2,800 m`.

- [x] **Task 02.02 — True 3D Mesh Terrain Cutouts for Mountain Tunnels & Underpasses**
  - **Objective:** Support real-world drive-through Alpine tunnels and stacked highway underpasses without 2.5D heightfield blocking.
  - **UE5.8 Reference:** UE5.8 **Mesh Terrain** 3D overhangs & tunnel apertures.
  - **Module Targets:** `gwts/world/MeshTerrainCutout.kt`, `gwts/world/TunnelBuilder.kt`.
  - **Data & Math:** Explicit boolean portal volumes (`TunnelVolume`) punching clean arch openings in terrain mesh triangles + concrete lining inner-shell mesh + portal walls.
  - **Runtime Invariant:** When inside a `TunnelVolume`, ground query switches cleanly to the tunnel deck floor and overhead mountain roof remains solid above.
  - **Performance Budget:** Max `4` active tunnel portal volumes per cell; zero extra overdraw outside tunnel portal frustum.
  - **Asset/Data Spec:** Modular concrete tunnel arch segments, emergency bay niches, ventilation fans, and sodium/LED ceiling fixtures.
  - **Edge Cases:** Entering/exiting tunnel portals smoothly transitions ambient GWTS-SkyBounce GI v2 occlusion without snapping.
  - **Mobile Constraint:** Portal stencil/depth mask prevents exterior terrain surface from drawing across tunnel mouth.
  - **Verification:** Automated vehicle drive-through across 1.2 km Alpine tunnel verifies `0` terrain collisions and continuous roadbed contact.

- [x] **Task 02.03 — Continuous Multi-Lane European Highway, Interchange & City Road Graph**
  - **Objective:** Replace single-loop roads with a true 20×20 km continental network (E50/M1 motorways, cloverleaf interchanges, roundabouts, city grid, Alpine switchbacks, rural dirt roads, port docks, airstrip).
  - **UE5.8 Reference:** Landscape Splines & PCG Road Network Graph.
  - **Module Targets:** `gwts/world/RoadNetwork.kt`.
  - **Data & Math:** Directed weighted spline graph (`RoadNode`, `RoadSegment` cubic Hermite/Clothoid splines, lane count `1..4` per direction, shoulder width, speed limit, surface flag `ASPHALT / DIRT`).
  - **Runtime Invariant:** Every junction, roundabout, and highway ramp shares exact endpoint tangents and elevations (`G1` continuity, zero sudden steps or climbs).
  - **Performance Budget:** Total network `> 180 km` of drivable lanes stored in `< 12 MB` spatial spline index.
  - **Asset/Data Spec:** Procedural + authored `.gwtroads` graph exported with lane centerlines for AI traffic and SatNav routing.
  - **Edge Cases:** Multi-way intersections generate non-overlapping asphalt aprons with crisp crosswalks and stop lines.
  - **Mobile Constraint:** Road segments tessellate adaptively (`4 m` near/curves, `24 m` straight far) to save vertex throughput.
  - **Verification:** Graph topology validator verifies `100%` road connectivity between all 6 European hub cities, ports, and depots, with max grade `<= 8%`.

- [x] **Task 02.04 — Anti-Climb Roadbed Carving, Superelevation & Curb/Guardrail Meshes**
  - **Objective:** Ensure terrain smoothly conforms to road embankments—never poking through asphalt, climbing weirdly, or leaving floating edges.
  - **UE5.8 Reference:** Landscape Spline Flatten-to-Terrain + Roadbed Embankment Deformer.
  - **Module Targets:** `gwts/world/RoadbedCarver.kt`, `gwts/world/RoadMeshBuilder.kt`.
  - **Data & Math:** Signed distance field `d_road(x, z)` blending terrain `H(x, z)` within `halfWidth + shoulder + 6 m` embankment skirt; banked superelevation `roll(s)` on high-speed curves.
  - **Runtime Invariant:** Terrain vertices inside road prism sit strictly `<= roadDeckY - 0.03 m`; shoulder gravel skirts seal every roadside gap.
  - **Performance Budget:** Roadbed carving pre-baked per `500 m` cell tile so runtime cost is `0 ms`.
  - **Asset/Data Spec:** Real-world PBR textures: worn asphalt with tire-track roughness variation, dashed/solid European road markings, raised stone curbs, steel W-beam guardrails.
  - **Edge Cases:** Stacked bridge/overpass decks explicitly disable terrain carving underneath so valley floor stays intact.
  - **Mobile Constraint:** Decal/atlas UVs pack asphalt, markings, and curb wear into 1 shared texture set per road tier.
  - **Verification:** Automated grid scan across all 180 km of roads verifies `0` terrain protrusion points above road deck.

- [x] **Task 02.05 — Structural Bridges, Highway Viaducts & Coastal Causeways**
  - **Objective:** Span rivers, valleys, and rail corridors with authentic structural cable-stayed, steel-arch, and concrete girder bridges.
  - **UE5.8 Reference:** Spline-Deformed Structural Mesh Modules with Pier Grounding.
  - **Module Targets:** `gwts/world/BridgeBuilder.kt`.
  - **Data & Math:** Bridge span spline (`BridgeDeck`) with expansion joints, concrete box-girder underside, piers raycasted down to riverbed/valley rock (`pierBaseY = H(x,z) - 2.0 m`).
  - **Runtime Invariant:** Every bridge pier embeds solidly into the riverbed/ground (zero floating columns), and deck surface registers in `CollisionLayer.ROAD`.
  - **Performance Budget:** Instanced pier/railing/cable segments limit a 600 m cable-stayed bridge to `<= 8` draw calls.
  - **Asset/Data Spec:** PBR concrete, weathered steel truss, bridge expansion joints, suspension cables, and maritime clearance lights.
  - **Edge Cases:** Bridge approach ramps match roadbed elevation and tangent within `< 1 mm`.
  - **Mobile Constraint:** Underside structural details cull cleanly beyond `350 m` via GWTS-VirtualGeo v2 clusters.
  - **Verification:** Raycast check beneath every bridge pier confirms `100%` ground intersection; drive-over test confirms smooth transition.

- [x] **Task 02.06 — Strictly Grounded Continental Railway Network & Level Crossings**
  - **Objective:** Build a 25+ km standard-gauge (1,435 mm) European railway with ballast embankments, wooden/concrete sleepers, steel I-rails, switches, and flush road crossings.
  - **UE5.8 Reference:** Spline Track Generator with Grounded Ballast Skirt.
  - **Module Targets:** `gwts/world/RailNetwork.kt`, `gwts/world/RailMeshBuilder.kt`.
  - **Data & Math:** Smooth rail spline constrained to max `2.5%` grade (`G1` tangent continuity), ballast embankment skirt anchored `-1.2 m` into terrain, railhead height `deckY + 0.17 m`.
  - **Runtime Invariant:** **Rails NEVER fly over terrain or roads**—every meter of track rests flush on terrain ballast, concrete viaducts, or flush rubber/concrete level crossings.
  - **Performance Budget:** Instanced sleeper batches (`600` sleepers/call) + continuous rail ribbon `< 15` draw calls visible.
  - **Asset/Data Spec:** PBR crushed granite ballast, weathered oak/concrete sleepers, shiny railhead steel crown, rusty web, overhead catenary masts, and crossing gates.
  - **Edge Cases:** Road-rail level crossings flatten railhead cleanly into asphalt rubber-panel deck so trucks cross smoothly without bumping.
  - **Mobile Constraint:** Distant rails (`> 250 m`) merge into a single low-poly ballast+track ribbon.
  - **Verification:** Automated audit along 100% of rail spline samples verifies `|ballastBaseY - groundY| < 0.05 m` everywhere outside bridges.

- [x] **Task 02.07 — Real-World Multi-Layer PBR Terrain Materials & Triplanar Cliff Shading**
  - **Objective:** Eliminate flat cartoon ground colors with physically layered soil, grass, rocky cliffs, wet mud, sand, and alpine snow.
  - **UE5.8 Reference:** Landscape Layer Blend + Triplanar World-Aligned Cliff Mapping.
  - **Module Targets:** `gwts/render/shaders/TerrainPbr.kt`, `gwts/world/TerrainMaterial.kt`.
  - **Data & Math:** 4-channel height-lerped splat blending (`heightBlend(w, h)`) + slope-driven triplanar rock projection when `normal.y < 0.65` + macro/micro UV noise to kill tiling.
  - **Runtime Invariant:** Zero stretched UVs on steep mountain passes; smooth organic transitions between asphalt shoulders, gravel, grass, rock, and snow.
  - **Performance Budget:** Single-pass terrain fragment shader `<= 42` ALU ops on Mali-G57 MC2 using packed Texture2DArray.
  - **Asset/Data Spec:** 1024×1024 KTX2 ETC2/ASTC terrain texture arrays sourced from Quixel Megascans / Poly Haven.
  - **Edge Cases:** Rain wetness dynamically darkens albedo porosity and drops ground roughness (`0.85 -> 0.22`) in puddles; snowline blends naturally by elevation & slope.
  - **Mobile Constraint:** Distance fade blends triplanar into single 2D lookup beyond `180 m` to save texture fetch bandwidth.
  - **Verification:** Shader instruction & frame-time test confirms `< 2.2 ms` terrain pass at 1080p.

- [x] **Task 02.08 — 100% Terrain-Carved Connected Hydrology: Streams, Waterfalls, Rivers, Lakes & Coastal Surf**
  - **Objective:** Build an unbroken, physically carved European water network from Alpine snowmelt streams down cliff waterfalls and sloped rivers into shoreline lakes, coastal surf, and the ocean—guaranteeing **water NEVER floats above ground**.
  - **UE5.8 Reference:** UE5.8 **Single Layer Water** + Terrain-Carved River/Waterfall Hydrology Graph.
  - **Module Targets:** `gwts/world/WaterSystem.kt`, `gwts/world/HydrologyCarver.kt`, `gwts/render/shaders/WaterSingleLayer.kt`.
  - **Data & Math:** Monotonically descending hydrology DAG: `Snowmelt Stream (2,200 m)` -> `Cliff Waterfall Chute & Carved Plunge Pool` -> `Sloped Riverbed (strictly riverbedY < waterY < min(leftBankY, rightBankY))` -> `Shoreline Lake Basin` -> `Coastal Surf (Y = 0.0 m)` -> `Deep Ocean Abyss`. Water shader runs 4-wave Gerstner displacement, Beer-Lambert absorption, Schlick Fresnel, and shoreline foam.
  - **Runtime Invariant:** Every single vertex of stream, waterfall, river, lake, and ocean water intersects or sits strictly inside carved terrain banks—**zero floating water ribbons or spilled water hovering in mid-air**.
  - **Performance Budget:** `< 1.1 ms` single-pass water shader on Mali-G57 MC2 without planar reflection re-renders on baseline GPU.
  - **Asset/Data Spec:** Carved rocky waterfall chutes, plunge-pool foam masks, shoreline reed/pebble decals, and dynamic ship wake rings.
  - **Edge Cases:** Bridges clear river water surfaces by `>= 6.0 m`; road culverts channel small mountain streams cleanly underneath roads without flooding asphalt.
  - **Mobile Constraint:** Uses analytical depth difference (`waterY - terrainY`) instead of extra full-scene depth pre-passes where possible.
  - **Verification:** Automated hydrology audit checks 100% of river/stream/lake samples to assert `riverbedY < waterY` and `waterEdgeY <= bankY` with zero floating water errors.

- [x] **Task 02.09 — Airport Runway, Taxiways, Aprons & Maritime Port Docks**
  - **Objective:** Construct a full-scale regional airport (2.2 km paved runway, taxiways, terminal apron, ILS markings) and multimodal ferry/container ports.
  - **UE5.8 Reference:** Authoring flat-graded transportation hubs integrated into World Partition terrain.
  - **Module Targets:** `gwts/world/HubAirport.kt`, `gwts/world/HubSeaport.kt`.
  - **Data & Math:** Precision flat-graded polygon masks (`RunwayPad` 2200 m × 45 m, `PortQuay` at `Y = +2.4 m` above `0 m` sea level) with PAPI/runway edge lighting and Ro-Ro ferry ramps.
  - **Runtime Invariant:** Runway surface variance `< 1 mm` along entire 2.2 km length; Ro-Ro ferry ramp connects harbor apron to ship car-deck seamlessly.
  - **Performance Budget:** Hub geometry streamed strictly via its enclosing World Partition cells (`<= 35` batched draw calls).
  - **Asset/Data Spec:** Runway touchdown markings, rubber skid-mark decals, taxiway centerlines, shipping gantry cranes, and container stacks.
  - **Edge Cases:** Tidal/wave bobbing on docked ferry syncs hinged Ro-Ro ramp angle dynamically to quay apron.
  - **Mobile Constraint:** Airport beacon & runway lights use distance-attenuated additive sprites instead of dynamic point lights.
  - **Verification:** Airplane takeoff roll & truck ferry boarding tests verify zero surface seams or ramp snagging.

- [x] **Task 02.10 — Unified `SampleGroundSurface()` Multi-Layer Height & Material Query**
  - **Objective:** Provide a single authoritative ground-truth query used by vehicles, wheels, pedestrians, buildings, poles, trees, and underwater recovery so **nothing ever hangs or sinks**.
  - **UE5.8 Reference:** Collision Channel Trace (`ECC_WorldStatic` / `ECC_RoadSurface`).
  - **Module Targets:** `gwts/world/GroundQuery.kt`.
  - **Data & Math:** `SampleGroundSurface(x, z, refY, layerMask)` evaluating bridge/tunnel decks nearest `refY`, roadbed, railbed, terrain `H(x,z)`, and ocean seabed (`-250 m`).
  - **Runtime Invariant:** Every spawned prop, building foundation, electric pole, pedestrian foot, and wheel tire queries `SampleGroundSurface()` at placement/tick time.
  - **Performance Budget:** `< 0.002 ms` per query via O(1) bucketed cell lookup.
  - **Asset/Data Spec:** Returns `SurfaceType` enum (`ASPHALT_DRY`, `ASPHALT_WET`, `CONCRETE`, `COBBLESTONE`, `GRAVEL`, `DIRT`, `GRASS`, `SOIL`, `ROCK`, `SNOW`, `BLACK_ICE`, `STEEL_DECK`, `WATER`, `SEABED`) + friction `mu`.
  - **Edge Cases:** Stacked overpass over ground road resolves unambiguously using `refY` vertical proximity (`|hitY - refY|`).
  - **Mobile Constraint:** Zero dynamic allocations; reuses pre-allocated `GroundHit` struct.
  - **Verification:** Placement audit across `50,000` world props/trees/poles/buildings asserts `100%` have `foundationOffset <= 0.0` (embedded, zero floating).

- [x] **Task 02.11 — Ground-Snapped Roadside Fields, Farmland Plots & Rural Culverts**
  - **Objective:** Fill open European countryside between cities with realistic contoured farmland plots, hedgerows, rural dirt tracks, and drainage culverts.
  - **UE5.8 Reference:** PCG Biome Spawner conformed to terrain normal.
  - **Module Targets:** `gwts/world/FarmlandGenerator.kt`, `gwts/world/RuralProps.kt`.
  - **Data & Math:** Voronoi parcel partitioning outside road/city masks assigning crop orientation, plowed furrow normal maps, wooden fences, and hay bales snapped via `SampleGroundSurface()`.
  - **Runtime Invariant:** Fences and stone walls rotate smoothly along local terrain slope so posts never hover off hillsides.
  - **Performance Budget:** Farmland plots baked into terrain splat/albedo + instanced fence/bale batches (`< 12` draw calls/cell).
  - **Asset/Data Spec:** PBR plowed soil, golden wheat/green barley field textures, stone drywalls, and farm barns.
  - **Edge Cases:** Rural dirt tracks merge smoothly onto paved secondary roads with gravel apron decals and culvert pipes over streams.
  - **Mobile Constraint:** Distant crop rows cross-fade smoothly into terrain macro-texture beyond `220 m` to eliminate moiré aliasing.
  - **Verification:** Automated ground-contact check confirms zero floating fence posts or barns across hilly terrain.

- [x] **Task 02.12 — Ocean Abyss Seabed Terrain (`-250 m` Trench), Depth Darkening & Coastal Breaking Surf**
  - **Objective:** Replace flat ocean floor clipping with a sculpted continental shelf plunging into a `-250 m` deep ocean abyss trench, physical Beer-Lambert depth darkening, animated breaking shoreline surf, and underwater seabed collision.
  - **UE5.8 Reference:** Underwater Terrain Heightfield + Coastal Wave Breaker + Seabed Collision Channel.
  - **Module Targets:** `gwts/world/OceanAbyssTerrain.kt`, `gwts/world/WaterSystem.kt`.
  - **Data & Math:** Continental shelf slope (`0 m -> -35 m` shipping lanes) dropping along submarine canyon walls down to `-250.0 m` trench; Beer-Lambert exponential light attenuation `exp(-depth * vec3(0.45, 0.14, 0.08))` turning shallows turquoise and trenches abyssal indigo; shoreline wave-crest foam triggered where `depth in [0.05 m .. 2.2 m]`.
  - **Runtime Invariant:** `SampleGroundSurface()` returns exact underwater seabed height down to `-250 m` so sunken vehicles settle solidly on the ocean floor rather than falling into infinite void!
  - **Performance Budget:** Seabed renders in standard terrain pass at `0` extra draw calls; shoreline foam runs analytically in water shader (`< 0.1 ms`).
  - **Asset/Data Spec:** Sandy coastal shelf, rocky underwater reef boulders, deep abyssal silt material, and animated shore surf foam strips.
  - **Edge Cases:** Deep port shipping channels maintain `>= 14 m` clearance so heavy Ro-Ro ferries and container ships never run aground on harbor bars.
  - **Mobile Constraint:** Culls underwater seabed pebbles cleanly once `waterDepth > 25 m` where Beer-Lambert turbidity hides bottom geometry.
  - **Verification:** Bathymetry audit verifies continuous shelf-to-`-250 m` trench profile, active `SampleGroundSurface()` seabed collision hits, and zero void fall-throughs.

**Phase 02 Exit Gate:**
- [x] All Tasks `02.01`–`02.12` implemented, tested, and verified `[x]`.
- [x] Automated validator confirms `0` floating rails, `0` floating water, `0` floating bridges/buildings/poles, `2,800 m` snow peaks, and `-250 m` ocean abyss seabed collision at >= 60 FPS.
- [x] **Phase 02 Complete Status:** `[x] COMPLETE` -> Move to Phase 03 ONLY when `12/12` tasks pass.

---

## Phase 03: Real-World Lighting, GWTS-SkyBounce GI v2, Shader Color Controls, 1-Hr Cycle & Hydrology FX
**Phase Goal:** Transform the grounded 20×20 km world with physically based sky scattering, cascaded shadows, ACES PBR with live Brightness/Saturation/Contrast/Gamma uniforms, **GWTS-SkyBounce GI v2**, 1-hour day-night progression, Alpine black-ice/dust weather, and dynamic waterfall & underwater abyss FX.
**Dependencies:** Phase 02 Complete `[x]`.

- [ ] **Task 03.01 — Rayleigh & Mie Physically Based SkyAtmosphere Dome (Zero Artifacts)**
  - **Objective:** Render a crystal-clear, seamless daytime, golden-hour, twilight, and starry night sky driven by real sun/moon elevation angles.
  - **UE5.8 Reference:** `USkyAtmosphereComponent` LUT-accelerated scattering.
  - **Module Targets:** `gwts/render/SkyAtmosphere.kt`, `gwts/render/shaders/SkyLut.kt`.
  - **Data & Math:** Precomputed 2D Sky-View LUT (`128×64` RGBA16F updated on sun move `> 0.1°`) evaluating Rayleigh molecular blue + Mie solar aureole + ozone twilight absorption + procedural starfield & moon phase at night.
  - **Runtime Invariant:** Sky dome renders rotation-locked at infinity with `glDepthMask(false)` and `GL_LEQUAL`—zero wireframe boxes, precision noise bands, or sky shaking.
  - **Performance Budget:** LUT update `< 0.15 ms` (amortized); sky render `< 0.35 ms`.
  - **Asset/Data Spec:** Analytic horizon-to-zenith gradient + smooth FBM cloud layer.
  - **Edge Cases:** Rapid time-skip or tunnel exit smoothly clamps exposure and scattering constants without NaN pixels.
  - **Mobile Constraint:** Uses `mediump` safely on LUT sampling while keeping scattering directional math in `highp`.
  - **Verification:** 24-hour accelerated timelapse capture verifies smooth transitions across Noon, Sunset, Midnight, and Dawn with `0` NaNs or box artifacts.

- [ ] **Task 03.02 — Multi-Layer Procedural Dynamic Clouds & Horizon Haze**
  - **Objective:** Add drifting layered cumulus/stratus cloud decks casting subtle ground cloud shadows and catching sunset rim light.
  - **UE5.8 Reference:** Volumetric Cloud Mobile Billboard/Parallax Hybrid.
  - **Module Targets:** `gwts/render/CloudLayer.kt`.
  - **Data & Math:** Dual-layer curved sky dome (`2.2 km` & `5.5 km` altitude) with curl-warped coverage noise modulated by Weather State (`Clear 15%` -> `Overcast 92%`) + Beer-Powder sun edge lighting.
  - **Runtime Invariant:** Clouds drift continuously along wind vector without popping at horizon seams.
  - **Performance Budget:** Single curved dome draw call `< 0.4 ms` on Mali-G57 MC2.
  - **Asset/Data Spec:** Pre-baked seamless 256×256 tileable Worley-Perlin RGBA cloud noise texture.
  - **Edge Cases:** Above `1,800 m` Alpine passes, lower valley fog sits cleanly beneath camera while high clouds stay overhead.
  - **Mobile Constraint:** Zero multi-step raymarching in fragment shader on baseline devices; uses 2-tap normal/thickness parallax.
  - **Verification:** GPU profiler check confirms cloud coverage matches weather state smoothly at >= 60 FPS.

- [ ] **Task 03.03 — Dual-Cascaded Shadow Maps (CSM) with Texel Snapping**
  - **Objective:** Cast crisp real-time sun/moon shadows from trucks, bridges, trees, buildings, and pedestrians with zero shadow shimmer.
  - **UE5.8 Reference:** Mobile Cascaded Shadow Maps (2 cascades) + Virtual Shadow Map stabilization.
  - **Module Targets:** `gwts/render/ShadowCsm.kt`.
  - **Data & Math:** Cascade 0 (`0 – 42 m`, `1024×1024`) + Cascade 1 (`42 – 210 m`, `1024×1024`), light-space frustum texel snapping + slope-scaled depth bias + 4-tap rotated Poisson PCF.
  - **Runtime Invariant:** Moving camera or turning steering wheel produces rock-steady shadow edges with zero crawling or peter-panning.
  - **Performance Budget:** Depth-only caster pass `< 1.9 ms` via GWTS-VirtualGeo v2 shadow-caster filter.
  - **Asset/Data Spec:** Packed `SHADOW_CASTER` cluster flag distinguishing buildings/trees/vehicles from flat road decals.
  - **Edge Cases:** At sun elevation `< 4°` (horizon twilight), shadow fades cleanly into ambient sky illumination instead of stretching infinitely.
  - **Mobile Constraint:** Packs both cascades side-by-side into one `2048×1024` `GL_DEPTH_COMPONENT24` atlas with `glInvalidateFramebuffer` cleanup.
  - **Verification:** Static parked truck rotation test confirms `0 px` shadow swimming on asphalt.

- [ ] **Task 03.04 — Cook-Torrance GGX PBR Pipeline, ACES Filmic Tone Mapping & Live Color Shader Controls**
  - **Objective:** Render realistic metallic car paint, brushed aluminum, matte rubber tires, wet asphalt, glass, and human skin under unified PBR shading—plus live post-process Brightness/Exposure, Saturation, Contrast, and Gamma controls.
  - **UE5.8 Reference:** Substrate / Mobile Standard PBR + ACES Filmic Tone Mapper + Live Post-Process Color Grading.
  - **Module Targets:** `gwts/render/shaders/PbrStandard.kt`, `gwts/render/shaders/PostAces.kt`.
  - **Data & Math:** GGX Normal Distribution, Smith-Schlick Geometry, Fresnel-Schlick `F0`, Clear-Coat lobe, ACES Narkowicz filmic curve, and live `PostColorParams` UBO uniforms: `uExposureEv` (`[-2.0 .. +2.0]`), `uContrast` (`[0.6 .. 1.5]`), `uSaturation` (`[0.5 .. 1.6]`), `uGamma` (`[1.8 .. 2.6]`).
  - **Runtime Invariant:** Modifying Graphics Color sliders in Settings updates the live 3D scene instantaneously in 1 frame with zero shader recompilation!
  - **Performance Budget:** Mobile PBR BRDF `< 55` ALU ops; ACES + Color Grading + FXAA combined in 1 single pass (`< 0.9 ms`).
  - **Asset/Data Spec:** Standard glTF `ORM` (`R=AO, G=Roughness, B=Metallic`) + Color-Grade LUT/analytic curve.
  - **Edge Cases:** Smooth auto-exposure adaptation (`EV100` smoothed over `1.2 s`) stacks cleanly with user `uExposureEv` offset without blinding flashes exiting tunnels.
  - **Mobile Constraint:** Uses `RGBA16F` / `RGB10_A2` HDR offscreen target with `glInvalidateFramebuffer` on depth attachment.
  - **Verification:** PBR calibration & live shader uniform test verifies smooth exposure/contrast/saturation/gamma response with zero NaN clamping errors.

- [ ] **Task 03.05 — GWTS-SkyBounce GI v2 (SH9 Sky/Ground Bounce, 3D Tunnel/Urban Probe Volumes & Bent-Normal AO)**
  - **Objective:** Implement our upgraded Mobile-Lumen system (**GWTS-SkyBounce GI v2**) delivering rich indirect lighting under bridges, inside mountain tunnels, in dense urban alleys, and inside truck cabs with zero raytrace noise or temporal ghosting.
  - **UE5.8 Reference:** Mobile Lumen Replacement (**GWTS-SkyBounce GI v2** — replacing SDF raytracing & temporal accumulation).
  - **Module Targets:** `gwts/render/SkyBounceGi.kt`, `gwts/render/IrradianceProbeVolume.kt`.
  - **Data & Math:** Real-time L2 Spherical Harmonics (`SH9`) sky/ground bounce derived from Sky-LUT + sparse 3D per-cell irradiance probe grid (`16×4×16` texels covering tunnels, bridges, and downtown blocks) + precomputed Bent-Normal Horizon AO (`dot(bentNormal, lightDir)`) + parallax-corrected wet specular IBL cubemap (`64×64`).
  - **Runtime Invariant:** Shaded sides of trucks, bridge undersides, and concrete tunnel arches display smooth physical color bounce with **zero raytrace speckle and zero temporal ghosting behind fast vehicles**.
  - **Performance Budget:** `< 0.30 ms` GPU per frame (1 probe mip/face amortized update + single 3D texture fetch).
  - **Asset/Data Spec:** Baked per-cell `BentNormal + SkyVisibility` packed into terrain/building vertex colors and compact 3D probe volume assets.
  - **Edge Cases:** Entering a concrete mountain tunnel transitions smoothly from outdoor blue-sky SH9 to warm sodium tunnel bounce probes over `12 m`.
  - **Mobile Constraint:** Zero screen-space raymarching (`SSGI`) or temporal history buffers that smear on 30 FPS battery mode.
  - **Verification:** Tunnel entry/exit, under-bridge, and fast-moving truck ghosting tests confirm `< 0.30 ms` cost and zero temporal trails.

- [ ] **Task 03.06 — 1-Hour Real-World Day-Night Clock & Astronomical Ephemeris**
  - **Objective:** Drive sun azimuth/elevation, moon phase, traffic schedules, and city lighting from a continuous 1-hour = 24-hour cycle.
  - **UE5.8 Reference:** Time-of-Day controller driving Sun/Sky/Traffic Curve Assets.
  - **Module Targets:** `gwts/world/TimeOfDay.kt`.
  - **Data & Math:** `150.0` real seconds = `1` in-game hour (`1 real hour = 24 in-game hours`), European solar declination curve (`lat = 49.5° N`), color temperature `[2200K .. 6500K]`.
  - **Runtime Invariant:** All lighting, street lamps, AI headlights, train/ferry schedules, and pedestrian density read from the single authoritative `WorldClock`.
  - **Performance Budget:** Negligible (`< 0.01 ms`).
  - **Asset/Data Spec:** Keyframed light/exposure/fog lookup curves for Dawn, Noon, Golden Hour, Dusk, and Midnight.
  - **Edge Cases:** Player rest-stop sleep advances `WorldClock` cleanly by `8` in-game hours and refreshes schedules.
  - **Mobile Constraint:** Updates sky LUT & directional light uniforms once per frame cleanly.
  - **Verification:** Clock progression test verifies `3600.0 s` real delta equals exactly `86400.0 s` (`1.0` in-game day).

- [ ] **Task 03.07 — Dynamic Volumetric-Style Height Fog & Aerial Perspective**
  - **Objective:** Add atmospheric depth, distant blue mountain haze, and low-lying morning river valley mist.
  - **UE5.8 Reference:** Exponential Height Fog + Screen Space Fog Scattering.
  - **Module Targets:** `gwts/render/shaders/FogScattering.kt`, `gwts/world/AtmosphereState.kt`.
  - **Data & Math:** Analytic ray-height exponential integral `fogFactor(camPos, worldPos, fogDensity, heightFalloff)` + Mie in-scattering lobe toward sun direction.
  - **Runtime Invariant:** Distant `5–20 km` Alpine mountains recede naturally into atmospheric haze so Far-Camera horizon blends seamlessly with sky dome.
  - **Performance Budget:** Evaluated analytically inside surface & sky shaders (`~10` ALU ops, zero extra 3D froxel pass).
  - **Asset/Data Spec:** Per-weather fog profiles (`Clear: 18 km vis`, `Mist: 1.8 km vis`, `Dense Fog: 180 m vis`).
  - **Edge Cases:** Valley mist clears naturally with altitude when climbing mountain passes above `400 m`.
  - **Mobile Constraint:** Avoids 3D froxel compute shaders slow on Mali-G57 MC2.
  - **Verification:** Visual & distance-visibility check confirms crisp horizon blending across `180 m` fog to `20 km` clear weather.

- [ ] **Task 03.08 — Dynamic Weather Engine: Rain, Snow, Alpine Black-Ice, Waterfall Mist & Rural Dust Plumes**
  - **Objective:** Transition seamlessly between clear sun, overcast clouds, rain showers, coastal fog, Alpine snow, sub-zero Black-Ice patches, waterfall spray mist, and rural dirt-road dust plumes.
  - **UE5.8 Reference:** Dynamic Weather Controller + GPU-Instanced Particle Streaks & Plumes.
  - **Module Targets:** `gwts/world/WeatherSystem.kt`, `gwts/render/WeatherParticles.kt`.
  - **Data & Math:** Weather state machine tracking `rainIntensity`, `snowIntensity`, `wetness`, `ambientTempC`, `blackIceMask` (forms on shaded Alpine passes/bridges when `ambientTempC <= 1.0°C && wetness > 0.15`), `windVector`, and instanced soft billboard emitters for wheel dirt-dust plumes and waterfall mist!
  - **Runtime Invariant:** Snow replaces rain automatically above snowline (`Y > 950 m`); dirt-road wheels emit volumetric-style tan dust plumes proportional to wheel speed; shaded Alpine bridges glaze with glossy Black-Ice!
  - **Performance Budget:** Instanced particle budget (`1,500` rain/snow + `250` dust/mist quads) `< 0.55 ms` CPU+GPU.
  - **Asset/Data Spec:** Raindrop streak, soft snowflake, dust puff flipbook, mist plume, and windshield raindrop normal map.
  - **Edge Cases:** Driving inside tunnels/under bridges immediately masks overhead rain/snow particles via `inTunnel` roof check.
  - **Mobile Constraint:** Particle budget scales cleanly across 30/60/120 FPS profiles (`600 / 1200 / 2000`).
  - **Verification:** Weather transition test verifies wetness, Alpine snowline switch, Black-Ice surface trigger, and tunnel dryness.

- [ ] **Task 03.09 — Wet-Asphalt Puddle Reflections & Windshield Rain-Wiper Shader**
  - **Objective:** Deliver signature Euro Truck Simulator-style rainy night realism with wet tire spray, glossy road puddles, and working cockpit wipers.
  - **UE5.8 Reference:** Wetness Material Function + Animated Windshield Rain Shader.
  - **Module Targets:** `gwts/render/shaders/RoadWetness.kt`, `gwts/render/shaders/WindshieldRain.kt`.
  - **Data & Math:** Perlin puddle mask on road UVs clamping roughness to `0.06` in puddles, rippling rain-ring normals, and radial wiper-arc mask clearing droplets on windshield glass.
  - **Runtime Invariant:** Streetlights, brake lights, and oncoming headlights elongate realistically across wet asphalt puddles.
  - **Performance Budget:** Integrated directly into road & glass shaders (`< 0.2 ms` delta).
  - **Asset/Data Spec:** Tileable rain-ripple normal sheet (`4×4` flipbook) + windshield glass mask.
  - **Edge Cases:** Switching wipers (`Off / Intermittent / Fast`) physically sweeps droplet accumulation mask along wiper blade angle.
  - **Mobile Constraint:** Uses analytical anisotropic highlight stretch + GWTS-SkyBounce GI v2 specular IBL instead of planar road reflection pass.
  - **Verification:** Night-rain cockpit test confirms wipers clear rain arc cleanly and wet asphalt reflects headlights.

- [ ] **Task 03.10 — Cluster-Culled Dynamic Headlights, Street Lamps, City Glow & Tunnel Lights**
  - **Objective:** Support hundreds of glowing streetlights, vehicle headlights, brake lights, beacons, and building windows at night at 60 FPS.
  - **UE5.8 Reference:** Clustered Forward Lighting / Mobile MegaLights Budget.
  - **Module Targets:** `gwts/render/LightCluster.kt`.
  - **Data & Math:** Forward+ cell light list capping max `8` active dynamic point/spot lights per cluster (`2` player high/low beam spotlights + `6` nearest streetlights/oncoming headlights) plus unlimited emissive light cards/sprites.
  - **Runtime Invariant:** Player low/high beams illuminate road signs, guardrails, and pedestrians up to `140 m` ahead cleanly at night.
  - **Performance Budget:** `< 0.7 ms` light culling + shading at night.
  - **Asset/Data Spec:** Beam cookie falloff texture for realistic European asymmetric headlight cut-off (`ECE R112`).
  - **Edge Cases:** Lights automatically toggle smoothly at dusk (`sunElev < 6°`) and dawn, or manually via cab light switch.
  - **Mobile Constraint:** Distant streetlamps beyond `120 m` switch from dynamic light emitters to zero-cost emissive halo billboards.
  - **Verification:** Nighttime highway & city drive test holds >= 60 FPS with `50+` visible streetlamps and oncoming traffic.

- [ ] **Task 03.11 — Real-Time Planar/Dual-Camera Side Mirrors & Cab Interior Shading**
  - **Objective:** Render working left/right truck wing mirrors and rear-view mirrors for realistic lane changes and trailer backing.
  - **UE5.8 Reference:** Dual-Camera / `USceneCaptureComponent2D` low-res mirror pass.
  - **Module Targets:** `gwts/render/MirrorRenderer.kt`.
  - **Data & Math:** Alternate-frame or reduced-resolution (`256×384` per side mirror) low-LOD rear frustum render into `MirrorFBO` sampled onto physical mirror mesh UV with `glInvalidateFramebuffer` on depth.
  - **Runtime Invariant:** Left/right mirrors accurately reflect trailing trailer, overtaking cars, and dock curbs in real time.
  - **Performance Budget:** `< 1.0 ms` total (updating left mirror on even frames, right mirror on odd frames at `LOD1/LOD2` with shadows off).
  - **Asset/Data Spec:** Curved convex wide-angle mirror UV distortion + physical bezel geometry.
  - **Edge Cases:** Mirrors auto-disable immediately when player exits vehicle on foot (`0 ms` cost when walking).
  - **Mobile Constraint:** Quality toggle (`Mirrors: Off / 30Hz / 60Hz`) in Settings Tab 2 protects battery/thermal modes.
  - **Verification:** Backing semi-trailer into loading bay using only wing mirrors verifies accurate rear-axle & dock alignment.

- [ ] **Task 03.12 — Dynamic Waterfall Foam Ribbon, Plunge-Pool Spray & Underwater Abyss Caustics/Fog Pass**
  - **Objective:** Render rushing white-water waterfall ribbons cascading down carved Alpine rock chutes into churning plunge-pool spray rings, plus realistic underwater caustics and abyssal depth fog when submerged.
  - **UE5.8 Reference:** Niagara/Spline Ribbon Waterfall Shader + Underwater Post-Volume Pass.
  - **Module Targets:** `gwts/render/WaterfallFx.kt`, `gwts/render/shaders/UnderwaterAbyssPass.kt`.
  - **Data & Math:** UV-scrolling turbulent foam normal + alpha-eroded waterfall ribbon conformed strictly to carved rock chute spline, expanding concentric foam/mist rings on plunge pool surface, and submerged underwater pass (`camY < waterY`) projecting animated Voronoi caustics onto shallow shelves (`depth < 25 m`) fading smoothly into opaque `-250 m` abyssal dark-blue exponential fog!
  - **Runtime Invariant:** Waterfall foam hugs carved cliff rock face continuously (never floating detached in air); entering ocean water smoothly transitions camera into underwater caustics/visibility volume.
  - **Performance Budget:** `< 0.35 ms` GPU across active waterfall & underwater volume.
  - **Asset/Data Spec:** Tileable turbulent foam mask, mist billboard sprite, and procedural Voronoi caustic LUT.
  - **Edge Cases:** Waterfall mist intensifies during spring/rain weather flow surges and culls cleanly outside `450 m`.
  - **Mobile Constraint:** Single-pass UV scroll ribbon + screen-space underwater tint avoids heavy refraction copies on Mali-G57.
  - **Verification:** Alpine gorge & `-250 m` ocean dive camera checks confirm cliff-hugging waterfall foam and smooth shallow-caustics-to-abyssal-darkness transition.

**Phase 03 Exit Gate:**
- [ ] All Tasks `03.01`–`03.12` implemented, tested, and verified `[x]`.
- [ ] Full 1-hour day-night, GWTS-SkyBounce GI v2, live shader sliders, waterfalls, Black-Ice, and underwater abyss FX run artifact-free at target FPS.
- [ ] **Phase 03 Complete Status:** `[ ] NOT STARTED` -> Move to Phase 04 ONLY when `12/12` tasks pass.

---

## Phase 04: Real-World 3D Asset Pipeline (Fab/glTF 2.0/KTX2), `.gwtmeshlet` Compiler, Architecture, Alpine Pines & Grids
**Phase Goal:** Eliminate all cartoon boxes and cylinders by implementing a native **glTF 2.0 (`.glb`) + KTX2 + `.gwtmeshlet`** asset pipeline compatible with Fab.com / Quixel Megascans / Poly Haven exports, plus real-world European cities, snow-dusted Alpine pines, and high-voltage power grids.
**Dependencies:** Phase 03 Complete `[x]`.

- [ ] **Task 04.01 — Native glTF 2.0 (`.glb`) & Quantized Binary Loader**
  - **Objective:** Stream real-world photogrammetry, vehicle, building, and skeletal human assets directly from standard `.glb` files.
  - **UE5.8 Reference:** Interchange / Fab glTF Asset Importer.
  - **Module Targets:** `gwts/assets/GltfLoader.kt`.
  - **Data & Math:** Zero-copy `ByteBuffer` binary chunk parser extracting `POSITION`, `NORMAL`, `TANGENT`, `TEXCOORD_0`, `JOINTS_0`, `WEIGHTS_0`, node hierarchy, animations, and material PBR factors.
  - **Runtime Invariant:** Rejects malformed meshes cleanly; supports multiple sub-meshes, pivot points (wheel hubs, door hinges, crane arms), and embedded/external textures.
  - **Performance Budget:** Async background parse + VBO/IBO upload `< 1.5 ms` per asset spawn.
  - **Asset/Data Spec:** Standard Fab.com / Quixel Megascans / Poly Haven `.glb` exports pre-optimized via `gltfpack` mesh quantization.
  - **Edge Cases:** Missing tangents auto-compute MikkTSpace-equivalent vertex tangents on load so normal maps never render inverted.
  - **Mobile Constraint:** Quantized 16-bit vertex attributes (`KHR_mesh_quantization`) cut mesh memory & GPU bandwidth by 45%.
  - **Verification:** Integration test loads multi-part articulated truck `.glb` + rigged character `.glb` with exact door/wheel pivot hierarchy.

- [ ] **Task 04.02 — KTX2 (ETC2 / ASTC) Compressed GPU Texture Streamer**
  - **Objective:** Load high-resolution real-world surface textures without decompressing huge PNGs into mobile RAM.
  - **UE5.8 Reference:** Virtual Texture / Compressed Platform Texture Streaming.
  - **Module Targets:** `gwts/assets/Ktx2Loader.kt`.
  - **Data & Math:** KTX2 container loader targeting native `GL_COMPRESSED_RGBA8_ETC2_EAC` (Mali/IMG) or `ASTC_4x4` with hardware mipmaps (`glCompressedTexImage2D`).
  - **Runtime Invariant:** Texture mip levels stream top-down (`64px` -> `1024px`) based on Ring-0/Ring-1 distance, capping VRAM safely.
  - **Performance Budget:** `4–6×` smaller GPU footprint than RGBA8 (`1024×1024` ETC2 = `680 KB` vs `4 MB`).
  - **Asset/Data Spec:** Offline build tool converting Fab/Quixel PNG/TGA textures into KTX2 + sRGB/Linear color-space tags.
  - **Edge Cases:** Graceful fallback mip0 color swatch if a streamed texture is still loading on background thread.
  - **Mobile Constraint:** Strict `280 MB` GPU texture cache budget with LRU mip eviction for distant cells.
  - **Verification:** Texture audit confirms `0` uncompressed `4K` RGBA8 textures in GPU memory during gameplay.

- [ ] **Task 04.03 — Offline Cluster/Meshlet & 8-Angle Octahedral Impostor Compiler (`.gwtmeshlet`) for GWTS-VirtualGeo v2**
  - **Objective:** Compile `.glb` meshes offline into 64-triangle **`.gwtmeshlet`** cluster hierarchies with backface normal cones, bounding spheres, and 8-angle octahedral impostor atlases for **GWTS-VirtualGeo v2**.
  - **UE5.8 Reference:** Nanite Cluster Builder / HLOD Impostor Baker adapted for mobile TBDR.
  - **Module Targets:** `tools/compile_meshlets.py`, `gwts/assets/MeshletAsset.kt`, `gwts/assets/ImpostorAtlas.kt`.
  - **Data & Math:** Spatial stripification grouping triangles into `<= 64`-tri meshlets, computing tight bounding sphere + backface normal cone `(axis, cosHalfAngle)`, QEM simplification across `LOD0..LOD2`, and baking 8-angle octahedral normal+albedo billboard sheets for `LOD3` (`> 950 m`).
  - **Runtime Invariant:** Switching between `LOD2` meshlet cluster and `LOD3` octahedral impostor preserves matching sun shading, silhouette, and exact height with zero pop.
  - **Performance Budget:** Entire 20 km horizon city skyline + Alpine forests render in `<= 400` total draw calls (`< 0.8 ms`).
  - **Asset/Data Spec:** Binary `.gwtmeshlet` file format storing cluster bounds, normal cones, and quantized vertex/index slices.
  - **Edge Cases:** Impostor normals transform dynamically into view/sun space so distant mountains and forests catch warm sunset rim light accurately.
  - **Mobile Constraint:** Impostor atlases use shared `1024×1024` ETC2 textures; cuts LPDDR4X memory traffic by `~40%`.
  - **Verification:** Offline compiler test generates valid `.gwtmeshlet` bundles from sample `.glb` files; distant skyline stress test holds `<= 400` draw calls at >= 60 FPS.

- [ ] **Task 04.04 — Photorealistic European Building & Industrial Logistics Kits**
  - **Objective:** Populate Berlin, Paris, Amsterdam, Zurich, Calais, and Milan-inspired hubs with authentic architecture, warehouses, fuel stations, and depots.
  - **UE5.8 Reference:** Modular Architectural Prefabs + PCG Urban Grammar.
  - **Module Targets:** `gwts/world/UrbanBuilder.kt`.
  - **Data & Math:** Parcel footprint subdivision along city street splines placing ground-floor storefronts, brick/stucco apartments, glass offices, truck loading docks, weighbridges, and fuel canopies.
  - **Runtime Invariant:** Every building foundation sinks `-0.6 m` below lowest parcel corner (zero floating walls on sloped streets) and carries solid AABB/compound colliders.
  - **Performance Budget:** Modular kitbashing reuses `18` core `.glb`/`.gwtmeshlet` modules with per-instance color/curtain/signage variation (`< 35` draw calls/city block).
  - **Asset/Data Spec:** Fab/Megascans/open PBR brick, plaster, concrete, corrugated warehouse steel, glass curtain wall, and backlit signage.
  - **Edge Cases:** Warehouse loading bays preserve exact `4.2 m` height & `1.25 m` dock lip height matching Scania semi-trailer bed.
  - **Mobile Constraint:** Interior storefront parallax-cubemap windows replace expensive interior room geometry on non-enterable buildings.
  - **Verification:** Drive & walk test through 16-block Central Metro city confirms zero clipped sidewalks, zero floating doors, and >= 60 FPS.

- [ ] **Task 04.05 — Live Wind-Animated Forests, Snow-Dusted Alpine Pines & Highland Scrub with Dithered LODs**
  - **Objective:** Render realistic European oak, birch, pine, snow-dusted Alpine conifers, and highland scrub with natural wind sway and zero-overdraw dithered GWTS-VirtualGeo v2 LOD transitions.
  - **UE5.8 Reference:** UE5.8 Procedural Vegetation Editor + Pivot-Painter Wind Shader.
  - **Module Targets:** `gwts/render/shaders/FoliageWind.kt`, `gwts/world/ForestSpawner.kt`.
  - **Data & Math:** Biome/elevation-driven species placement (`0–950 m`: Oak/Birch/Beech; `950–1,850 m`: Alpine Pine & Highland Scrub; `> 1,350 m` top-normal snow-dusting shader blend `smoothstep(0.45, 0.85, worldNormal.y)`), hierarchical GPU vertex wind, and Bayer 4×4 screen-door `discard` dithered LOD cross-fade!
  - **Runtime Invariant:** Tree trunks spawn solid cylinder colliders so vehicles crash into trunks rather than passing through; zero-overdraw dithered LOD transitions eliminate transparent sorting bugs.
  - **Performance Budget:** `3,000` visible trees (`LOD0` alpha-tested meshlets `0–70 m`, `LOD1` cross-cards `70–300 m`, `LOD2/3` octahedral impostors `> 300 m`) in `< 1.4 ms`.
  - **Asset/Data Spec:** Realistic branching `.glb`/`.gwtmeshlet` trees with masked bark & needle cards (never spheres/cones on sticks).
  - **Edge Cases:** Alpine snowline dynamically increases pine snow coverage during winter/snowstorm weather conditions.
  - **Mobile Constraint:** Disables leaf subsurface scattering & fine flutter beyond `65 m` via vertex-stage branch.
  - **Verification:** Dense Black Forest & snow-dusted Alpine pass drive maintains >= 60 FPS with zero LOD pop.

- [ ] **Task 04.06 — High-Voltage Power Grid Pylons, Catenary Sag Lines & Roadside Utility Poles**
  - **Objective:** Build real-world infrastructure corridors with steel lattice HV transmission towers, sagged overhead power lines, transformers, and wooden/concrete roadside electric poles.
  - **UE5.8 Reference:** Spline Cable Component + Instanced Lattice Towers.
  - **Module Targets:** `gwts/world/PowerGrid.kt`.
  - **Data & Math:** Cross-country HV corridor splines (`250–380 m` tower spacing) + roadside distribution splines (`45 m` pole spacing); hyperbolic cosine catenary sag `y(t) = a * cosh(t/a)` rendered as anti-aliased thin ribbon tubes.
  - **Runtime Invariant:** Every pylon/pole base snaps via `SampleGroundSurface()`, carries solid rigid collider, and clears highway/rail decks by `>= 9.5 m`.
  - **Performance Budget:** Instanced lattice towers + merged catenary line VBO `< 10` draw calls per cell.
  - **Asset/Data Spec:** Galvanized steel lattice `.glb`, ceramic glass insulator strings, wooden/concrete poles with crossarms, and substation transformers.
  - **Edge Cases:** Distance anti-aliasing widens wire screen-thickness subtly to `1.1 px` alpha-faded so power lines never shimmer like broken dots.
  - **Mobile Constraint:** High-detail insulator chains cull beyond `110 m`; wires fade smoothly beyond `650 m`.
  - **Verification:** Cross-country highway & rural view check confirms continuous grounded pylons and smooth anti-aliased catenary cables.

- [ ] **Task 04.07 — Authentic European Street Furniture, Traffic Signals, Gantries & Signage**
  - **Objective:** Place working traffic lights, highway overhead gantries, kilometer posts, bus shelters, streetlights, and speed signs at real-world junctions.
  - **UE5.8 Reference:** Data-Driven Junction Decoration PCG Rules.
  - **Module Targets:** `gwts/world/StreetFurniture.kt`, `gwts/world/TrafficSignAtlas.kt`.
  - **Data & Math:** Automatic placement from `RoadNetwork` node metadata (stop lines -> signal poles, highway exits -> overhead green/blue gantry signs, Alpine curves -> snow poles & chevron boards).
  - **Runtime Invariant:** Traffic signal emissive masks (`Red / Amber / Green`) sync directly with Phase 08 intersection phase timers; signposts snap to sidewalk/curb.
  - **Performance Budget:** Shared texture atlas for `64` European road signs + `1` instanced pole batch (`< 12` draw calls per city cell).
  - **Asset/Data Spec:** Crisp high-contrast vector-rendered European signs (Speed 50/80/100/130, Yield, Stop, Rail Crossing, Slippery/Ice Warning, City Names) in KTX2.
  - **Edge Cases:** Signposts struck by heavy trucks detach cleanly via breakable physics constraint.
  - **Mobile Constraint:** Emissive traffic signal halos use screen-space flare boost so drivers read Red/Green clearly from `160 m` away.
  - **Verification:** City drive confirms every signalized intersection displays matching synchronized light aspects and readable signs.

- [ ] **Task 04.08 — Realistic Vehicle & Character Asset Registry (Zero Primitive Fallback Policy)**
  - **Objective:** Register high-fidelity `.glb`/`.gwtmeshlet` multi-part meshes for all 9 transport classes and articulated humans with verified bone/pivot maps.
  - **UE5.8 Reference:** Primary Asset Data Registry & Skeletal/Vehicle Rig Spec.
  - **Module Targets:** `gwts/assets/VehicleAssetRegistry.kt`.
  - **Data & Math:** Explicit node-tag contract (`ch_body`, `door_fl`, `door_fr`, `door_rear`, `wheel_fl..rr`, `steer_wheel`, `wiper_l`, `wiper_r`, `hitch_pin`, `mirror_l`, `mirror_r`, `cab_interior`).
  - **Runtime Invariant:** Startup asset validator verifies required pivots, wheel radii, door hinge axes, and cockpit camera eye sockets—zero misaligned wheels or floating doors.
  - **Performance Budget:** Active player vehicle `<= 45k` tris (`LOD0` exterior + interior cockpit); AI vehicles `<= 8k` (`LOD1`) / `<= 2k` (`LOD2`).
  - **Asset/Data Spec:** Ready-to-use `.glb` slots for Scania-style Semi-Truck, Box Trailer, Delivery Van, Minivan, Executive Sedan, City/Touring Bus, Tourer Motorcycle, Rail Locomotive/Coaches, Ro-Ro Ferry/Cargo Ship, Regional Turboprop Plane.
  - **Edge Cases:** If user has not dropped external Fab `.glb` files yet, a CAD-grade multi-bevel parametric `.glb`/meshlet compiler generates exact articulated rigs (never bare raw boxes).
  - **Mobile Constraint:** Interior dashboard gauges share a single `1024×512` crisp UI/emissive atlas.
  - **Verification:** Asset integrity test loads all 9 transport rigs + 4 pedestrian rigs and confirms `0` missing pivot tags and `0` wheel ground offsets.

- [ ] **Task 04.09 — Interactive World Props: Fuel Dispensers, Weighbridges, Barriers & Cargo Pallets**
  - **Objective:** Build interactive logistics world props with physical hitboxes and animated state transitions.
  - **UE5.8 Reference:** Interactive Actor Components & Props.
  - **Module Targets:** `gwts/world/InteractiveProps.kt`.
  - **Data & Math:** Registered interactive zones (`FuelPump`, `TollGate`, `RailBarrier`, `CargoDock`, `RepairBay`, `FerryTicketBooth`) with animated boom arms and collider toggles.
  - **Runtime Invariant:** Toll/rail barrier colliders rotate physically with the boom arm—closed barrier blocks trucks cleanly; open barrier clears overhead.
  - **Performance Budget:** `< 8` draw calls per service area; zero physics ticks on sleeping props outside `120 m`.
  - **Asset/Data Spec:** PBR Euro pallets, ISO 20ft/40ft shipping containers, wooden crates, fuel pumps with digital LED price displays, and striped barrier gates.
  - **Edge Cases:** Approaching toll gate with active transponder opens arm automatically; crashing closed arm incurs fine & repair damage.
  - **Mobile Constraint:** Dynamic LED readouts update via lightweight UV offset / digit atlas rather than offscreen canvas rendering.
  - **Verification:** Automated test verifies barrier collider blocks at `0°` and permits clean truck clearance at `88°`.

- [ ] **Task 04.10 — Real-World Decal & Surface Wear System (Skid Marks, Oil, Crosswalks, Potholes)**
  - **Objective:** Break up repetitive urban/highway geometry with grounded road wear, tire marks, manhole covers, and dock markings.
  - **UE5.8 Reference:** Mesh Road Decals with Polygon Offset.
  - **Module Targets:** `gwts/render/DecalSystem.kt`.
  - **Data & Math:** Ground-projected quad strips (`+0.008 m` normal offset + `glPolygonOffset(-1, -1)`) plus dynamic circular ring buffer for live ABS skid marks during hard braking.
  - **Runtime Invariant:** Zero Z-fighting against asphalt at any camera distance from `0.5 m` to `500 m`.
  - **Performance Budget:** Max `512` live skid segments + batched static road decals in `2` draw calls.
  - **Asset/Data Spec:** Packed KTX2 decal atlas (tire skid streaks, crosswalk stripes, arrows, oil stains, manhole covers, cracked asphalt patches).
  - **Edge Cases:** Decals placed over banked/sloped roads sample local road tangent & normal so edges never hover.
  - **Mobile Constraint:** Uses forward mesh decals compatible with TBDR single-pass forward shading.
  - **Verification:** Hard-braking skid test leaves smooth dark rubber trails flush on curved sloped asphalt with zero Z-flicker.

- [ ] **Task 04.11 — Asset Budget Validator, Streaming Cache Monitor & Packaging Pipeline**
  - **Objective:** Enforce strict mobile memory & draw-call limits across the entire 20×20 km asset catalog automatically.
  - **UE5.8 Reference:** Unreal SizeMap & Asset Audit Commandlet.
  - **Module Targets:** `tools/validate_assets.py`, `gwts/assets/AssetBudget.kt`.
  - **Data & Math:** Sums `.gwtmeshlet` cluster bytes, KTX2 VRAM bytes, and physics hull counts per `500 m` cell; fails build if any 3×3 neighborhood exceeds `280 MB` VRAM or `400` draw calls.
  - **Runtime Invariant:** Guarantees no single city center or seaport blows Redmi Note 14 4G RAM limits during gameplay.
  - **Performance Budget:** Startup manifest check `< 15 ms`.
  - **Asset/Data Spec:** JSON `asset_audit_report.json` listing per-asset triangle counts, KTX2 dimensions, and Fab license/source attribution metadata.
  - **Edge Cases:** Oversized user-supplied `.glb` triggers automatic QEM meshlet downscale warning path.
  - **Mobile Constraint:** Splits large Europe cell bundles cleanly for Play Asset Delivery (`install-time` + `fast-follow` packs).
  - **Verification:** CLI validator runs on full 20×20 km world manifest and passes all cell RAM/draw-call budgets.

**Phase 04 Exit Gate:**
- [ ] All Tasks `04.01`–`04.11` implemented, tested, and verified `[x]`.
- [ ] Zero crude box/cylinder stand-ins remain; cities, snow-dusted Alpine pines, `.gwtmeshlet` VirtualGeo bundles, power grids, and vehicle `.glb` rigs pass asset audit at >= 60 FPS.
- [ ] **Phase 04 Complete Status:** `[ ] NOT STARTED` -> Move to Phase 05 ONLY when `11/11` tasks pass.

---

## Phase 05: Chaos-Inspired Rigid-Body Physics, Multi-Wheel Suspension, Black-Ice/Crosswinds & Abyss Sinking
**Phase Goal:** Build authentic, rock-solid Unreal/Chaos-grade rigid-body, wheel-suspension, powertrain, trailer-coupling, and collision physics—including Black-Ice (`mu = 0.18`) & Deep Snow (`mu = 0.32`) grip, dirt-road dust triggers, river/waterfall turbulence, `-250 m` ocean abyss sinking, and high-bridge crosswind sway.
**Dependencies:** Phase 04 Complete `[x]`.

- [ ] **Task 05.01 — Rigid-Body Dynamics Engine & Sequential-Impulse Contact Solver**
  - **Objective:** Implement a stable 6-DOF rigid-body solver with mass, inertia tensor, restitution, Coulomb friction, and sleeping islands.
  - **UE5.8 Reference:** **Chaos Physics** Rigid-Body Solver (`FPBDRigidsSolver`).
  - **Module Targets:** `gwts/physics/RigidBody.kt`, `gwts/physics/ContactSolver.kt`.
  - **Data & Math:** Symplectic Euler integration (`v += F/m * dt`, `w += I^-1 * (tau - w x Iw) * dt`), 8-iteration sequential impulse solver with split-impulse positional stabilization.
  - **Runtime Invariant:** Heavy 40-ton semi-trucks push light sedans realistically based on mass ratio (`40,000 kg` vs `1,600 kg`) without exploding or passing through.
  - **Performance Budget:** `< 1.1 ms` per physics step for `64` active dynamic rigid bodies + `500` static colliders.
  - **Asset/Data Spec:** Physics material table (`Steel`, `Rubber`, `Concrete`, `Wood`, `Human`) defining friction & restitution.
  - **Edge Cases:** Resting vehicles enter sleep state (`|v| < 0.01`, `|w| < 0.01` for `0.8 s`) to eliminate micro-jitter on slopes when parked.
  - **Mobile Constraint:** Flat SoA contact buffers avoid GC allocation during impulse iterations.
  - **Verification:** Rigid-body stack & mass-ratio collision suite confirms energy stability and zero penetration drift over 10,000 steps.

- [ ] **Task 05.02 — Narrowphase GJK-EPA / SAT Convex Hull & Capsule Collision + CCD**
  - **Objective:** Prevent vehicles, trailers, pedestrians, buildings, poles, and trees from ever clipping or tunneling at highway speed.
  - **UE5.8 Reference:** Chaos Narrowphase + Speculative Continuous Collision Detection (CCD).
  - **Module Targets:** `gwts/physics/Narrowphase.kt`.
  - **Data & Math:** Analytical Box-Box SAT, Capsule-Box/Convex, Sphere-Convex, and GJK + EPA for tapered vehicle hulls + swept speculative contacts (`dist <= v*dt + margin`).
  - **Runtime Invariant:** A motorcycle or sedan hitting a wall/truck at `180 km/h` never tunnels through; pedestrians never clip inside car bodies.
  - **Performance Budget:** `< 0.5 ms` per step via early AABB rejection from Phase 01 SpatialGrid.
  - **Asset/Data Spec:** `.glb` hulls auto-fit compound OBB + capsule colliders (`<= 4` shapes per vehicle) matching exact bumper/mirror/trailer contours.
  - **Edge Cases:** Coplanar face contacts generate persistent 4-point contact manifolds for flat stability.
  - **Mobile Constraint:** Zero dynamic allocations during EPA expansion (fixed stack/primitive scratch arrays).
  - **Verification:** `200 km/h` wall & oncoming-truck crash tests record `0` tunneling events and realistic rebound/stop.

- [ ] **Task 05.03 — Multi-Wheel Raycast/Sphere-Cast Suspension & Zero-Sink Tire Alignment**
  - **Objective:** Simulate real 2-, 4-, 6-, and 8-wheel independent/axle suspension with accurate wheel-to-ground contact and zero tire sinking.
  - **UE5.8 Reference:** **Chaos Vehicle** `UChaosWheeledVehicleMovementComponent` suspension ray/sweep.
  - **Module Targets:** `gwts/physics/WheelSuspension.kt`.
  - **Data & Math:** Sphere-cast from wheel hardpoint downward (`restLength + radius`), Hooke spring + asymmetric bump/rebound damping (`F_s = k*x - c*v`), anti-roll bar roll torque, and `wheelHubY = hitY + wheelRadius` clamping.
  - **Runtime Invariant:** Tires sit flush on asphalt/curbs/bridges/seabed at all times—never sunk halfway into roads and never hovering in mid-air.
  - **Performance Budget:** `< 0.35 ms` across `48` active simulated wheels.
  - **Asset/Data Spec:** Per-vehicle wheel specs (`radius`, `width`, `restLength`, `springK`, `damperBump`, `damperRebound`, `isSteerable`, `isDriven`, `hasHandbrake`).
  - **Edge Cases:** Driving over speed bumps, curbs, and bridge expansion joints compresses individual wheels smoothly and tilts chassis realistically.
  - **Mobile Constraint:** Uses single sphere-cast per wheel with `SampleGroundSurface()` validation.
  - **Verification:** Hub-height audit across sloped hills, curbs, and depots confirms `|tireBottomY - groundY| <= 0.003 m`.

- [ ] **Task 05.04 — Pacejka-Inspired Tire Slip, Black-Ice (`mu = 0.18`), Deep Snow (`mu = 0.32`) & Dirt-Dust Triggers**
  - **Objective:** Deliver realistic handling differences across dry asphalt (`1.0`), wet asphalt (`0.68`), dirt/gravel (`0.55`), deep snow (`0.32`), and Alpine Black-Ice (`0.18`), plus real-time wheel-dust/spray particle triggers.
  - **UE5.8 Reference:** Chaos Vehicle `UChaosVehicleWheel` Pacejka curve + Physical Surface FX Trigger.
  - **Module Targets:** `gwts/physics/TireModel.kt`.
  - **Data & Math:** Slip ratio `kappa` & slip angle `alpha` fed into Magic Formula `F = D * sin(C * atan(B*x - E*(B*x - atan(B*x))))` scaled by normal load `Fz` and surface `mu` (`Dry: 1.00`, `Wet: 0.68`, `Dirt/Gravel: 0.55`, `Deep Snow: 0.32`, `Black-Ice: 0.18`); emits wheel dust intensity when `surface == DIRT && wheelSpeed > 2.5 m/s` or snow spray when `surface == SNOW`.
  - **Runtime Invariant:** Hitting an icy shaded Alpine bridge at speed produces authentic low-grip lateral slide and extended braking distance—requiring gentle steering and retarder control!
  - **Performance Budget:** `< 0.15 ms` for all wheels combined.
  - **Asset/Data Spec:** Distinct tire compounds (`Passenger`, `Heavy Commercial`, `Winter/Chain`, `All-Terrain`, `Motorcycle`, `Aero Gear`).
  - **Edge Cases:** Low-speed parking (`< 1.5 m/s`) blends into regularized Coulomb static friction so vehicles never drift sideways while parked on dry hills (and slides gently only on icy slopes if parking brake is off!).
  - **Mobile Constraint:** Analytic Magic Formula approximation avoids heavy lookup tables.
  - **Verification:** Skidpad & braking tests confirm exact stopping-distance scaling across Dry (`1.0`), Wet (`0.68`), Snow (`0.32`), and Black-Ice (`0.18`), plus dirt-dust emission on unpaved roads.

- [ ] **Task 05.05 — Authentic Engine Torque Curve, Automatic & 12-Speed Manual Transmission**
  - **Objective:** Implement ETS2-style diesel/petrol engine curves, turbo boost, clutch engagement, Real Automatic (`P/R/N/D`), Simple Auto, Sequential, and 12-Speed Splitter Manual gearboxes.
  - **UE5.8 Reference:** Chaos Vehicle Engine/Transmission/Differential Simulation.
  - **Module Targets:** `gwts/physics/Powertrain.kt`.
  - **Data & Math:** Spline torque curve `T(rpm)` (Scania V8 `3,500 Nm @ 1,000–1,400 RPM`, idle `600`, redline `2,200`), gear ratios `[11.32 .. 0.80]`, final drive, differential torque split, and engine braking drag.
  - **Runtime Invariant:** Realistic acceleration curve—a loaded semi takes `~18–25 s` to reach `80 km/h`, while an executive car reaches `100 km/h` in `~7.5 s`.
  - **Performance Budget:** `< 0.08 ms` per vehicle.
  - **Asset/Data Spec:** Per-vehicle powertrain profiles (`Scania V8 730hp`, `Van Diesel 150hp`, `Sedan Turbo 260hp`, `Bus 360hp`, `Moto 140hp`).
  - **Edge Cases:** Switching `D <-> R` enforces directional speed interlock (`|v| < 1.2 m/s`) so players cannot slam straight into Reverse at `90 km/h`.
  - **Mobile Constraint:** Simple scalar ODE per vehicle.
  - **Verification:** Unit test verifies realistic `0–80 km/h` times for Truck vs Sedan, and confirms engine revs freely in Neutral (`N`) with `0` wheel torque.

- [ ] **Task 05.06 — Strict Brake-vs-Reverse Separation, ABS, Retarder & Parking Brake**
  - **Objective:** Guarantee that pressing the Brake pedal ONLY slows and stops the vehicle cleanly—NEVER reversing unless shifted into Reverse (`R`) with Throttle pressed.
  - **UE5.8 Reference:** Dedicated Brake/Handbrake/Retarder vs Throttle Directional Pipeline.
  - **Module Targets:** `gwts/physics/BrakingSystem.kt`.
  - **Data & Math:** `brakeTorque` opposes current wheel rotation direction strictly down to `omega = 0`; ABS modulates pressure when slip `kappa < -0.18`; 3-stage hydraulic/exhaust retarder applies smooth downhill drag without overheating service brakes; parking brake locks rear axles (`100%`).
  - **Runtime Invariant:** Braking at zero speed holds the vehicle still; holding Brake never initiates reverse motion. Reverse motion requires `gear == REVERSE && throttle > 0`.
  - **Performance Budget:** `< 0.05 ms`.
  - **Asset/Data Spec:** Air-brake reservoir pressure (`0–10 bar`) depletes on rapid pumping and recharges via engine compressor; low-air warning triggers emergency lock `< 4.5 bar`.
  - **Edge Cases:** Stopping on a steep `8%` mountain grade with Brake or Parking Brake holds `v == 0.000 m/s` with zero backward creep.
  - **Mobile Constraint:** Exposed cleanly to `GwtsViewModel` telemetry (`airPressureBar`, `absActive`, `retarderStage`, `parkingBrake`).
  - **Verification:** Automated test holding Brake for `30 s` in `Drive` and `Neutral` confirms velocity converges to `0.0` and never goes negative.

- [ ] **Task 05.07 — Articulated Fifth-Wheel Trailer Coupling, Air Lines & Jackknife Physics**
  - **Objective:** Simulate true SCS-style semi-truck + trailer articulation, coupling/uncoupling, landing gear, and load-dependent handling.
  - **UE5.8 Reference:** Chaos Physics Ball-Socket / Limited Cone-Twist Constraint (`FJointConstraint`).
  - **Module Targets:** `gwts/physics/TrailerCoupling.kt`.
  - **Data & Math:** 3-DOF spherical constraint at fifth-wheel kingpin (`yaw ±85°`, `pitch ±14°`, `roll ±8°`) solving mutual traction/braking impulses between tractor and `13.6 m` tri-axle trailer; retractable landing legs support parked uncoupled trailers.
  - **Runtime Invariant:** Uncoupled trailers sit solidly on front landing legs + rear axles; backing tractor kingpin into saddle locks coupling cleanly and raises legs; sharp braking while turning risks realistic jackknife.
  - **Performance Budget:** `< 0.12 ms` per coupled rig.
  - **Asset/Data Spec:** Box curtainsider, refrigerated reefer, flatbed, tanker, and container chassis trailers with variable cargo weights (`5t – 28t`).
  - **Edge Cases:** Pressing `Uncouple` while moving above `3 km/h` is blocked by safety lock; uncoupling releases air lines with audible hiss.
  - **Mobile Constraint:** Tri-axle trailer optimizes tire contacts with shared bogie load equalizer.
  - **Verification:** Automated reverse-coupling test + `90°` yard turn confirms zero constraint explosion and smooth articulation.

- [ ] **Task 05.08 — Hydrodynamic Buoyancy, River/Waterfall Turbulence & `-250 m` Ocean Abyss Sinking Physics**
  - **Objective:** Drive river boats, coastal ferries, and cargo ships with realistic buoyancy, river current push, and waterfall turbulence—while non-buoyant road vehicles driven off bridges/quays physically flood, sink down onto the `-250 m` ocean seabed, and trigger a recovery/tow prompt!
  - **UE5.8 Reference:** Buoyancy Component (`UBuoyancyComponent`) + Submersion Hydro-Drag & Engine Stall.
  - **Module Targets:** `gwts/physics/WaterBuoyancy.kt`.
  - **Data & Math:** `8`-pontoon hull volume sampling against `WaterSystem::getHeightAndFlow(x, z, t)` applying Archimedes upward buoyancy + river downstream current force + waterfall plunge-pool vertical turbulence for vessels; non-buoyant road vehicles (`buoyancyFactor < 0.25`) experience cabin air displacement decay (`3.5 s` flood ramp) -> engine hydro-lock stall -> downward sink velocity (`~3.2 m/s`) under quadratic water drag until wheels/chassis rest solidly on `SampleGroundSurface()` `-250 m` seabed!
  - **Runtime Invariant:** Ferries float and carry trucks cleanly; cars/trucks driven off piers or cliffs sink realistically into deep rivers/ocean abyss, collide cleanly with the seabed floor, and offer `[Call Tow Recovery]` (never bouncing off water like concrete or falling forever!).
  - **Performance Budget:** `< 0.15 ms` per active vessel/submerged vehicle.
  - **Asset/Data Spec:** Coastal Ro-Ro Ferry, River Barge, Ocean Container Ship buoyancy profiles + submerged bubble/splash emitters.
  - **Edge Cases:** Shallow river fords (`waterDepth < 0.85 m`) allow lifted semi-trucks to splash through with hydro-drag without sinking!
  - **Mobile Constraint:** Sleeps distant shipping vessels onto kinematic spline followers outside `600 m`.
  - **Verification:** Ferry sea-trial + off-pier truck submersion test confirms truck sinks cleanly onto `-250 m` seabed with `0` void fall-through and triggers recovery prompt.

- [ ] **Task 05.09 — Aerodynamic Lift, Drag, Flaps & Runway Ground-Roll Airplane Physics**
  - **Objective:** Simulate realistic regional airplane taxiing, takeoff rotation, flight aerodynamics, flaps, landing gear, and crosswind landings.
  - **UE5.8 Reference:** Custom Aerodynamic Forces + Chaos Wheeled Landing Gear.
  - **Module Targets:** `gwts/physics/FlightDynamics.kt`.
  - **Data & Math:** 6-DOF airfoil lift `CL(alpha, flaps)` & induced/parasitic drag `CD`, control surface moments (`Elevator`, `Aileron`, `Rudder`), engine thrust + reverse thrust, and tricycle landing gear suspension on runway.
  - **Runtime Invariant:** Plane remains firmly on tricycle wheels while taxiing; rotates cleanly off runway at `V_r` (`~135 kt`), banks smoothly in turns, and requires flare & touchdown on runway.
  - **Performance Budget:** `< 0.15 ms` per active aircraft.
  - **Asset/Data Spec:** Twin-turboprop regional cargo/commuter aircraft profile (`ATR-72 / Dash-8` class) + small bush plane.
  - **Edge Cases:** Retracting gear while still weight-on-wheels is blocked by squat-switch safety interlock.
  - **Mobile Constraint:** Flight altitude triggers GWTS-VirtualGeo v2 Far-Camera LOD transitions smoothly across 20×20 km.
  - **Verification:** Full circuit test (Taxi -> Takeoff -> Climb to 1,200 m -> Approach -> Touchdown -> Reverse Thrust Stop) passes with zero ground clipping.

- [ ] **Task 05.10 — Rail Bogie Spline Constraint, Diesel-Electric Traction & Train Braking**
  - **Objective:** Simulate heavy multi-car freight and passenger trains bound strictly to Phase 02 railway splines with realistic stopping distances.
  - **UE5.8 Reference:** Spline-Constrained Multi-Body Bogie Chain.
  - **Module Targets:** `gwts/physics/TrainDynamics.kt`.
  - **Data & Math:** Front & rear bogie pins solved along continuous `RailNetwork` arc-length `s`, longitudinal tractive effort (`Notch 0–8`), rolling resistance, grade gravity `m*g*sin(theta)`, dynamic brake, and pneumatic train-line brake propagation delay.
  - **Runtime Invariant:** Locomotive and all coupled freight wagons track curved rails and switches accurately with zero lateral derailment or floating above sleepers.
  - **Performance Budget:** `< 0.12 ms` per 8-car train consist.
  - **Asset/Data Spec:** European Electric/Diesel Locomotive (`Vectron/Traxx` class) + Container Flatcars, Tankers, Passenger Coaches.
  - **Edge Cases:** At railway switches (`JunctionNode`), player or schedule sets turnout branch ahead of bogie entry.
  - **Mobile Constraint:** Distant AI trains run as 1D arc-length scalars and instantiate bogies only inside `800 m`.
  - **Verification:** 8-car heavy freight train traverses switches, curves, and `2.5%` grades with `0` bogie-to-rail gap.

- [ ] **Task 05.11 — Motorcycle Dynamic Lean, Counter-Steering & Vehicle Damage Model**
  - **Objective:** Implement authentic 2-wheel lean physics for motorcycles plus realistic mechanical collision damage across all vehicles.
  - **UE5.8 Reference:** Dynamic Roll Constraint + Impulse Damage Thresholds.
  - **Module Targets:** `gwts/physics/MotorcycleLean.kt`, `gwts/physics/DamageModel.kt`.
  - **Data & Math:** Speed-coupled target lean angle `theta = atan((v * yawRate) / g)` bounded to `±46°`, gyroscopic self-righting stability above `12 km/h`, kickstand lean at rest; collision impulse `J > J_min` increments `chassisWear`, `engineWear`, `tireWear`, `glassCrack`.
  - **Runtime Invariant:** Motorcycles lean naturally into curves and rest on angled kickstands when dismounted; high-speed collisions deform lights/reduce max engine power realistically without instant arcade explosions.
  - **Performance Budget:** `< 0.08 ms`.
  - **Asset/Data Spec:** Sport-touring motorcycle `.glb` + per-vehicle wear telemetry (`engineHealth`, `gearboxHealth`, `tiresHealth`).
  - **Edge Cases:** Mounting motorcycle retracts kickstand smoothly; low-speed tight U-turns allow stable foot-dab balance.
  - **Mobile Constraint:** Visual damage uses vertex-displacement dent weights + scratch/crack overlay shader instead of runtime mesh slicing.
  - **Verification:** Cornering lean test reaches smooth `35°` bank at `70 km/h` and returns to `6°` kickstand pose when parked.

- [ ] **Task 05.12 — High-Bridge & Mountain-Pass Crosswind Sway Physics**
  - **Objective:** Simulate realistic lateral aerodynamic gusts across exposed high coastal bridges, Alpine mountain passes, and airport runways acting on high-sided semi-trailers, double-decker buses, and regional aircraft.
  - **UE5.8 Reference:** Directional Wind Field Volume + Lateral Aerodynamic Drag/Roll Torque.
  - **Module Targets:** `gwts/physics/CrosswindForce.kt`.
  - **Data & Math:** Samples local wind exposure (`bridgeDeck` / `elevation > 900 m` / `stormIntensity`) and lateral vehicle projected area `A_side` (e.g., `42 m²` box semi-trailer vs `6 m²` sedan), applying gusty lateral force `F_wind = 0.5 * rho * Cd_side * A_side * v_rel²` at center-of-pressure height (`+2.2 m` above CoG) creating realistic counter-steer drift and suspension roll sway!
  - **Runtime Invariant:** Empty high-sided box trailers and touring coaches visibly sway and require subtle counter-steering on exposed viaducts during storms, while heavy low-slung sedans feel minimal sway.
  - **Performance Budget:** `< 0.03 ms` per active vehicle.
  - **Asset/Data Spec:** Bridge windsock props waving dynamically at local `WindVector` direction & intensity!
  - **Edge Cases:** Entering concrete tunnels or city street canyons immediately shields vehicle (`exposure = 0.0`) smoothly; optional toggle in Settings Tab 4 (`Crosswinds: On/Off`).
  - **Mobile Constraint:** Uses analytical gust Perlin wave instead of 3D fluid grids.
  - **Verification:** Exposed viaduct storm test confirms measurable lateral roll torque and required counter-steer angle on `42 m²` box trailer vs sheltered tunnel zero-wind baseline.

**Phase 05 Exit Gate:**
- [ ] All Tasks `05.01`–`05.12` implemented, unit-tested, and ticked `[x]`.
- [ ] Zero sinking tires, zero ghost clipping, Black-Ice/Snow grip, `-250 m` ocean sinking, crosswind sway, and Brake-never-reverses invariants pass automated physics suite.
- [ ] **Phase 05 Complete Status:** `[ ] NOT STARTED` -> Move to Phase 06 ONLY when `12/12` tasks pass.

---

## Phase 06: Multi-Modal Fleet Engineering, Animated Doors, Climb-In Sequences & ETS2 Input Mapping
**Phase Goal:** Implement all 9 drivable transport classes with authentic animated doors/ramps, physical climb-in/step-out transitions, working dashboards/cockpits, dedicated control decks per transport mode, and full ETS2-style sensitivity/non-linearity/deadzone input mapping.
**Dependencies:** Phase 05 Complete `[x]`.

- [ ] **Task 06.01 — Unified Vehicle Door, Ramp & Hatch Animation State Machine**
  - **Objective:** Animate hinged cab doors, sliding van doors, bi-fold bus doors, cargo tailgates, canopy hatches, and ferry Ro-Ro ramps smoothly.
  - **UE5.8 Reference:** Control Rig / Procedural Pivot Animation Component.
  - **Module Targets:** `gwts/vehicles/DoorAnimator.kt`.
  - **Data & Math:** Per-door descriptor (`pivotNode`, `openAxis`, `openAngleDeg` or `slideVector`, `durationSec`, `soundTag`, `colliderDetachFlag`) driven by cubic ease-in-out curve.
  - **Runtime Invariant:** Doors swing smoothly along real hinge pivots (`0° -> 72°`), never detaching or clipping fenders; opening cargo doors allows walking inside vans/trailers.
  - **Performance Budget:** `< 0.05 ms` for all nearby vehicle door transforms.
  - **Asset/Data Spec:** Standard pivot rig tags across all Phase 04 `.glb` vehicles.
  - **Edge Cases:** Attempting to drive off with cab door open warns driver or auto-latches above `12 km/h`.
  - **Mobile Constraint:** Runs directly in transform buffer without heavy skeletal blending overhead.
  - **Verification:** Visual & unit test exercises open/close cycle on all 9 vehicle classes confirming exact pivot alignment.

- [ ] **Task 06.02 — Climb-In, Step-Up & Disembark Camera + Character Transition Sequence**
  - **Objective:** Let the player physically walk to any vehicle door, open it, climb up the cab steps into the seat, and step back down cleanly.
  - **UE5.8 Reference:** Sequencer / Camera Blend + Character Seat Attachment.
  - **Module Targets:** `gwts/vehicles/EntryExitSequence.kt`.
  - **Data & Math:** 3-stage spline timeline (`WalkToDoorPoint -> StepUpGrabHandle -> SitAndCloseDoor`, `~1.4 s` smooth cubic Hermite camera + character IK blend) with safe ground-verified exit spot search (`leftDoor`, fallback `rightDoor`).
  - **Runtime Invariant:** Exiting ANY vehicle places the player cleanly on solid ground beside the door—never spinning the parked car or trapping the player inside geometry.
  - **Performance Budget:** `< 0.05 ms` during transition.
  - **Asset/Data Spec:** Per-vehicle `EntryAnchor` (ground stand point, step-up rung, driver seat eye point).
  - **Edge Cases:** Exiting while parked tight against a wall on the left automatically steps out cleanly via passenger-side door or clear offset.
  - **Mobile Constraint:** Spamming Enter button debounces cleanly via state lock until sequence completes.
  - **Verification:** Automated Enter/Exit soak test (`50` cycles across all 9 vehicles on slopes/curbs) confirms `0` stuck states and `0` vehicle rotation glitches.

- [ ] **Task 06.03 — Heavy Semi-Truck (Scania S730 V8 Class) Cockpit & ETS2 Mechanics**
  - **Objective:** Deliver full SCS Euro Truck Simulator-level semi-truck systems: ignition, air-brake release, axle lift, differential lock, retarder, cruise control, cab lights, and trailer coupling.
  - **UE5.8 Reference:** Interactive Cockpit Instrument Cluster & Truck Pawn.
  - **Module Targets:** `gwts/vehicles/ClassSemiTruck.kt`, `gwts/hud/TruckControlDeck.kt`.
  - **Data & Math:** Live dashboard needle angles (`RPM`, `Speed`, `TurboBar`, `Fuel`, `AirPressure`, `CoolantTemp`), steering wheel rotation (`900°` lock-to-lock), hazard/left/right blinkers, high-beam, beacons, horn, air-horn, lift axle, diff lock, and trailer latch.
  - **Runtime Invariant:** Starting engine requires `Ignition On` -> starter crank (`0.9 s`) -> air pressure build before releasing parking brake.
  - **Performance Budget:** Full detailed interior cockpit + mirrors holds target FPS on baseline device.
  - **Asset/Data Spec:** Scania S730-inspired cab `.glb` with illuminated LCD cluster, steering column stalks, and sleeper cab interior.
  - **Edge Cases:** Cruise control (`CC Set / + / - / Resume`) disengages immediately on Brake tap or Retarder engagement.
  - **Mobile Constraint:** Compact collapsible ETS2-style button strip keeps windshield visibility unobstructed.
  - **Verification:** Full cold-start -> couple trailer -> highway cruise -> retarder descent -> dock uncouple test passes cleanly.

- [ ] **Task 06.04 — Delivery Van & Minivan: Walk-In Cargo Bay & Sliding Doors**
  - **Objective:** Implement commercial panel vans (`Sprinter`-class) and passenger minivans with sliding side doors, opening rear doors, and walk-in cargo loading.
  - **UE5.8 Reference:** Enterable Multi-Compartment Vehicle Pawn.
  - **Module Targets:** `gwts/vehicles/ClassVan.kt`, `gwts/hud/VanControlDeck.kt`.
  - **Data & Math:** Independent toggles for `Driver Door`, `Sliding Side Door`, and `Rear Double Doors`; walkable interior floor collider allowing player to step inside back bay and inspect/stack parcels.
  - **Runtime Invariant:** Closing rear doors secures cargo parcels inside; driving with rear doors open risks loose cargo sliding out under hard acceleration.
  - **Performance Budget:** `< 0.1 ms` extra for interior floor collider when player is within `8 m`.
  - **Asset/Data Spec:** European Sprinter-class Van + 7-seat Minivan `.glb` rigs with interior seats, steering wheel, and cargo floor rails.
  - **Edge Cases:** Sliding door tracks backward along body rail without intersecting rear fender.
  - **Mobile Constraint:** Interior rear bay culls cleanly when doors are closed.
  - **Verification:** Walk-in bay test confirms player steps onto van floor, opens/closes sliding door, and drives away cleanly.

- [ ] **Task 06.05 — Executive Car / Sedan: Passenger Comfort, Trunk & Real Urban Driving**
  - **Objective:** Implement responsive everyday sedans/executive cars with 4 doors, opening hood/trunk, sport/eco drive modes, and smooth urban steering.
  - **UE5.8 Reference:** Standard 4-Wheel Passenger Vehicle Pawn.
  - **Module Targets:** `gwts/vehicles/ClassCar.kt`, `gwts/hud/CarControlDeck.kt`.
  - **Data & Math:** Speed-sensitive steering curve, `Eco / Normal / Sport` throttle & shift maps, electronic stability control (`ESC`), trunk cargo slots.
  - **Runtime Invariant:** Smooth realistic city driving (`0–50 km/h` traffic pace, `130 km/h` motorway) with crisp braking and zero spin-out glitches.
  - **Performance Budget:** Minimal overhead (`<= 32k` tris `LOD0` with interior).
  - **Asset/Data Spec:** European executive sedan `.glb` with leather interior, digital speedo, LED matrix headlights, and opening hood/trunk.
  - **Edge Cases:** Opening hood reveals engine block for Phase 09 oil/coolant maintenance checks.
  - **Mobile Constraint:** Shares unified PBR clear-coat shader with customizable metallic fleet paint.
  - **Verification:** City traffic loop & highway overtake test confirms smooth steering feel and trunk/door animations.

- [ ] **Task 06.06 — City & Touring Bus: Pneumatic Doors, Kneeling Suspension & Passenger Boarding**
  - **Objective:** Build articulated/coach buses with front & center pneumatic out-swing doors, curb-kneeling suspension, interior aisle, and passenger boarding.
  - **UE5.8 Reference:** Articulated/Long-Wheelbase Commercial Vehicle + Passenger Socket Grid.
  - **Module Targets:** `gwts/vehicles/ClassBus.kt`, `gwts/hud/BusControlDeck.kt`.
  - **Data & Math:** `Front Door` & `Rear Door` pneumatic switches, `Kneel` button lowering right-side suspension springs by `85 mm`, `Stop Brake` interlock preventing throttle while doors are open, and interior destination LED sign.
  - **Runtime Invariant:** At city bus stops, opening doors triggers nearby waiting pedestrians to walk up steps and sit in open bus seats.
  - **Performance Budget:** Passenger seating uses instanced seated pedestrian LODs inside windows (`< 0.3 ms`).
  - **Asset/Data Spec:** European 12 m Touring Coach / City Bus `.glb` with panoramic windshield, ticket console, and luggage bay doors.
  - **Edge Cases:** Attempting to shift into Drive while passenger doors are open alerts driver via bus interlock buzzer.
  - **Mobile Constraint:** Interior seats simplify to low-poly LODs automatically when exterior camera pulls beyond `25 m`.
  - **Verification:** Bus route stop test confirms kneeling, door opening, pedestrian boarding, interlock safety, and smooth acceleration.

- [ ] **Task 06.07 — Tourer Motorcycle: Rider Mount, Visor View, Kickstand & Lean Controls**
  - **Objective:** Deliver agile motorcycle riding with authentic helmet/handlebar POV, dynamic lean, kickstand toggle, and pannier cargo.
  - **UE5.8 Reference:** Two-Wheeled Vehicle Pawn with Rider IK.
  - **Module Targets:** `gwts/vehicles/ClassMotorcycle.kt`, `gwts/hud/MotoControlDeck.kt`.
  - **Data & Math:** Counter-steer target lean, rider torso counter-weight shift, kickstand deploy/retract animation, front/rear independent brake bias, and hazard/high-beam switches.
  - **Runtime Invariant:** Dismounting automatically drops kickstand and tilts bike stably to `-7°` left; riding off auto-retracts kickstand.
  - **Performance Budget:** `< 0.1 ms` rider IK attachment.
  - **Asset/Data Spec:** Sport-tourer motorcycle `.glb` with working digital tach, dual panniers, spinning chain/disks, and articulated rider pose.
  - **Edge Cases:** Rain droplets streak across helmet visor in first-person view with manual glove-wipe button.
  - **Mobile Constraint:** Smooth tilt/button lean damping prevents jittery over-leaning on touchscreens.
  - **Verification:** Mountain switchback ride & dismount test confirms natural leaning and stable kickstand park on sloped pullouts.

- [ ] **Task 06.08 — Heavy Freight & Passenger Train: Notch Throttle, Air Brake & Cab Controls**
  - **Objective:** Allow players to walk up to docked locomotives, climb into the train cab, raise the pantograph, and operate continental freight/passenger trains.
  - **UE5.8 Reference:** Rail Locomotive Pawn with Multi-Car Consist Telemetry.
  - **Module Targets:** `gwts/vehicles/ClassTrain.kt`, `gwts/hud/TrainControlDeck.kt`.
  - **Data & Math:** Reverser (`Forward / Neutral / Reverse`), 8-Notch Master Controller (`N0–N8`), Dynamic Brake slider, Independent Loco Brake, Automatic Train Air Brake (`Release / Lap / Service / Emergency`), Pantograph Raise/Lower, Sander, Horn (`Low / High`), Headlight dimmer, and Track Switch toggle.
  - **Runtime Invariant:** Train responds with authentic multi-hundred-ton inertia—requiring early braking signals ahead of stations and level crossings.
  - **Performance Budget:** `< 0.2 ms` cab control logic.
  - **Asset/Data Spec:** European electric/diesel locomotive cab `.glb` with illuminated ETCS/cab signaling screen and climbable cab side door.
  - **Edge Cases:** Passing a Red track signal without braking triggers automatic ETCS emergency brake penalty.
  - **Mobile Constraint:** Wagons beyond `350 m` behind locomotive drop to `LOD2` smoothly.
  - **Verification:** Freight yard departure -> junction switch -> station stop test confirms smooth notch acceleration and pneumatic braking.

- [ ] **Task 06.09 — Ro-Ro Ferry & Cargo Ship: Helm, Bow Thrusters, Anchor & Car-Deck Ramp**
  - **Objective:** Enable players to captain coastal Ro-Ro ferries and river cargo barges—or drive their own truck straight onto the ferry deck and sail across.
  - **UE5.8 Reference:** Maritime Vessel Pawn + Walkable Moving Deck Platform.
  - **Module Targets:** `gwts/vehicles/ClassShip.kt`, `gwts/hud/ShipControlDeck.kt`.
  - **Data & Math:** Engine Telegraph (`Full Astern .. Stop .. Full Ahead`), Helm Rudder Angle (`-35° .. +35°`), Lateral Bow Thruster (`Port / Starboard`), Anchor Drop/Winch, Stern Ro-Ro Ramp (`Raise / Lower`), Foghorn, and Navigation Lights.
  - **Runtime Invariant:** Players can park a semi-truck onto the ferry car deck, lock wheel chocks, climb stairs to the bridge, raise the ramp, and steer the ship—carrying their truck smoothly with zero sliding.
  - **Performance Budget:** Moving deck inherits vessel frame transform (`platformVel * dt`) in `< 0.05 ms`.
  - **Asset/Data Spec:** Coastal Ro-Ro Ferry `.glb` with walkable car deck, exterior stairway to wheelhouse bridge, radar spinner, and hinged stern ramp.
  - **Edge Cases:** Cannot lower stern ramp while far at sea (`waterDepth > 8 m` / not aligned at quay berth).
  - **Mobile Constraint:** Bridge windows frame ocean/port vista cleanly via Far Camera.
  - **Verification:** End-to-end multimodal test: Drive Scania onto Ferry -> Climb to Bridge -> Sail 2 km to Calais Port -> Lower Ramp -> Drive Scania off onto motorway.

- [ ] **Task 06.10 — Regional Airplane: Flight Stick, Throttle Quadrants, Flaps, Gear & Runway Ops**
  - **Objective:** Operate a regional cargo/passenger turboprop from airport terminal walk-up to flight across the 20×20 km continent and back.
  - **UE5.8 Reference:** Aircraft Pawn with Moving Surface Control Rig.
  - **Module Targets:** `gwts/vehicles/ClassAirplane.kt`, `gwts/hud/AirplaneControlDeck.kt`.
  - **Data & Math:** Pitch/Roll virtual yoke (or tilt option), Rudder pedals (`Taxi nosewheel + Yaw`), Twin Throttle (`Idle -> TOGA`, `Reverse Thrust`), Flaps (`0° / 15° / 30°`), Landing Gear (`Down / Up`), Parking Brake, Cabin/Airstair Door, Strobe/Landing Lights, and Altimeter/Airspeed/Artificial Horizon PFD.
  - **Runtime Invariant:** Airstair door lowers cleanly on apron for player walk-up boarding; gear animates smoothly into nacelles after liftoff; spoilers/reverse thrust decelerate on runway.
  - **Performance Budget:** `< 0.15 ms` avionics & surface animation.
  - **Asset/Data Spec:** Twin-turboprop aircraft `.glb` with spinning propeller blur disks, animated ailerons/elevators/rudder, flaps, and glass cockpit PFD.
  - **Edge Cases:** Stall warning horn + nose-drop recovery triggers cleanly below `V_s` (`85 kt`).
  - **Mobile Constraint:** High-altitude flight triggers Far-Camera `LOD2/LOD3` streaming smoothly across 20×20 km without hitching.
  - **Verification:** Airport walk-up -> board airstair -> taxi -> takeoff -> 20 km overflight -> ILS landing -> park at terminal test passes cleanly.

- [ ] **Task 06.11 — ETS2-Style InputMapper (Steering Sensitivity, Non-Linearity, Deadzone, Auto-Center & Pedal Swap)**
  - **Objective:** Bind all ETS2-grade control curves and input modes directly into the engine `InputMapper` and dynamically swap context HUDs per transport mode.
  - **UE5.8 Reference:** **Enhanced Input** Subsystem (`IMappingContext` per Pawn + Analog Curve Modifiers).
  - **Module Targets:** `gwts/input/ControlContextManager.kt`, `gwts/input/InputMapper.kt`.
  - **Data & Math:** Applies live `ControlSettings` directly in the input curve pipeline: `steeringSensitivity [0.2..2.5]`, `steeringNonLinearity [1.0..3.0]` (`sign(x) * |x|^nonLin`), `deadzone [0.0..0.25]`, `autoCenterSpeed [0.5..3.0]`, `walkCamLookSensitivity [0.2..2.5]`, `invertYAxis`, `pedalSwapLeftRight`, `steeringInputMode (WHEEL / BUTTONS / TILT / GAMEPAD)`, plus context decks (`OnFoot`, `Truck`, `CarVan`, `Bus`, `Motorcycle`, `Train`, `Ship`, `Airplane`).
  - **Runtime Invariant:** Adjusting Steering Non-Linearity or Deadzone in Settings Tab 3 immediately reshapes wheel response curve on the next frame with zero overlapping HUD buttons!
  - **Performance Budget:** `< 0.02 ms` per frame; zero per-frame object allocations.
  - **Asset/Data Spec:** Supports Android hardware Gamepads/Bluetooth steering wheels (`InputDevice.SOURCE_GAMEPAD / JOYSTICK`) + gyroscope tilt + touch wheel/buttons.
  - **Edge Cases:** Multi-touch pointer tracking guarantees steering drag on left never steals pedal press on right (or swapped side).
  - **Mobile Constraint:** Respects Android Edge-to-Edge display cutouts/notches cleanly in landscape mode.
  - **Verification:** Unit tests verify exact non-linearity curve, deadzone clamping, auto-center return, Y-inversion, pedal swap, and zero HUD overlap across all 9 contexts.

**Phase 06 Exit Gate:**
- [ ] All Tasks `06.01`–`06.11` implemented, tested, and ticked `[x]`.
- [ ] Player can walk up, open animated doors, climb inside, and authentically operate all 9 transport classes with full ETS2 input curves.
- [ ] **Phase 06 Complete Status:** `[ ] NOT STARTED` -> Move to Phase 07 ONLY when `11/11` tasks pass.

---

## Phase 07: Articulated Human Character, Mover 2.0 Grounded Locomotion, Cockpit Interaction & Living Pedestrians
**Phase Goal:** Build a real-world articulated skeletal human character with grounded Mover 2.0 locomotion, foot IK, interactive dashboard/cargo controls on foot, and living city pedestrians who obey sidewalks, crosswalks, and weather.
**Dependencies:** Phase 06 Complete `[x]`.

- [ ] **Task 07.01 — Skinned Skeletal Human Rig & GPU Linear-Blend Skinning Shader**
  - **Objective:** Replace any rigid capsule/block person with a real-world anatomical human character (`22`-bone skeleton) and GPU skinning.
  - **UE5.8 Reference:** `USkeletalMeshComponent` + GPU Skin Cache.
  - **Module Targets:** `gwts/render/shaders/SkinnedPbr.kt`, `gwts/character/HumanSkeleton.kt`.
  - **Data & Math:** `22`-bone hierarchy (`Pelvis, Spine, Chest, Neck, Head, L/R Clavicle/UpperArm/Forearm/Hand, L/R Thigh/Shin/Foot`), `mat4 uBones[32]` uploaded via UBO, 4-bone vertex skinning weights.
  - **Runtime Invariant:** Elbows, knees, shoulders, and ankles deform organically during walking, sprinting, stair climbing, and steering wheel turning.
  - **Performance Budget:** Player character `~12k` tris; nearby pedestrians `~4.5k` tris (`LOD0`) / `~1.2k` (`LOD1`), `<= 0.4 ms` skinning cost total.
  - **Asset/Data Spec:** Rigged driver & civilian `.glb` avatars with realistic clothing textures (hi-vis vest, work jacket, jeans, boots, casual coats).
  - **Edge Cases:** First-person mode hides head mesh cleanly while preserving visible arms/legs/torso when looking down inside cab or walking.
  - **Mobile Constraint:** Max `32` bones per character keeps vertex shader uniform footprint tiny for Mali-G57 MC2.
  - **Verification:** Bone-matrix sanity test verifies clean walk, sprint, climb, and steering animation poses with zero mesh tearing.

- [ ] **Task 07.02 — Mover 2.0 Grounded Locomotion, Curb Stepping & Anti-Spin Camera**
  - **Objective:** Ensure on-foot movement feels responsive, grounded, and solid—never sliding like ice, never rotating nearby parked vehicles, and smoothly climbing curbs/stairs.
  - **UE5.8 Reference:** UE5.8 **Mover 2.0** (`UMoverComponent`) Grounded Movement Mode.
  - **Module Targets:** `gwts/character/PlayerMover.kt`.
  - **Data & Math:** Capsule swept collision (`r = 0.32 m`, `h = 1.78 m`) with `0.36 m` auto-step-up for curbs/cab steps, `48°` slope limit, velocity-damped acceleration (`Walk 1.6 m/s`, `Jog 3.4 m/s`, `Sprint 5.6 m/s`), and strictly decoupled camera yaw.
  - **Runtime Invariant:** Player walks freely away from parked vehicles in any direction; looking around NEVER spins or drags parked cars/trucks.
  - **Performance Budget:** `< 0.08 ms` per frame.
  - **Asset/Data Spec:** Grounded footstep surface cadence matching stride velocity (`Walk`, `Sprint`, `StairUp`, `Grass`, `Asphalt`, `Puddle`).
  - **Edge Cases:** Collision slide cleanly glides player along walls, fences, and truck trailers without snagging on corner edges.
  - **Mobile Constraint:** Dedicated left thumbstick movement pad + right-screen drag camera look + Jump/Vault/Sprint/Interact buttons.
  - **Verification:** Automated movement test walks 200 m away from parked truck while orbiting camera `360°`, asserting truck transform delta `== 0.0`.

- [ ] **Task 07.03 — Two-Bone Foot IK & Slope Ground Placement**
  - **Objective:** Plant character feet squarely on uneven hillsides, curbs, stairs, and vehicle running boards without hovering or ankle clipping.
  - **UE5.8 Reference:** Control Rig **Full-Body / Two-Bone Foot IK**.
  - **Module Targets:** `gwts/character/FootIk.kt`.
  - **Data & Math:** Per-foot raycast downward from ankle + analytic Law-of-Cosines two-bone IK solver adjusting pelvis height `min(leftFootDelta, rightFootDelta)` and ankle pitch to match ground normal.
  - **Runtime Invariant:** Standing still on an `18°` hill plants uphill knee bent and downhill foot flush on ground—zero floating toes.
  - **Performance Budget:** Active only on Ring-0 humans (`< 35 m` from camera, `< 0.08 ms`).
  - **Asset/Data Spec:** Foot sole offset (`0.085 m`) calibrated to boot mesh geometry.
  - **Edge Cases:** When seated in cockpit, Foot IK switches smoothly to pedal-resting pose (`Accelerator / Brake / Clutch`).
  - **Mobile Constraint:** Disabled automatically beyond `35 m` (`LOD1` pedestrians use direct pelvis height snap).
  - **Verification:** Slope-stand test on `0°`, `15°`, and stair meshes verifies `|soleY - groundY| <= 0.005 m`.

- [ ] **Task 07.04 — Procedural Hand IK for Steering Wheel, Gearshift, Door Handles & Fuel Nozzle**
  - **Objective:** Animate driver hands gripping the turning steering wheel, shifting gears, grabbing door handles, and holding fuel pump nozzles.
  - **UE5.8 Reference:** Control Rig Aim/Hand IK Constraints.
  - **Module Targets:** `gwts/character/HandIk.kt`, `gwts/character/CockpitPose.kt`.
  - **Data & Math:** Steering rim targets (`±10` & `2` o'clock sockets rotated by `steerWheelAngle`), hand-over-hand blend when `|angle| > 135°`, and 0.35 s reach-to-shifter blend on gear change.
  - **Runtime Invariant:** Driver hands visibly turn the physical steering wheel and pull doors open—never stiff mannequin arms.
  - **Performance Budget:** `< 0.04 ms` for active player driver.
  - **Asset/Data Spec:** Per-vehicle `CockpitSockets` (`wheelLeft`, `wheelRight`, `shifterKnob`, `doorHandle`, `grabRail`).
  - **Edge Cases:** Motorcycles attach both hands rigidly to rotated handlebar grips while leaning body inward.
  - **Mobile Constraint:** Runs solely for player + nearest 4 visible AI drivers inside `30 m`.
  - **Verification:** Cockpit camera inspection confirms synchronized hand-to-wheel rotation and gearshift reach animation.

- [ ] **Task 07.05 — On-Foot World Interaction Raycaster & Radial Context Prompt**
  - **Objective:** Allow players on foot to interact naturally with doors, trailers, fuel pumps, depot dispatchers, switches, and cargo crates.
  - **UE5.8 Reference:** Enhanced Interaction Trace + Focus Highlight.
  - **Module Targets:** `gwts/character/InteractionRaycast.kt`.
  - **Data & Math:** `2.6 m` center-camera sphere-trace querying `INTERACTABLE` layer returning nearest priority target (`Cab Door`, `Trailer Hitch`, `Fuel Nozzle`, `Cargo Pallet`, `Rail Switch`, `Dispatch Terminal`).
  - **Runtime Invariant:** Crisp contextual prompt (`[Open Driver Door]`, `[Refuel Diesel]`, `[Inspect Tire]`, `[Enter Terminal]`) appears only when within real reach.
  - **Performance Budget:** `1` raycast/frame (`< 0.005 ms`).
  - **Asset/Data Spec:** Subtle outline/emissive rim pulse on hovered handle/nozzle.
  - **Edge Cases:** Walking near a vehicle offers multi-action toggle (`Open Door` vs `Enter Cab` vs `Open Cargo Bay`).
  - **Mobile Constraint:** Large thumb-friendly `[INTERACT]` action button appears cleanly on right HUD edge.
  - **Verification:** Walk-around interaction suite triggers every world prompt type cleanly without false triggers through solid walls.

- [ ] **Task 07.06 — Physical Walk-Around Pre-Trip Inspection, Fueling & Cargo Handling**
  - **Objective:** Bring real-world trucking immersion on foot: pump fuel manually, inspect engine/tires, couple trailer hoses, and load warehouse pallets.
  - **UE5.8 Reference:** Interactive Actor Components & Attachment Sockets.
  - **Module Targets:** `gwts/world/WalkaroundTasks.kt`.
  - **Data & Math:** Fuel nozzle hose Bezier curve from dispenser to tank cap (`Hold to Pump` metering liters & € cost live), tire tread/pressure check popup, manual jack/pallet interaction at dock doors.
  - **Runtime Invariant:** Refueling requires parking near pump, stepping out (or pump-side reach), opening cap, and filling tank physically rather than magic menu clicks.
  - **Performance Budget:** `< 0.05 ms` active only during fueling/inspection.
  - **Asset/Data Spec:** Fuel nozzle `.glb`, coiled catenary hose ribbon, pallet jack `.glb`, and inspection clipboard UI overlay.
  - **Edge Cases:** Driving away while hose is still plugged triggers breakaway safety disconnect + small repair fine.
  - **Mobile Constraint:** Hose curve renders as 12-segment lightweight ribbon strip.
  - **Verification:** Complete fuel station stop (Park -> Exit -> Grab Nozzle -> Pump 120L -> Replace Nozzle -> Drive) passes cleanly.

- [ ] **Task 07.07 — Mass-Driven Living Pedestrian AI (Sidewalks, Crosswalks & Schedules)**
  - **Objective:** Populate city sidewalks, bus stops, train stations, and ferry terminals with hundreds of realistic walking people who behave like real life.
  - **UE5.8 Reference:** **Mass Framework** + **MetaHuman Crowd** mobile LOD pipeline.
  - **Module Targets:** `gwts/ai/PedestrianMass.kt`.
  - **Data & Math:** SoA arrays for `500` regional pedestrians (`posX, posZ, velX, velZ, yaw, state, gaitPhase, outfitId`), sidewalk lane graph, RVO2 social-force collision avoidance, and crosswalk traffic-light state checks.
  - **Runtime Invariant:** Pedestrians stay strictly on sidewalks and crosswalks, stop at Red pedestrian signals, look both ways before crossing, and step back if a truck approaches.
  - **Performance Budget:** `< 0.45 ms` CPU for `500` active pedestrians; `<= 8` instanced/batched draw calls for distant crowd (`LOD1/LOD2`).
  - **Asset/Data Spec:** `12` diverse civilian/worker appearances (coats, suits, backpacks, hi-vis dockworkers) + umbrella prop on rainy days.
  - **Edge Cases:** Pedestrian struck by reckless player vehicle triggers realistic physics ragdoll/fall impulse, emergency siren alert, and heavy legal penalty.
  - **Mobile Constraint:** Only closest `28` pedestrians run full 22-bone GPU skinning (`LOD0`); `28–150 m` use baked Vertex-Animation Texture (VAT) walk cycles (`1` draw call per archetype).
  - **Verification:** City intersection observation test confirms pedestrians wait on Red, cross cleanly on Green, and never walk inside buildings or car bodies.

- [ ] **Task 07.08 — Pedestrian Time-of-Day Density, Weather Reactions & Ambient Life**
  - **Objective:** Make cities feel alive—busy morning commuters, afternoon shoppers, umbrellas in rain, and quiet late-night streets.
  - **UE5.8 Reference:** Mass Spawner Curves driven by `WorldClock` & `WeatherSystem`.
  - **Module Targets:** `gwts/ai/CrowdScheduler.kt`.
  - **Data & Math:** Target pedestrian density multiplier curve by hour (`03:00 -> 0.12`, `08:30 -> 0.95`, `13:00 -> 1.0`, `22:00 -> 0.35`) + rain shelter-seeking behavior (`walkSpeed * 1.35`, open umbrella flag).
  - **Runtime Invariant:** Crowd population shifts organically over the 1-hour day-night cycle without sudden pop-in spawns inside player sightline.
  - **Performance Budget:** Spawn/despawn strictly outside `95 m` camera radius or behind buildings (`< 0.05 ms`).
  - **Asset/Data Spec:** Open umbrella `.glb` socketed cleanly to pedestrian right hand during rain/snow.
  - **Edge Cases:** Bus-stop waiting queues organically fill when buses approach and empty onto boarding coaches.
  - **Mobile Constraint:** Caps night crowd early to prioritize night streetlight & headlight GPU budget.
  - **Verification:** 24-hour city plaza timelapse verifies smooth rush-hour peak, rain umbrella deployment, and quiet night transition.

- [ ] **Task 07.09 — Visible Articulated AI Drivers Inside Passing Cars, Trucks & Buses**
  - **Objective:** Ensure oncoming and overtaking vehicles are not empty ghost cars—drivers sit visibly behind steering wheels.
  - **UE5.8 Reference:** Lightweight Seated Character Socket Attachment.
  - **Module Targets:** `gwts/ai/AiDriverVisuals.kt`.
  - **Data & Math:** Attaches low-cost seated driver upper-body rig inside every Ring-0 (`< 65 m`) AI vehicle cabin oriented to steering angle.
  - **Runtime Invariant:** Looking through windshields of passing sedans, buses, and trucks reveals real seated drivers and bus passengers.
  - **Performance Budget:** `< 0.1 ms` batched with vehicle exterior pass.
  - **Asset/Data Spec:** `4` low-poly driver bust variants (`600` tris each) sharing pedestrian texture atlas.
  - **Edge Cases:** Automated freight trains show cab engineer silhouette; parked empty cars remain visibly unoccupied.
  - **Mobile Constraint:** Automatically culls interior drivers beyond `65 m` where tinted glass takes over.
  - **Verification:** Windshield camera inspection across passing AI traffic confirms seated drivers with zero roof/door clipping.

- [ ] **Task 07.10 — Character Physics Collision vs Moving Vehicles & Platforms**
  - **Objective:** Guarantee solid rigid interaction between walking humans and moving trucks, buses, trains, and ships—never clipping through hoods or falling off ferry decks.
  - **UE5.8 Reference:** Mover 2.0 Moving Base Tracking + Capsule Push-Out.
  - **Module Targets:** `gwts/character/MovingPlatformTracker.kt`.
  - **Data & Math:** Moving base delta transform inheritance (`baseBodyId` for ferry decks, bus aisles, flatbed trailers) + velocity-coupled capsule depenetration against moving AI bumpers.
  - **Runtime Invariant:** Walking on a sailing ferry or parked flatbed trailer keeps player firmly planted on deck; walking into a moving car bumper physically pushes/blocks the player.
  - **Performance Budget:** `< 0.05 ms`.
  - **Asset/Data Spec:** `WALKABLE_VEHICLE` collider tag for ferry car-decks, bus interiors, and van cargo bays.
  - **Edge Cases:** Stepping off moving ferry ramp onto solid quay cleanly detaches moving-base pointer in 1 frame.
  - **Mobile Constraint:** Uses continuous swept capsule check against fast vehicles.
  - **Verification:** Ferry deck walk + moving AI car bump tests confirm zero pass-through and stable deck footing while vessel turns.

- [ ] **Task 07.11 — Grounded Character Audio Footsteps, Breathing & Cloth Foley**
  - **Objective:** Sync crisp real-world footstep audio (asphalt, gravel, steel ferry deck, grass, puddle splash) to actual animation foot-plant frames.
  - **UE5.8 Reference:** AnimNotify Foot-Plant Events -> Spatial Audio.
  - **Module Targets:** `gwts/character/FootstepEvents.kt`.
  - **Data & Math:** Stride phase crossing (`0.0`, `0.5`) queries `SampleGroundSurface()` at foot position and triggers material-matched transient sample with ±8% pitch variation.
  - **Runtime Invariant:** Zero phantom footsteps when standing still or sliding down steep cliffs; puddle splashes play when stepping in rain puddles.
  - **Performance Budget:** `< 0.02 ms`.
  - **Asset/Data Spec:** Compressed Vorbis/Opus footstep bank (`Asphalt`, `Concrete`, `Gravel`, `Grass`, `MetalDeck`, `WaterSplash`).
  - **Edge Cases:** Climbing metal truck ladder steps plays distinct metallic rung clank.
  - **Mobile Constraint:** Pooled audio voices capped to `4` simultaneous footstep transients.
  - **Verification:** Walk/sprint surface transition test (Asphalt -> Grass -> Steel Ferry Deck) confirms exact cadence & surface sound match.

**Phase 07 Exit Gate:**
- [ ] All Tasks `07.01`–`07.11` implemented, tested, and ticked `[x]`.
- [ ] Player walks smoothly with foot IK, never spins parked vehicles, interacts with fuel/cargo/doors on foot, and living crowds obey traffic signals at >= 60 FPS.
- [ ] **Phase 07 Complete Status:** `[ ] NOT STARTED` -> Move to Phase 08 ONLY when `11/11` tasks pass.

---

## Phase 08: Mass-Scale Autonomous World Simulation — Smart Road Traffic, Scheduled Trains, Ships & Air Corridors
**Phase Goal:** Bring the entire 20×20 km Europe world alive with intelligent traffic AI that respects stop lines, brakes behind players, and overtakes safely—plus scheduled trains, coastal cargo ships/ferries, and commercial air traffic.
**Dependencies:** Phase 07 Complete `[x]`.

- [ ] **Task 08.01 — Mass-Style Data-Oriented (SoA) Regional Traffic Manager**
  - **Objective:** Simulate hundreds of vehicles across the 20×20 km road network seamlessly using LOD-tiered physics & kinematics.
  - **UE5.8 Reference:** UE5.8 **Mass Framework** (`MassEntity`, `MassTraffic` LOD zones).
  - **Module Targets:** `gwts/ai/TrafficMassManager.kt`.
  - **Data & Math:** Flat SoA arrays (`250` active regional vehicles): `Ring0 (<90 m)` runs full 4-wheel suspension & rigid colliders; `Ring1 (90–350 m)` runs bicycle kinematics + terrain clamp; `Ring2 (>350 m)` runs 1D lane spline scalars.
  - **Runtime Invariant:** Zero visible traffic pop-in; vehicles entering `90 m` promote smoothly to full rigid-body physics preserving exact speed & heading.
  - **Performance Budget:** `< 0.85 ms` CPU for `250` AI vehicles across all LOD tiers.
  - **Asset/Data Spec:** Weighted vehicle pool (50% sedans/vans, 25% semi-trucks/box trucks, 10% buses, 10% motorcycles, 5% service vehicles).
  - **Edge Cases:** Crashed/stuck AI cars off-lane cleanly activate hazard blinkers and despawn only after out of player view `> 30 s`.
  - **Mobile Constraint:** Caps max simultaneous `Ring0` physics AI vehicles to `18` nearest camera (scalable by Settings Tab 2 Traffic Density).
  - **Verification:** Highway traffic density benchmark with `250` vehicles holds `< 1.0 ms` AI tick and target FPS.

- [ ] **Task 08.02 — Multi-Raycast Hazard Sensing & Intelligent Car-Following (IDM)**
  - **Objective:** Make AI cars and trucks respect the player and each other—never blindly rear-ending stopped player trucks or driving through obstacles.
  - **UE5.8 Reference:** MassTraffic Obstacle Avoidance + Intelligent Driver Model (IDM).
  - **Module Targets:** `gwts/ai/TrafficIdm.kt`.
  - **Data & Math:** 5-fan forward/diagonal raycasts (`0°, ±12°, ±28°` out to `110 m`) + exact spline lane-occupancy buffer driving continuous IDM acceleration `a = a_max * [1 - (v/v0)^4 - (s*/s)^2]`.
  - **Runtime Invariant:** AI traffic smoothly detects a parked or slow player vehicle ahead, lights brake lamps early, and stops safely `3.5–5.0 m` behind bumper.
  - **Performance Budget:** `< 0.35 ms` across all nearby AI drivers.
  - **Asset/Data Spec:** Per-archetype reaction time & braking deceleration (`Truck: 4.5 m/s²`, `Sedan: 7.5 m/s²`).
  - **Edge Cases:** Sudden player cut-in triggers emergency AI horn + hard ABS braking + hazard lights if near-miss.
  - **Mobile Constraint:** Distant `Ring2` traffic uses O(1) spline arc-distance gaps instead of 3D raycasts.
  - **Verification:** Automated test parking player semi-truck across active highway lane confirms 20/20 oncoming AI vehicles brake cleanly with `0` rear-end collisions.

- [ ] **Task 08.03 — Lane-Change & Safe Passing-Lane Overtaking Solver**
  - **Objective:** Enable faster sedans and empty trucks to indicate, check blind spots, pull into the passing lane, overtake slow player trucks, and merge back right.
  - **UE5.8 Reference:** MOBIL Lane-Change Model on Multi-Lane Splines.
  - **Module Targets:** `gwts/ai/TrafficOvertake.kt`.
  - **Data & Math:** Evaluates incentive (`v_curr < 0.78 * v_desired` for `> 2.5 s`) + safety gap check (`frontClear > 28 m`, `rearClear > 22 m` in target left lane, or clear oncoming view on 2-lane highway), engages left turn signal `1.2 s` before smooth quintic lateral lane transition.
  - **Runtime Invariant:** AI vehicles cleanly overtake slow uphill semi-trucks on European motorways and 2-lane roads without sideswiping or aborting mid-pass safely if oncoming headlights appear.
  - **Performance Budget:** `< 0.15 ms`.
  - **Asset/Data Spec:** Animated left/right amber turn-signal emissives synced to lane-change intent.
  - **Edge Cases:** Player accelerating during overtake prompts AI to either complete pass decisively or drop back safely into right lane.
  - **Mobile Constraint:** Evaluated at `10 Hz` staggered across AI vehicles.
  - **Verification:** Slow-truck highway cruise test (`45 km/h` in `100 km/h` zone) logs `> 15` clean AI overtakes with zero sideswipes.

- [ ] **Task 08.04 — Intersection Signals, Roundabout Yielding & Level-Crossing Compliance**
  - **Objective:** Enforce real-world European right-of-way rules across traffic lights, roundabouts, highway merges, and active railway crossings.
  - **UE5.8 Reference:** MassTraffic Intersection Zone Reservation & Signal Controller.
  - **Module Targets:** `gwts/ai/IntersectionController.kt`.
  - **Data & Math:** Synchronized phase state machine (`NS_GREEN -> NS_AMBER -> ALL_RED -> EW_GREEN -> ...`), roundabout circulating-priority yield raycasts, and railway approach block signal triggering flashing red lights & lowering boom gates `14 s` before train arrival.
  - **Runtime Invariant:** Both AI cars AND AI trucks stop cleanly behind white stop bars on Red lights, yield to circulating roundabout traffic, and halt behind lowered railway gates.
  - **Performance Budget:** `< 0.12 ms`.
  - **Asset/Data Spec:** Visual traffic light emissives + railway crossing bell audio & twin alternating red warning lamps.
  - **Edge Cases:** Emergency priority clearance clears vehicles trapped inside intersection box during `ALL_RED` clearance interval (`2.0 s`).
  - **Mobile Constraint:** Signal timers run globally by junction ID regardless of visual culling.
  - **Verification:** Intersection & railway crossing soak test confirms `0` AI red-light runs and `0` train-vs-AI-car collisions.

- [ ] **Task 08.05 — Automated Continental Freight & Express Train Timetable Engine**
  - **Objective:** Run multiple freight and passenger trains continuously on realistic European timetable loops with block signaling and station stops.
  - **UE5.8 Reference:** Deterministic Timetable Spline Follower + Block Signal Graph.
  - **Module Targets:** `gwts/ai/RailScheduler.kt`.
  - **Data & Math:** Rail network partitioned into `800 m` signaling blocks (`OCCUPIED / CAUTION / CLEAR`), scheduled station dwell timers (`45 s` in-game), automatic braking curves into stations, and level-crossing trigger broadcasts.
  - **Runtime Invariant:** Trains never collide with each other on shared mainlines; crossing bells & gates close before every train passes and reopen cleanly after rear wagon clears.
  - **Performance Budget:** `< 0.15 ms` for `8` active continental train consists.
  - **Asset/Data Spec:** Regional Express Passenger Train (`4` coaches), Heavy Intermodal Container Train (`10` flatcars), Tanker Freight Train (`8` tankers).
  - **Edge Cases:** If player parks a truck illegally across a railway track, approaching AI train sounds warning horn and triggers emergency brakes.
  - **Mobile Constraint:** Distant train consists render as `LOD2` merged ribbons until inside `650 m`.
  - **Verification:** Full-hour timetable soak test confirms trains complete continuous loops, pause at stations, and trigger crossing gates accurately.

- [ ] **Task 08.06 — Automated Maritime Ferries, River Barges & Coastal Container Ships**
  - **Objective:** Schedule Ro-Ro ferries crossing sea/estuary channels alongside coastal cargo ships and river barges completing maritime trade routes.
  - **UE5.8 Reference:** Maritime Spline Autopilot + Port Docking Berths.
  - **Module Targets:** `gwts/ai/MaritimeScheduler.kt`.
  - **Data & Math:** Port-to-port shipping lanes with approach deceleration, tug/thruster berthing alignment, stern ramp lower/dwell window (`20 s` real / `50 min` game time), ramp raise, and departure horn.
  - **Runtime Invariant:** Player trucks can drive onto AI-scheduled ferries during dock dwell windows and ride across the strait seamlessly without glitching.
  - **Performance Budget:** `< 0.12 ms` for `10` active vessels.
  - **Asset/Data Spec:** Coastal Ro-Ro Ferry, Container Feeder Ship, Bulk River Barge `.glb` meshes with dynamic water wake emitters.
  - **Edge Cases:** If player misses sailing, live HUD/SatNav displays next ferry ETA countdown accurately.
  - **Mobile Constraint:** Far-camera renders container ships across the `20 km` horizon cleanly with navigation lights at night.
  - **Verification:** Timed port arrival & AI ferry crossing test confirms clean ramp alignment, zero truck deck-slip, and punctual departure.

- [ ] **Task 08.07 — Automated Air Traffic Corridors, Airport Landings & High-Altitude Contrails**
  - **Objective:** Fill European skies with commercial jets cruising along high-altitude airways, landing on airport ILS approaches, and taxiing to gates.
  - **UE5.8 Reference:** Spline Flight Corridor + Runway Occupancy Arbiter.
  - **Module Targets:** `gwts/ai/AirTrafficAi.kt`.
  - **Data & Math:** 3D cubic flight paths (`Cruise 3,200 m -> Descent Glideslope 3° -> Flare -> Rollout -> Taxiway -> Gate Hold -> Takeoff`), runway clearance lock, dynamic landing gear extension below `400 m` AGL, and fading ribbon contrails at cruise altitude.
  - **Runtime Invariant:** Two airliners never land simultaneously on the same runway; landing gear touches pavement cleanly without sinking.
  - **Performance Budget:** `< 0.10 ms` for `12` regional/high-altitude aircraft.
  - **Asset/Data Spec:** Narrowbody Airliner (`A320`-class) & Cargo Turboprop `.glb` with flashing red/green navigation & white strobe beacons.
  - **Edge Cases:** Player flying near airport glideslope receives ATC proximity warning on radio HUD.
  - **Mobile Constraint:** Cruise airliners visible from ground in Far Camera render as sleek low-poly LOD + glowing beacon + fading contrail ribbon.
  - **Verification:** 20-minute airport observation test confirms continuous safe takeoffs, landings, taxi loops, and overhead cruise contrails.

- [ ] **Task 08.08 — Dynamic Traffic Patterns by Time-of-Day & Weather Conditions**
  - **Objective:** Modulate traffic volume, vehicle mix, speeds, and headlight usage authentically across rush hour, midnight, fog, and rain.
  - **UE5.8 Reference:** Data-Driven Environment Curves feeding Mass Spawners.
  - **Module Targets:** `gwts/ai/TrafficPatterns.kt`.
  - **Data & Math:** Hourly density multiplier (`07:30–09:30` & `16:30–18:30` commuter peaks, `01:00–04:30` freight-heavy night highways), weather speed reduction (`Rain: 0.85x`, `Heavy Fog: 0.65x`, `Snow/Ice: 0.60x`) with increased following headways (`1.8 s -> 2.8 s`).
  - **Runtime Invariant:** Heavy rain/fog visibly slows AI speeds and switches on headlights/taillights during daytime storms just like real European highways.
  - **Performance Budget:** `< 0.02 ms`.
  - **Asset/Data Spec:** Dynamic headlight/foglight flag synced to `WorldClock` + `WeatherSystem`.
  - **Edge Cases:** Rush hour traffic builds realistic slow-moving queues at major city highway exits without deadlocking.
  - **Mobile Constraint:** Rush-hour cap still respects device tier max `Ring0` physics cap.
  - **Verification:** Day-to-night + Storm weather sweep verifies AI speed drop, increased spacing, and automatic daylight fog headlights.

- [ ] **Task 08.09 — Emergency Response, Traffic Fines & Roadside Breakdowns**
  - **Objective:** Enforce real-world driving laws (speed cameras, red lights, collisions, headlights at night) with realistic European fines and traffic responses.
  - **UE5.8 Reference:** Rule Arbiter + Trigger Volume Listeners.
  - **Module Targets:** `gwts/world/TrafficLawSystem.kt`.
  - **Data & Math:** Speed radar zones along highways/cities, intersection red-light line sensors, headlight-at-night detector, collision fault estimator (`victim` vs `at-fault` based on lane/velocity).
  - **Runtime Invariant:** Running a red light or speeding past a radar flashes camera strobe and deducts authentic Euro fine (`€120–€450`) without breaking simulation flow.
  - **Performance Budget:** `< 0.03 ms`.
  - **Asset/Data Spec:** Roadside speed camera gantry `.glb` with white flash light pulse.
  - **Edge Cases:** Respects Settings Tab 4 `"Traffic Offenses: On/Off"` toggle cleanly.
  - **Mobile Constraint:** Lightweight event notifications displayed cleanly via non-blocking top banner.
  - **Verification:** Speed-trap & red-light violation tests confirm accurate detection and zero false fines on green/legal speed.

- [ ] **Task 08.10 — Multimodal Port & Rail Yard Crane / Forklift Activity**
  - **Objective:** Animate port container cranes, reach stackers, and depot forklifts moving freight around terminals so logistics hubs feel truly alive.
  - **UE5.8 Reference:** Local Kinematic Prop Sequencers.
  - **Module Targets:** `gwts/ai/TerminalMachinery.kt`.
  - **Data & Math:** Deterministic crane trolley/spreader cycles lifting ISO containers from ship bays to dock stack slots (`Cull > 350 m`).
  - **Runtime Invariant:** Animated gantry cranes carry solid colliders on legs/spreaders and never clip through docked ships.
  - **Performance Budget:** `< 0.05 ms` total when inside port/rail terminal cell.
  - **Asset/Data Spec:** Ship-to-shore gantry crane `.glb`, rail yard straddle carrier, warehouse forklift.
  - **Edge Cases:** Cargo bay assigned to player temporarily clears yard forklift traffic from player's backing slot.
  - **Mobile Constraint:** Pauses machinery kinematics completely when player is outside port cell.
  - **Verification:** Port arrival check confirms synchronized crane container cycles alongside Ro-Ro ship docking.

- [ ] **Task 08.11 — Global World Traffic Stress & Anti-Deadlock Watchdog**
  - **Objective:** Guarantee 100% deadlock-free traffic flow over multi-hour sessions across every junction, roundabout, and merge ramp.
  - **UE5.8 Reference:** MassTraffic Deadlock Detection & Resolution Pass.
  - **Module Targets:** `gwts/ai/TrafficWatchdog.kt`.
  - **Data & Math:** Tracks stationary time at non-red-signal zones; resolves rare mutual roundabout standoffs via deterministic priority tie-break (`vehicleId` yield) or graceful off-camera recycle after `25 s`.
  - **Runtime Invariant:** City roundabouts and highway merges never permanently freeze into gridlock over multi-hour play sessions.
  - **Performance Budget:** `< 0.02 ms` (`1 Hz` staggered sweep).
  - **Asset/Data Spec:** Telemetry counter logging `deadlocksResolved` in profiler HUD.
  - **Edge Cases:** Player intentionally blocking an intersection triggers honking & rerouting attempts before peaceful despawn behind camera.
  - **Mobile Constraint:** Negligible CPU footprint.
  - **Verification:** Automated 60-minute accelerated 10× simulation soak test across the entire 20×20 km map confirms `0` permanent gridlocks.

**Phase 08 Exit Gate:**
- [ ] All Tasks `08.01`–`08.11` implemented, tested, and ticked `[x]`.
- [ ] Road traffic brakes, yields, and overtakes cleanly; trains, ships, and airplanes operate continuously on schedule at target FPS.
- [ ] **Phase 08 Complete Status:** `[ ] NOT STARTED` -> Move to Phase 09 ONLY when `11/11` tasks pass.

---

## Phase 09: SCS Software-Style Career Onboarding, Returning-Driver Flow, Settings Persistence & Freight Economy
**Phase Goal:** Implement authentic SCS Software-style game entry (new players create their company/driver profile and spawn on foot in their starting depot—while returning players resume directly), atomic persistence of all 5 ETS2 Settings categories per profile, plus deep logistics economics, fuel/maintenance, and cargo physics.
**Dependencies:** Phase 08 Complete `[x]`.

- [ ] **Task 09.01 — Persistent Career Profile & 5-Category Settings Storage (Atomic Save)**
  - **Objective:** Save complete career state AND all 5 ETS2-style Settings categories (`Account/Profile`, `Graphics/Lighting/Color`, `Controls/Sensitivity`, `Gameplay/Realism`, `Audio Mixers`) per driver profile atomically.
  - **UE5.8 Reference:** `USaveGame` Versioned Atomic Serialization.
  - **Module Targets:** `gwts/career/CareerRepository.kt`, `gwts/career/SettingsRepository.kt`, `gwts/world/SaveState.kt`.
  - **Data & Math:** Versioned schema (`v2`) written atomically via temp-file + `fsync` + rename (`gwts_profile_N.json`) storing bank balance, XP/level, fleet, fuel, wear, active contract, world coords, plus full `GwtsUserSettings` struct across all 5 tabs!
  - **Runtime Invariant:** Auto-saves cleanly at job completion, Settings Apply, refueling, depot entry, and `onPause()` with zero UI hitch.
  - **Performance Budget:** Background coroutine write `< 12 ms`.
  - **Asset/Data Spec:** Supports 3 independent driver profile slots (`Profile 1..3`) with isolated careers and per-driver Settings.
  - **Edge Cases:** Corrupted backup recovery keeps `.bak` fallback automatically and migrates `v1` saves seamlessly.
  - **Mobile Constraint:** Stored inside `context.filesDir` scoped storage requiring zero external storage permissions.
  - **Verification:** Save/kill-process/restart integration test restores exact coordinates, fuel, cargo, Euro balance, and all 5 Settings tab values identically.

- [ ] **Task 09.02 — First-Time Player Onboarding Wizard (SCS Software ETS2 Style)**
  - **Objective:** Give brand-new players a realistic, grounded launch: Company Creation -> Driver Avatar & Logo -> Select European HQ City Depot -> Guided Walk-In & First Quick Job.
  - **UE5.8 Reference:** Career Launch Flow -> Spawn at HQ Depot `PlayerStart` On Foot.
  - **Module Targets:** `gwts/ui/OnboardingFlow.kt`, `gwts/ui/CompanySetupScreen.kt`.
  - **Data & Math:** `isFirstTimePlayer == true` routes cleanly after splash into: (1) Driver Name & Avatar, (2) Company Name & Emblem, (3) Choose Starting Hub City (`Berlin`, `Paris`, `Rotterdam`, `Zurich`, `Milan`, `Calais`), (4) Spawn ON FOOT inside your HQ Depot yard facing the Dispatch Office & assigned Starter Quick-Job Truck.
  - **Runtime Invariant:** New players NEVER spawn inside a randomly moving vehicle. They walk up to their starter rig, inspect/accept the dispatch clipboard, open the cab door, climb in, start the engine, and begin their first haul.
  - **Performance Budget:** Seamless 3D yard background preloaded while player completes final HQ confirmation.
  - **Asset/Data Spec:** Starter Depot courtyard with dispatch cabin, fuel drum, parked starter Scania/Van, and subtle guided waypoint markers.
  - **Edge Cases:** Optional `"Skip Tutorial Hints"` button keeps experienced ETS2 players moving fast while preserving on-foot depot immersion.
  - **Mobile Constraint:** Crisp landscape wizard UI legible on 6.67" 1080×2400 OLED screens.
  - **Verification:** Fresh-install instrumentation test runs complete onboarding -> spawns on foot in selected HQ yard -> enters starter truck -> starts first job.

- [ ] **Task 09.03 — Returning Player Launchpad, Direct-Resume Flow & Profile/Settings Hydration**
  - **Objective:** Respect returning players' time like ETS2's Launchpad—offering `"Continue Career"` (hydrating all 5 saved Settings categories into engine shaders/InputMapper/Audio immediately before resume) alongside Profile Switcher & Hub menus.
  - **UE5.8 Reference:** Profile-Aware Entry State Machine & Subsystem Settings Hydration.
  - **Module Targets:** `gwts/ui/LaunchpadScreen.kt`, `gwts/career/SessionRouter.kt`.
  - **Data & Math:** Detects saved profile -> hydrates `TargetFpsMode`, `PostColorParams`, `ControlSettings`, `RealismRules`, and `AudioMixers` into `EngineBridge` -> presents sleek Launchpad card with `[CONTINUE DRIVE]`, `[FREIGHT MARKET]`, `[FLEET GARAGE]`, `[WORLD MAP]`, `[SETTINGS]`, and `[FREE ROAM / AR]`.
  - **Runtime Invariant:** Returning player who closed app mid-haul resumes right back inside their truck with saved FPS, color grading, control curves, trailer, fuel, and route intact!
  - **Performance Budget:** Resume load `< 2.5 s` using targeted cell preload around saved `(x, z)`.
  - **Asset/Data Spec:** Live 3D blurred garage turntable or paused cab backdrop behind Launchpad UI.
  - **Edge Cases:** If saved vehicle was mid-flight or submerged, safe recovery snaps cleanly to nearest runway apron or berth dock if unsafe.
  - **Mobile Constraint:** Pre-warms shaders concurrently during Launchpad screen display.
  - **Verification:** Save mid-highway haul with custom FPS/Sensitivity/Exposure -> restart app -> tap `[CONTINUE DRIVE]` verifies exact restoration of cab, cargo, GPS, and all 5 Settings categories.

- [ ] **Task 09.04 — European Freight Market, Multimodal Contracts & Dispatch Board**
  - **Objective:** Generate realistic road, rail, ferry-linked, and air-cargo contracts across all European depots, factories, farms, ports, and airports.
  - **UE5.8 Reference:** Economy Contract Generator + Route Cost Evaluator.
  - **Module Targets:** `gwts/economy/FreightMarket.kt`, `gwts/ui/FreightMarketScreen.kt`.
  - **Data & Math:** Contract generator pairing origin/destination hubs, cargo class (`Timber`, `Refrigerated Pharma`, `Fuel Tanker`, `Auto Parts`, `ISO Containers`, `Bus Passengers`, `Air Express`), mass (`2t–28t`), distance (`km`), deadline, fragile/ADR bonus, and mode (`Quick Job` vs `Freight Market` vs `Multimodal Transfer`).
  - **Runtime Invariant:** Selecting a contract places physical trailer/cargo at origin dock bay and sets turn-by-turn SatNav route automatically.
  - **Performance Budget:** `< 1 ms` contract pool refresh (`25` active regional contracts).
  - **Asset/Data Spec:** Cargo icons, ADR hazard placards, and real-world European company brands (`EuroHaul`, `NordicTimber`, `AlpineTrans`, `PortLink`, `VeloceAir`).
  - **Edge Cases:** Late delivery reduces payout proportionately without instant mission fail; damaged cargo deducts repair claim cleanly.
  - **Mobile Constraint:** Filterable by Transport Type (`Semi-Truck`, `Van`, `Bus`, `Train`, `Ship`, `Plane`).
  - **Verification:** End-to-end contract test: Accept Job -> Drive to Origin -> Couple Trailer -> Haul 8 km -> Dock Back-In -> Unload -> Verify Euro & XP payout.

- [ ] **Task 09.05 — Physical Cargo Weight, Center-of-Gravity Shift & Loading Bay Precision**
  - **Objective:** Make cargo weight tangibly affect braking distance, hill climbs, suspension squat, and trailer roll stability—plus reward real backing-up precision at docks.
  - **UE5.8 Reference:** Dynamic Rigid-Body Inertia & CoG Offset Update.
  - **Module Targets:** `gwts/economy/CargoLoader.kt`, `gwts/physics/CargoInertia.kt`.
  - **Data & Math:** Coupling `26t` timber trailer shifts combined `CoG` higher and rearward, compressing rear tractor suspension springs and requiring low manual gears on `7%` Alpine climbs; dock delivery scores `Alignment Angle` & `Bumper Clearance`.
  - **Runtime Invariant:** Empty tractor pulls briskly; `28t` loaded trailer visibly compresses tires/springs and demands careful downhill retarder control.
  - **Performance Budget:** `< 0.02 ms` on load/unload event.
  - **Asset/Data Spec:** Visual cargo props inside open flatbeds/vans/containers matching selected contract cargo.
  - **Edge Cases:** Uneven parcel stacking inside delivery van subtly biases left/right suspension roll.
  - **Mobile Constraint:** Precomputed inertia tensor scaling by loaded cargo mass.
  - **Verification:** Hill-climb & braking comparison test verifies `28t` loaded truck takes ~1.9× longer to climb & stop than bobtail tractor.

- [ ] **Task 09.06 — Realistic Fuel, AdBlue, Electricity & Toll/Ferry Operating Costs**
  - **Objective:** Simulate authentic fuel consumption (`L/100km`) driven by engine load, RPM, incline, and cargo weight—plus toll booths and ferry tickets.
  - **UE5.8 Reference:** Powertrain Fuel Consumption Integrator & Economic Ledger.
  - **Module Targets:** `gwts/economy/FuelLedger.kt`, `gwts/world/TollSystem.kt`.
  - **Data & Math:** Instant fuel flow `m_dot = BSFC(rpm, load) * powerKW`, realistic tank sizes (`Semi: 1,200 L`, `Van: 90 L`, `Car: 60 L`, `Train: 4,000 L`, `Plane: 2,500 L`), European diesel price `€1.68/L`, motorway toll distance pricing, and Ro-Ro ferry crossing fares.
  - **Runtime Invariant:** Climbing Alpine passes with `26t` burns realistic `~48 L/100km`, whereas empty highway cruise burns `~24 L/100km` (when Realism Fuel toggle is On).
  - **Performance Budget:** `< 0.01 ms`.
  - **Asset/Data Spec:** Interactive fuel island canopies & automated motorway toll plazas across Europe.
  - **Edge Cases:** Refueling warns if player lacks Euros and offers emergency company overdraft loan.
  - **Mobile Constraint:** Fuel telemetry synced live to dashboard gauge needle & HUD bar.
  - **Verification:** 10 km weighted vs unweighted fuel-burn test confirms proportional fuel consumption & gauge drop.

- [ ] **Task 09.07 — Vehicle Maintenance, Mechanical Wear, Engine Overheat & Service Bays**
  - **Objective:** Track engine, transmission, brake pad, and tire wear over kilometers driven and collisions, with realistic symptoms and workshop repairs.
  - **UE5.8 Reference:** Component Health State & Service Station Trigger.
  - **Module Targets:** `gwts/economy/MaintenanceSystem.kt`, `gwts/ui/WorkshopScreen.kt`.
  - **Data & Math:** Per-component wear `[0..100%]`: worn tires reduce wet grip `mu`; worn gearbox causes occasional missed shift/crunch; damaged engine caps peak torque & raises coolant temp; worn brakes fade on long Alpine descents.
  - **Runtime Invariant:** Driving into any glowing green/blue Service Wrench Bay lets player repair/upgrade engine, gearbox, chassis, and tires with itemized Euro invoices.
  - **Performance Budget:** `< 0.02 ms`.
  - **Asset/Data Spec:** Roadside service workshop garages in every hub city with drive-through inspection pits.
  - **Edge Cases:** Severe collision (`engineHealth < 15%`) stalls truck safely and offers `[Call Tow & Recovery]` to nearest workshop.
  - **Mobile Constraint:** Clear warning icons illuminate on cab dashboard when wear crosses `35%` or `70%`.
  - **Verification:** Induced brake-fade & tire-wear test confirms measurable stopping-distance increase until workshop repair restores 100%.

- [ ] **Task 09.08 — Fleet Dealership, Vehicle Ownership, Garages & AI Hired Drivers**
  - **Objective:** Allow players to buy trucks, vans, cars, buses, motorcycles, boats, and aircraft, expand multi-bay garages, and hire AI drivers for passive income.
  - **UE5.8 Reference:** Company Progression & Fleet Ownership Manager.
  - **Module Targets:** `gwts/career/FleetManager.kt`, `gwts/ui/DealershipScreen.kt`.
  - **Data & Math:** Dealership catalog across all 9 transport classes with engine/chassis/paint customization; garage slots (`1 -> 3 -> 5` bays per city); hired AI drivers execute background simulated trips per in-game day generating net profit/loss reports.
  - **Runtime Invariant:** Purchased vehicles physically park in player's HQ garage bay so you can walk around your own fleet and hop into any vehicle you own.
  - **Performance Budget:** Background AI driver ledger runs once per in-game hour (`< 0.05 ms`).
  - **Asset/Data Spec:** Sleek 3D showroom preview / garage yard viewer.
  - **Edge Cases:** Bank loan system (`€100k / €400k` at daily interest) lets ambitious players expand fleets early with real repayment pressure.
  - **Mobile Constraint:** Only currently visited garage spawns physical parked fleet meshes (`<= 5` vehicles).
  - **Verification:** Buy 2nd vehicle -> verify physical spawn in HQ garage bay -> switch active vehicle on foot -> verify bank deduction & persistence.

- [ ] **Task 09.09 — Driver Fatigue, Rest Stops, Hotels & Realistic Sleep Cycle**
  - **Objective:** Implement authentic European tachograph driving hours (`11 hr` work limit) requiring rest at motorway truck stops, motels, or sleeper cabs.
  - **UE5.8 Reference:** WorldClock Advance + Fatigue Post-Process Vignette.
  - **Module Targets:** `gwts/economy/TachographFatigue.kt`.
  - **Data & Math:** Continuous driving timer increments fatigue bar; approaching limit triggers cab tachograph alert + subtle eye-blink vignette; parking at designated Rest Areas or Sleeper Cab advances `WorldClock` by `8` in-game hours and refreshes stamina.
  - **Runtime Invariant:** Fatigue enforces safe driving cadence (respecting Settings Tab 4 `"Fatigue Simulation: On/Off"` toggle).
  - **Performance Budget:** `< 0.01 ms`.
  - **Asset/Data Spec:** Highway Autohof / Rest Areas with truck parking bays, fuel, cafe, and motel signage.
  - **Edge Cases:** Sleeping inside a parked truck cab advances day-night lighting cleanly from night to bright dawn.
  - **Mobile Constraint:** Smooth `0.8 s` fade-to-black sleep transition preloads updated morning traffic without hitch.
  - **Verification:** Rest-area sleep test confirms `WorldClock` jumps `+8 hours`, fatigue resets to `0%`, and morning sun/traffic update cleanly.

- [ ] **Task 09.10 — Interactive 20×20 km Continental Logistics Map & GPS SatNav Router**
  - **Objective:** Provide a crisp zoomable 20×20 km map displaying highways, railways, shipping lanes, airports, depots, fuel/repair icons, and A* SatNav turn-by-turn routing.
  - **UE5.8 Reference:** World Map UI + Graph A* Pathfinding over `RoadNetwork`.
  - **Module Targets:** `gwts/world/SatNavRouter.kt`, `gwts/ui/WorldMapScreen.kt`.
  - **Data & Math:** Bidirectional A* / Contraction-Hierarchy shortest-time router across the 180+ km road & ferry graph calculating ETA (`km/mi` per Settings Units + in-game minutes) and dynamic reroute if player takes a wrong motorway exit.
  - **Runtime Invariant:** Route spline projects crisply onto both full-screen Map UI AND the 3D in-cab dashboard SatNav tablet.
  - **Performance Budget:** Full 20×20 km A* route solve `< 0.8 ms`.
  - **Asset/Data Spec:** Clean European vector map tiles rendered natively via Canvas/OpenGL texture with zoom/pan & POI filters.
  - **Edge Cases:** Multimodal routes automatically split legs across `Road -> Ferry Crossing -> Road` seamlessly.
  - **Mobile Constraint:** Pre-rasterized map base layer keeps UI smooth at 60 FPS during pinch-zoom.
  - **Verification:** Cross-map Berlin-to-Calais-to-Dover route test computes exact distance, ferry leg, and instant off-route recalculation.

- [ ] **Task 09.11 — Bank, Skill Progression (ADR, Long Distance, Eco Driving) & Logistics Reports**
  - **Objective:** Reward skillful, fuel-efficient, damage-free driving with ETS2-style XP ranks and unlockable high-value specializations.
  - **UE5.8 Reference:** Progression Component & Ledger Analytics.
  - **Module Targets:** `gwts/career/ProgressionSystem.kt`, `gwts/ui/CompanyDashboard.kt`.
  - **Data & Math:** Skill trees (`Long Distance`, `High-Value Cargo`, `Fragile Cargo`, `ADR Hazmat`, `Eco-Driving`, `Multimodal Captain`) unlocking higher-paying contracts and reducing fuel burn up to `15%`.
  - **Runtime Invariant:** Every delivery summary breaks down Gross Pay, Distance Bonus, Precision Parking Bonus, Fuel Spent, Tolls, and Damage Penalties transparently.
  - **Performance Budget:** Event-driven calculation (`0 ms` runtime overhead).
  - **Asset/Data Spec:** Clean executive logistics dashboard UI showing 7-day profit chart and fleet KPIs.
  - **Edge Cases:** Skill unlocks persist atomically in `CareerRepository` and sync cleanly to contract filter rules.
  - **Mobile Constraint:** Accessible cleanly from pause/career drawer without interrupting driving state.
  - **Verification:** Progression unit tests verify level-up thresholds, skill bonus multipliers, and net profit accounting accuracy.

**Phase 09 Exit Gate:**
- [ ] All Tasks `09.01`–`09.11` implemented, tested, and ticked `[x]`.
- [ ] First-time player opens into Company Setup -> HQ Depot On-Foot Walk-In; returning player resumes directly; all 5 Settings categories persist atomically; full freight/fuel/maintenance/map loop verified.
- [ ] **Phase 09 Complete Status:** `[ ] NOT STARTED` -> Move to Phase 10 ONLY when `11/11` tasks pass.

---

## Phase 10: Real-World Geolocation, Neighborhood AR Overlay & Authoritative Multiplayer Sync
**Phase Goal:** Fulfill the real-world neighborhood geolocation & Augmented Reality experience alongside synchronized multiplayer convoys and live world sharing—running smoothly without harming target 30/60/120 FPS performance.
**Dependencies:** Phase 09 Complete `[x]`.

- [ ] **Task 10.01 — Android Fused Location + IMU Sensor Fusion (Kalman-Filtered GPS)**
  - **Objective:** Track player movement in their real-world neighborhood smoothly without raw GPS jumping or compass spin.
  - **UE5.8 Reference:** Georeferencing Subsystem (`AGeoReferencingSystem`) + Sensor Fusion.
  - **Module Targets:** `gwts/geo/GeoFusionTracker.kt`, `gwts/geo/KalmanGps.kt`.
  - **Data & Math:** `FusedLocationProviderClient` (`HIGH_ACCURACY` 1 Hz) fused with `100 Hz` Rotation Vector + Linear Accelerometer via 2D Extended Kalman Filter mapping `(lat, lon)` via local ENU tangent plane into `Vec3d` meters.
  - **Runtime Invariant:** Walking down a real neighborhood street moves the character/beacon smoothly along the sidewalk with `< 1.5 m` jitter suppression.
  - **Performance Budget:** `< 0.04 ms` per frame; background sensor thread decouples GPS latency from render thread.
  - **Asset/Data Spec:** Geodesic WGS84 -> Local ENU projection helper (`lat0, lon0` anchor).
  - **Edge Cases:** Indoor GPS loss degrades gracefully to step-counter dead-reckoning / manual virtual walk fallback with clear status badge.
  - **Mobile Constraint:** Strictly checks runtime `ACCESS_FINE_LOCATION` permission and gracefully stays in Full Sim Mode if denied.
  - **Verification:** Recorded real-world walk trace replay test confirms smooth Kalman trajectory without wild coordinate jumps.

- [ ] **Task 10.02 — Neighborhood Real-World Street & POI Map Adapter**
  - **Objective:** Align real-world neighborhood streets, sidewalks, parks, and local freight pickup zones with the player's live GPS coordinates.
  - **UE5.8 Reference:** Geospatial Tile / OpenStreetMap Spline Importer.
  - **Module Targets:** `gwts/geo/NeighborhoodTileClient.kt`, `gwts/geo/OsmRoadAdapter.kt`.
  - **Data & Math:** Parses compact local GeoJSON / vector street segments (cached offline/fetched asynchronously on background thread) into temporary `RoadSegment` splines and ground-snapped neighborhood delivery/inspection waypoints.
  - **Runtime Invariant:** Neighborhood mode lets players walk physically to local real-world drop zones to unlock bonuses in their European company.
  - **Performance Budget:** Async background parse; zero frame drops on main/GL thread.
  - **Asset/Data Spec:** Compact cached neighborhood GeoJSON adapter + offline procedural fallback grid when offline.
  - **Edge Cases:** Network offline mode falls back cleanly to cached neighborhood tile or seamless local virtual neighborhood grid.
  - **Mobile Constraint:** Disk cache capped to `50 MB` LRU around recent real-world neighborhoods.
  - **Verification:** Sample neighborhood GeoJSON parse test generates connected roads & valid `SampleGroundSurface` heights at `0` frame hitch.

- [ ] **Task 10.03 — CameraX / ARCore Live Neighborhood AR Mode**
  - **Objective:** Project real-world scale 3D GWTS trucks, cargo pallets, inspection zones, and route AR waypoints over the live phone camera feed in your neighborhood.
  - **UE5.8 Reference:** Handheld AR Pipeline (`ARCore` / Camera Passthrough Composite).
  - **Module Targets:** `gwts/ar/ArSessionController.kt`, `gwts/render/ArPassthroughPass.kt`.
  - **Data & Math:** CameraX `SurfaceTexture` / ARCore `Session` camera pose (`6-DOF` tracking + planar ground detection) feeding our `GLES30` PBR + CSM shadow catcher plane.
  - **Runtime Invariant:** Switching to AR Mode places a life-size `1:1` Scania truck or delivery van parked realistically on your actual street/driveway with grounded contact shadows—while keeping target FPS.
  - **Performance Budget:** Shared `OES_EGL_image_external` zero-copy camera background texture (`< 1.2 ms` GPU overhead).
  - **Asset/Data Spec:** Transparent shadow-catcher ground plane shader receiving real-time directional sun shadows matched to device compass/time.
  - **Edge Cases:** Devices without Google Play Services for AR fall back smoothly to IMU 3-DOF + CameraX ground-plane projection.
  - **Mobile Constraint:** Pauses distant 20×20 km World Partition streaming during AR inspection to stay ultra-cool & battery-friendly.
  - **Verification:** AR toggle test verifies live camera feed + 1:1 PBR truck + animated opening doors + clean return to 20×20 km driving world.

- [ ] **Task 10.04 — Geolocation-to-Career Neighborhood Drops & AR Parcel Scanning**
  - **Objective:** Connect real-world neighborhood walking directly to your GWTS logistics company economy.
  - **UE5.8 Reference:** Gameplay Ability / Geo-Quest Trigger System.
  - **Module Targets:** `gwts/geo/NeighborhoodContractManager.kt`.
  - **Data & Math:** Spawns daily real-world neighborhood `"Local Courier Inspection / Express Dispatch"` beacons (`150–600 m` real walk radius); arriving on foot & scanning/loading AR pallet awards Euro capital & XP to your main fleet.
  - **Runtime Invariant:** Never forces walking into unsafe highways/private property—only snaps waypoints onto pedestrian sidewalks/public parks with anti-speed-spoof check (`<= 25 km/h` for walking quests).
  - **Performance Budget:** Negligible (`1 Hz` geofence distance check).
  - **Asset/Data Spec:** Floating AR directional chevron + virtual parcel crate mesh at pickup point.
  - **Edge Cases:** Battery Saver mode allows toggling pure simulator mode anytime without losing career progress.
  - **Mobile Constraint:** Clear `"Stay aware of your surroundings & traffic"` safety banner on AR/Geo activation.
  - **Verification:** Simulated GPS walk to neighborhood beacon triggers AR scan -> awards Euro payout -> persists cleanly in `CareerRepository`.

- [ ] **Task 10.05 — Authoritative / Relay Multiplayer Transport Protocol (UDP/WebSocket)**
  - **Objective:** Connect real human drivers and on-foot players across the shared 20×20 km European world in real time.
  - **UE5.8 Reference:** **Iris** Replication System (Quantized Delta Snapshots + Relevance).
  - **Module Targets:** `gwts/net/NetClient.kt`, `gwts/net/ReplicationCodec.kt`.
  - **Data & Math:** `20 Hz` compact binary vehicle/character state packets (`48 bytes`: `entityId`, `quantizedPosX/Y/Z`, `vel`, `compressedQuat`, `steerAngle`, `lightsDoorsBitmask`, `animState`, `timestampMs`) with interest-management filtering (`<= 1,200 m` radius).
  - **Runtime Invariant:** Real players see each other's trucks, cars, buses, planes, ships, and walking avatars moving smoothly with working blinkers, headlights, brake lamps, and opening doors.
  - **Performance Budget:** `< 18 KB/s` bandwidth per client with `16` nearby players; `< 0.15 ms` packet encode/decode.
  - **Asset/Data Spec:** Versioned binary protocol compatible with lightweight dedicated relay server.
  - **Edge Cases:** Offline or disconnected state seamlessly switches back to single-player AI traffic without crashing or locking controls.
  - **Mobile Constraint:** Socket I/O runs strictly on dedicated non-blocking coroutine/thread via ring buffer.
  - **Verification:** Two-client loopback/LAN soak test exchanges `5,000` packets with `< 0.2%` bandwidth spike and exact bitmask sync.

- [ ] **Task 10.06 — Client-Side Hermite Dead-Reckoning & Lag Compensation**
  - **Objective:** Keep remote player trucks and pedestrians moving silky smooth at 30/60/120 FPS even over 4G mobile LTE jitter (`60–150 ms` ping).
  - **UE5.8 Reference:** `FRepMovement` Cubic Hermite Interpolation Buffer.
  - **Module Targets:** `gwts/net/RemoteInterpolator.kt`.
  - **Data & Math:** Adaptive `100 ms` jitter buffer interpolating between validated server snapshots via cubic Hermite spline + velocity extrapolation clamp (`<= 350 ms`) + smooth error correction blend (`half-life 0.18 s`).
  - **Runtime Invariant:** Remote trucks never teleport or vibrate across highway lanes; wheel spin and steering follow interpolated velocity naturally.
  - **Performance Budget:** `< 0.08 ms` for `32` remote players.
  - **Asset/Data Spec:** Remote avatar nametag billboard displaying driver callsign, company tag, and vehicle speed.
  - **Edge Cases:** Packet loss burst `> 1.5 s` fades remote vehicle to ghosted collision-off state until sync recovers to avoid unfair ghost crashes.
  - **Mobile Constraint:** Ground-clamps remote wheels cleanly against local road surface so slight elevation quantization never sinks tires.
  - **Verification:** Synthetic `120 ms` latency + `5%` packet-loss test confirms smooth highway convoy formation without rubber-banding.

- [ ] **Task 10.07 — Shared Multiplayer Convoy Contracts, Synced WorldClock & CB Radio**
  - **Objective:** Let friends form logistics convoys hauling matching freight across Europe together with synced weather, sun time, and CB proximity comms.
  - **UE5.8 Reference:** Session Lobby + Replicated GameState (`WorldClock` & `WeatherSeed`).
  - **Module Targets:** `gwts/net/ConvoyLobbyManager.kt`, `gwts/net/WorldSync.kt`.
  - **Data & Math:** Server-authoritative `WorldClock` epoch + deterministic weather seed broadcast so every player in the convoy experiences sunset, rain, and traffic lights simultaneously, plus `1–8` channel CB Radio quick-pings & voice hooks.
  - **Runtime Invariant:** Convoy members share synchronized destination waypoints, live mini-map player icons, and convoy delivery bonuses.
  - **Performance Budget:** `< 0.02 ms`.
  - **Asset/Data Spec:** Convoy Lobby UI (`Create Convoy`, `Join Room Code`, `Shared Contract`) + dashboard CB Mic indicator.
  - **Edge Cases:** Host migration or disconnect gracefully preserves player's ongoing haul locally without losing cargo.
  - **Mobile Constraint:** Optional push-to-talk audio compressed via Opus (`16 kbps`).
  - **Verification:** 2-device convoy test verifies synced time-of-day, synced rain start, shared depot destination, and live map icons.

- [ ] **Task 10.08 — Anti-Collision Griefing Protection & Multiplayer Physics Safety**
  - **Objective:** Prevent ramming trolls from ruining serious logistics hauls while keeping authentic physical interaction for honest convoy driving.
  - **UE5.8 Reference:** Physics Channel Filtering & Non-Blocking Zone Ghosting.
  - **Module Targets:** `gwts/net/MpCollisionRules.kt`.
  - **Data & Math:** Depot yards, fuel pumps, and ferry ramps operate as `"No-Collision Safe Zones"` (remote trucks render cleanly with soft alpha overlap if parked on same pad); open roads allow `"Convoy Real Collision"` or `"Non-Contact Ghost"` lobby rule + server-side speed/teleport sanity bounds.
  - **Runtime Invariant:** Loading docks and narrow ferry ramps never get blocked permanently by AFK players.
  - **Performance Budget:** `< 0.02 ms`.
  - **Asset/Data Spec:** Subtle `"Safe Zone"` icon on HUD when entering depot/ferry apron.
  - **Edge Cases:** Extreme high-delta collision impulses from lagging players are clamped safely on client so your 40t rig isn't launched into orbit.
  - **Mobile Constraint:** Zero extra memory overhead.
  - **Verification:** Depot overlap test & clamped-lag-ram test confirm zero stuck docks and zero physics explosions.

- [ ] **Task 10.09 — Multiplayer On-Foot Interaction & Multi-Crew Boarding**
  - **Objective:** Allow players to walk around each other's parked trucks at rest stops, board the same city bus or ferry, and travel together.
  - **UE5.8 Reference:** Multi-Seat Pawn Attachment Replication.
  - **Module Targets:** `gwts/net/SeatReplication.kt`.
  - **Data & Math:** Replicates `vehicleOwnerId`, `seatIndex` (`Driver=0`, `Passenger=1..N`), and `standingPlatformVehicleId` (for walking on a friend's ferry deck or bus aisle).
  - **Runtime Invariant:** Player A captains the Ro-Ro ferry or drives the touring coach while Player B walks aboard, sits in passenger seat, or stays inside their own parked truck on deck.
  - **Performance Budget:** `< 0.03 ms`.
  - **Asset/Data Spec:** Passenger seat camera POV with free head look around cabin.
  - **Edge Cases:** Driver disconnecting while carrying passengers safely stops vehicle and lets passengers step out cleanly onto ground/deck.
  - **Mobile Constraint:** Replicates passenger relative offset (`localX/Y/Z`) to eliminate jitter on moving ferries.
  - **Verification:** 2-player Bus & Ferry boarding test confirms smooth shared travel with zero desync or passenger drop-off.

- [ ] **Task 10.10 — Real-World Live Weather & Regional Time Sync Toggle (Optional)**
  - **Objective:** Let players optionally sync in-game weather/lighting to their real-world neighborhood GPS weather & clock, or keep the 1-hour European game cycle.
  - **UE5.8 Reference:** Environment Data Provider Interface.
  - **Module Targets:** `gwts/geo/LiveWeatherAdapter.kt`.
  - **Data & Math:** Lightweight async weather JSON check (`15 min` interval) mapping real-world rain/fog/clear conditions + real local solar time onto `WeatherSystem` & `WorldClock` when `"Real-World Sync"` toggle is enabled.
  - **Runtime Invariant:** Default stays 1 real hour = 24 game hours; enabling `"Live Neighborhood Sync"` mirrors actual sky and weather outside your window.
  - **Performance Budget:** Zero runtime cost; async network call off UI thread.
  - **Asset/Data Spec:** Clean toggle in Settings Tab 4 (`Time Scale: 1h Sim / Real-Time Local`).
  - **Edge Cases:** Offline fallback reverts automatically to Sim Clock without error popup.
  - **Mobile Constraint:** Minimal `~2 KB` HTTP payload once per 15 minutes.
  - **Verification:** Mock weather payload test transitions sun & rain state smoothly within `5 s` without frame hitch.

- [ ] **Task 10.11 — Geospatial Privacy, Battery Mode & Offline Simulator Guarantee**
  - **Objective:** Ensure GPS, AR camera, and Multiplayer are strictly opt-in, privacy-safe, and never prevent full offline 20×20 km single-player trucking.
  - **UE5.8 Reference:** Modular Subsystem Feature Gating.
  - **Module Targets:** `gwts/privacy/PermissionsAndPrivacyManager.kt`.
  - **Data & Math:** Explicit consent sheet explaining why Location/Camera are used; automatic sensor tear-down when returning from Geo/AR back to Offline Euro Sim; exact GPS coordinates quantized/omitted from public multiplayer broadcasts by default.
  - **Runtime Invariant:** Denying Location & Camera permissions still runs 100% of the 20×20 km European transit career seamlessly offline.
  - **Performance Budget:** Zero background battery drain when app is minimized (`onPause` unregisters GPS & CameraX immediately).
  - **Asset/Data Spec:** Exposed cleanly inside Settings Tab 1 (Account & Privacy).
  - **Edge Cases:** Revoking permissions in Android OS settings mid-session degrades gracefully without `SecurityException` crashes.
  - **Mobile Constraint:** Passes Google Play location & camera declaration compliance checks.
  - **Verification:** Permission-denied instrumentation test confirms 100% crash-free offline European career gameplay.

**Phase 10 Exit Gate:**
- [ ] All Tasks `10.01`–`10.11` implemented, tested, and ticked `[x]`.
- [ ] Real-world GPS/AR neighborhood mode, smooth multiplayer convoys, and 100% offline simulator fallback verified cleanly.
- [ ] **Phase 10 Complete Status:** `[ ] NOT STARTED` -> Move to Phase 11 ONLY when `11/11` tasks pass.

---

## Phase 11: Cockpit HUD, 3D Spatial Audio, 5-Tab ETS2 Settings + Photo Mode, Redmi Note 14 Soak & Release
**Phase Goal:** Polish the full player experience with an authentic ETS2-grade landscape cockpit HUD, procedural 3D spatial engine/world audio, a complete 5-tab ETS2 Settings suite + Photo Mode, sustained 30/60/120 FPS thermal verification on Redmi Note 14 4G hardware, and complete automated QA release gates.
**Dependencies:** Phase 10 Complete `[x]`.

- [ ] **Task 11.01 — Landscape Cockpit HUD, Multi-Camera Views & Live Dashboard Tablet**
  - **Objective:** Deliver a clean, unobstructed, ETS2-inspired landscape HUD with driver eye-point interior, chase, bumper, wheel-cam, trailer-cam, and interactive SatNav display.
  - **UE5.8 Reference:** `APlayerCameraManager` Smooth Camera Rig + Compose HUD.
  - **Module Targets:** `gwts/render/CameraRig.kt`, `gwts/hud/CockpitHudOverlay.kt`.
  - **Data & Math:** Smooth critically damped spring-arm chase camera + cockpit interior seat-adjust (`FOV`, `Seat Height`, `Fore/Aft` saved per vehicle), live mini-map SatNav, crisp RPM/Speed/Gear (`R/N/D` + `1–12` splitter) cluster, and zero overlapping buttons.
  - **Runtime Invariant:** Windshield view remains `>= 72%` clear on 1080×2400 screens; Accel & Brake pedals stay cleanly pinned (respecting Left/Right Pedal Swap!), collapsible ETS2 system drawer top/side.
  - **Performance Budget:** `< 0.4 ms` UI layout/draw pass (zero per-frame allocations in Compose tree).
  - **Asset/Data Spec:** Crisp vector dashboard gauges, retarder/diff-lock/beacon/wiper/door indicator LEDs.
  - **Edge Cases:** Camera collision spring prevents chase cam from clipping inside tunnel walls or bridges.
  - **Mobile Constraint:** Supports full 120 Hz touch sampling rate on Redmi Note 14 display.
  - **Verification:** Screenshot & bounds-overlap automated UI test across all 9 transport modes confirms zero occluded pedals or clipped text.

- [ ] **Task 11.02 — Oboe/AAudio / AudioTrack 3D Spatial Audio & Multi-Band Engine Synthesizer**
  - **Objective:** Build rich real-world vehicle & world acoustics—diesel V8 growl, turbo spool, air-brake PSSSH, rain on cab roof, waterfalls, Doppler trains, and city ambience.
  - **UE5.8 Reference:** Unreal Audio Mixer + MetaSounds Procedural Engine DSP.
  - **Module Targets:** `gwts/audio/SpatialAudioEngine.kt`, `gwts/audio/EngineSynth.kt`.
  - **Data & Math:** Low-latency audio thread (`48 kHz`, `192/256`-frame buffer) mixing crossfaded multi-RPM engine harmonic loops + dynamic low-pass filter when cab doors/windows are closed vs open + stereo panning & Doppler shift `f' = f * c/(c - v_rel)`, scaled by Settings Tab 5 Audio Mixers.
  - **Runtime Invariant:** Opening cab door or window immediately boosts exterior road, rain, waterfall, and oncoming traffic volume realistically.
  - **Performance Budget:** `< 0.5 ms` per audio buffer on dedicated audio thread.
  - **Asset/Data Spec:** Compressed PCM/Opus bank (`Scania V8`, `Inline-4 Sedan`, `Moto`, `Train Horn`, `Ship Foghorn`, `Turboprop`, `Air Brakes`, `Turn Signal Click`, `Waterfall`, `Rain`, `Thunder`).
  - **Edge Cases:** App backgrounding (`onPause`) smoothly fades master gain to 0 and pauses audio stream cleanly.
  - **Mobile Constraint:** Pooled voices capped to `24` simultaneous with distance priority culling.
  - **Verification:** Audio buffer underrun & door-open attenuation test passes cleanly.

- [ ] **Task 11.03 — Sustained 30-Minute Redmi Note 14 4G Thermal & Frame-Pacing Soak Test**
  - **Objective:** Prove GWTS holds steady **30 FPS (Battery/Cool)** and **60 FPS (Default Mali-G57 MC2)** on Redmi Note 14 4G and **120 FPS** on flagship tier without thermal collapse.
  - **UE5.8 Reference:** Device Profile Scalability & Frame Pacing Validation.
  - **Module Targets:** `tools/soak_benchmark.sh`, `gwts/core/FramePacer.kt`.
  - **Data & Math:** Automated 30-minute scripted tour driving across Central Metro -> Alpine Tunnel -> Waterfall Pass -> Seaport -> Airport -> Flight while recording `P50 / P95 / P99` frame times, GPU temp, and PSS RAM.
  - **Runtime Invariant:** `P99 <= 20.0 ms` in 60 FPS mode (`Mean >= 59.5 FPS` on Redmi Note 14 4G profile), zero OOMs, and Thermal Protection Scaler keeps temperature stable.
  - **Performance Budget:** Peak PSS RAM `<= 650 MB`; peak draw calls `<= 400`.
  - **Asset/Data Spec:** CSV soak log & automated pass/fail threshold script.
  - **Edge Cases:** Thermal throttle `>= SEVERE` smoothly scales render scale & shadow resolution before stepping FPS tier if needed.
  - **Mobile Constraint:** Integrates Android `Surface.setFrameRate` frame pacing for rock-solid swap interval alignment on 60/120 Hz AMOLED panels.
  - **Verification:** 30-minute soak artifact passes all `P50/P95/P99`, RAM, and thermal stability gates.

- [ ] **Task 11.04 — Android GPU Inspector (AGI) / Mali Offline Shader & TBDR Bandwidth Audit**
  - **Objective:** Eliminate hidden mobile GPU bottlenecks—overdraw, full-screen stalls, redundant state switches, and LPDDR4X external writebacks.
  - **UE5.8 Reference:** RenderGraph State Caching & TBDR Best Practices (`glInvalidateFramebuffer`).
  - **Module Targets:** `gwts/render/GlStateCache.kt`, `tools/shader_audit.sh`.
  - **Data & Math:** Front-to-back opaque sorting within material buckets, `glInvalidateFramebuffer` on depth/stencil attachments after offscreen passes (saving ~35–40% LPDDR4X bandwidth on Mali-G57 MC2), and redundant `glUseProgram`/`glBindTexture` elimination.
  - **Runtime Invariant:** Tile SRAM stays on-chip cleanly during Near/Far pass without unnecessary external RAM flushes.
  - **Performance Budget:** Cuts fragment bandwidth by `~40%` on Mali-G57 MC2 & IMG BXM-8-256.
  - **Asset/Data Spec:** Mali Offline Compiler (`malioc`) shader cycle report logged per GLSL program.
  - **Edge Cases:** Depth pre-pass enabled selectively only in ultra-dense downtown cells if overdraw exceeds `2.2×`.
  - **Mobile Constraint:** Strictly obeys OpenGL ES 3.0 TBDR `glClear` + `glInvalidateFramebuffer` rules.
  - **Verification:** GPU trace confirms `<= 2` external FBO flushes/frame and `malioc` arithmetic/load-store balance within target.

- [ ] **Task 11.05 — Automated Physics, Grounding & World Integrity Test Suite**
  - **Objective:** Lock down all critical engine invariants in CI so no future change can reintroduce floating water, floating rails, sinking cars, spinning parked vehicles, or broken brakes.
  - **UE5.8 Reference:** Unreal Automation Functional & Unit Tests.
  - **Module Targets:** `test/gwts/GwtsPhysicsTests.kt`, `test/gwts/WorldGroundingTests.kt`.
  - **Data & Math:** Automated tests covering: (1) 20×20 km Ground/Rail/Bridge/Hydrology audit (`0` floating water/rails/piers/buildings), (2) `-250 m` ocean seabed collision test, (3) Black-Ice (`mu=0.18`) & Crosswind tests, (4) Brake-never-reverses test, (5) Enter/Exit zero-car-spin test, (6) Traffic AI stop-behind-player & overtake test, (7) Floating-origin & GWTS-VirtualGeo v2 tests.
  - **Runtime Invariant:** 100% of unit tests compile & pass on CI in `< 30 s`.
  - **Performance Budget:** Offline test suite.
  - **Asset/Data Spec:** Deterministic test fixtures reproducing real highway/hill/tunnel/city/ocean scenarios.
  - **Edge Cases:** Regression fixtures cover every historical bug reported during earlier prototypes.
  - **Mobile Constraint:** Runs headless without requiring physical GPU via CPU math + geometry validators.
  - **Verification:** `gradle :app:testDebugUnitTest` reports `100%` pass across all test suites.

- [ ] **Task 11.06 — Automated Android Instrumentation & Career Flow Tests**
  - **Objective:** Verify end-to-end Android startup, SCS-style new-player onboarding, returning-player resume, 5-tab Settings persistence, ViewModel gears, and multi-vehicle HUD switching.
  - **UE5.8 Reference:** Gauntlet Automated Device Testing.
  - **Module Targets:** `androidTest/gwts/CareerAndHudTest.kt`, `test/gwts/GwtsViewModelTest.kt`.
  - **Data & Math:** Compose UI + ViewModel tests validating: New-player -> Company Setup -> On-Foot Depot Spawn; Returning-player -> Continue Drive; 5-tab Settings round-trip; Auto/Manual 12-speed gears + Reverse lock; all 9 transport control decks.
  - **Runtime Invariant:** Zero startup timeouts, zero ANRs, zero memory leaks on lifecycle pause/resume.
  - **Performance Budget:** Completes cleanly on emulator & physical device.
  - **Asset/Data Spec:** Automated screenshot verification hooks.
  - **Edge Cases:** Rapid `onPause/onResume` lifecycle cycling confirms clean EGL & Audio recovery.
  - **Mobile Constraint:** Validates 1080×2400 landscape notch safe-areas.
  - **Verification:** `./gradlew test connectedAndroidTest` passes 100%.

- [ ] **Task 11.07 — Accessibility, Localization & Scalable Control Ergonomics**
  - **Objective:** Make GWTS comfortable for all players—left-handed pedal swap, HUD scaling, automatic clutch/steering assist options, and multi-language string tables.
  - **UE5.8 Reference:** CommonUI Input & Localization String Tables.
  - **Module Targets:** `res/values/strings.xml`, `gwts/ui/SettingsScreen.kt`.
  - **Data & Math:** Configurable steering sensitivity curve, deadzone sliders, auto-retarder assist, colorblind-safe SatNav markers, and externalized `strings.xml` ready for EN/DE/FR/PL/ES/SW.
  - **Runtime Invariant:** Zero hardcoded English UI strings inside Kotlin/Compose widgets.
  - **Performance Budget:** Negligible.
  - **Asset/Data Spec:** Clean localization tables covering all 5 Settings tabs and Photo Mode.
  - **Edge Cases:** Switching graphics quality preset or FPS mode live inside game updates shader/pacer settings smoothly without forcing app restart.
  - **Mobile Constraint:** Readable `>= 13sp` typography on high-DPI mobile screens.
  - **Verification:** Settings round-trip persistence & live graphics preset switch test passes cleanly.

- [ ] **Task 11.08 — Crash-Free Packaging, ABI Splits, Play Asset Delivery & ProGuard/R8**
  - **Objective:** Package a clean, compact release APK/AAB supporting `arm64-v8a` (primary Redmi Note 14) and `armeabi-v7a` with zero stripped symbols.
  - **UE5.8 Reference:** Unreal Android Package & OBB/PAD Splitter.
  - **Module Targets:** `app/build.gradle.kts`, `app/proguard-rules.pro`.
  - **Data & Math:** R8 minification with explicit `-keep` rules for ViewModels, serialization models, and GL callbacks; Play Asset Delivery packs for 20×20 km `.gwtcell`, `.gwtmeshlet`, `.glb`, and KTX2 assets.
  - **Runtime Invariant:** Release-signed APK runs identically to Debug build with zero missing class/method errors.
  - **Performance Budget:** Base APK `< 95 MB` + fast-follow world asset packs `< 650 MB` total install footprint.
  - **Asset/Data Spec:** Verified Fab.com / Quixel / Poly Haven `CREDITS_AND_LICENSES.txt` bundled inside app About screen.
  - **Edge Cases:** First-run asset pack integrity check verifies checksums before launching 3D engine.
  - **Mobile Constraint:** Targets Android API 24+ minSdk and API 36 targetSdk.
  - **Verification:** `assembleRelease` / `bundleRelease` compiles cleanly and launches cleanly on release test.

- [ ] **Task 11.09 — Live Showcase Tutorial & Guided Multimodal First-Haul Checklist**
  - **Objective:** Ensure new players effortlessly discover walking, entering trucks, coupling trailers, boarding ferries, riding trains, and flying planes.
  - **UE5.8 Reference:** Contextual Non-Intrusive Tutorial Toast Subsystem.
  - **Module Targets:** `gwts/ui/GuidedHintSystem.kt`.
  - **Data & Math:** Stateful milestone checklist (`Walk to Truck -> Open Door & Board -> Start Ignition -> Shift to D -> Couple Trailer -> Refuel -> Dock Delivery`) that disappears permanently once completed (or toggled off).
  - **Runtime Invariant:** Helpful contextual key prompts appear subtly without blocking driving controls or forcing modal popups mid-highway.
  - **Performance Budget:** `0 ms` once completed.
  - **Asset/Data Spec:** Translucent top-left pill hint cards.
  - **Edge Cases:** Players who immediately drive off without checking clipboard auto-complete steps naturally as actions occur.
  - **Mobile Constraint:** Compact footprint keeping windshield clear.
  - **Verification:** First-haul guided playthrough completes every step organically from depot yard walk-in to delivery payout.

- [ ] **Task 11.10 — Full Architecture & Operations Documentation Update (`GWTS_ARCHITECTURE_FINAL.md`)**
  - **Objective:** Document the final built engine modules, Kotlin/GLSL pipeline, GWTS-VirtualGeo v2 & SkyBounce GI v2 internals, Fab `.glb`/KTX2 import guide, and benchmark results accurately.
  - **UE5.8 Reference:** Engine Developer Manual & Asset Pipeline Guide.
  - **Module Targets:** `GWTS_ARCHITECTURE_FINAL.md`.
  - **Data & Math:** Exact verified module tree, build commands (`Gradle`, `compile_meshlets.py`), step-by-step guide for exporting custom Fab.com / Quixel `.glb` vehicles/buildings into GWTS, and actual device benchmark tables.
  - **Runtime Invariant:** Documentation matches actual compiled source files 1:1 (zero fictional modules).
  - **Performance Budget:** Docs only.
  - **Asset/Data Spec:** Markdown with clean architecture diagrams and benchmark tables.
  - **Edge Cases:** Includes troubleshooting guide for AGI profiling and multiplayer server self-hosting.
  - **Mobile Constraint:** Clear instructions for Redmi Note 14 4G (`30/60 FPS`) tuning.
  - **Verification:** Automated doc-link checker verifies every file path referenced in `GWTS_ARCHITECTURE_FINAL.md` exists in repository.

- [ ] **Task 11.11 — Final End-to-End Release Candidate Verification & Master Sign-Off**
  - **Objective:** Conduct complete end-to-end human/automated playtest across ground, hydrology, lighting, physics, all 9 transports, pedestrians, career, 5-tab Settings, Geo/AR, and 30/60 FPS soak.
  - **UE5.8 Reference:** Final Gold-Master Release Gate.
  - **Module Targets:** `QA_RELEASE_SIGN_OFF.md`.
  - **Data & Math:** Full checklist sign-off verifying Phases `01–11` (`126/126` tasks ticked `[x]`), zero critical/major defects, `0` crashes across endurance test, and clean APK/AAB artifacts.
  - **Runtime Invariant:** Every user promise verified empirically on real device / emulator + automated tests.
  - **Performance Budget:** `>= 60 FPS` sustained in Performance Mode (`30 FPS` cool in Battery Mode) on Redmi Note 14 4G baseline; `120 FPS` capable on flagship.
  - **Asset/Data Spec:** Signed release artifacts + test reports archived cleanly.
  - **Edge Cases:** Any failed check blocks Gold-Master sign-off until resolved and re-verified.
  - **Mobile Constraint:** Verified on mid-range Android hardware (`Redmi Note 14 4G` tier).
  - **Verification:** Final build + unit tests + instrumentation tests + 30-min soak pass with `0` failures.

- [ ] **Task 11.12 — Complete 5-Tab ETS2-Style Settings UI & Photo Mode**
  - **Objective:** Deliver a full-featured, industrial-luxury 5-tab Settings suite inspired by Euro Truck Simulator 2 plus an interactive ETS2 Photo Mode directly overlaid over the live 3D world.
  - **UE5.8 Reference:** CommonUI Tabbed Options Menu + Sequencer/CineCamera Photo Studio.
  - **Module Targets:** `gwts/ui/SettingsScreen.kt`, `gwts/ui/PhotoModeOverlay.kt`, `gwts/ui/SettingsViewModel.kt`.
  - **Data & Math:** Five persistent tabs synced live with `SettingsRepository` and `EngineBridge`:
    - **Tab 1 — Account & Profile:** Driver name/avatar, company name/emblem, 3 save slots, multiplayer callsign, and opt-in Geo/AR privacy toggles.
    - **Tab 2 — Graphics & Lighting:** Target FPS (`30 / 60 / 120`), Render Scale (`540p / 720p / 900p / 1080p / Auto`), live Brightness/Exposure (`EV`), Saturation, Contrast, Gamma sliders, Shadow Quality, Mirrors (`Off / 30Hz / 60Hz`), Water Quality, and Traffic/Crowd Density—rendered over a **live transparent 3D world preview** so every visual tweak updates immediately!
    - **Tab 3 — Controls & Sensitivity:** Steering Mode (`Wheel / Buttons / Tilt / Gamepad`), Steering Sensitivity, Non-Linearity, Deadzone, Auto-Center Speed, Walk/Cam Look Sensitivity, Invert Y-Axis, Left/Right Pedal Swap, and Haptic Feedback.
    - **Tab 4 — Gameplay & Realism:** Gearbox Mode (`Real Auto / Simple Auto / Sequential / 12-Speed Splitter`), Fatigue Simulation, Traffic Offenses/Fines, Realistic Fuel Consumption, Air-Brakes Simulation, High-Bridge Crosswinds, Alpine Black-Ice, Time Scale (`1:24 Sim / Real-Time`), and Metric/Imperial (`km/h / mph`) Units.
    - **Tab 5 — Audio Mixers & Photo Mode:** Independent volume sliders (`Master`, `Engine/Exhaust`, `Turbo/Air-Brakes`, `Traffic`, `Nature/Waterfalls/Rain`, `Radio/CB`, `UI`) + **ETS2 Photo Mode** (free-flying camera, FOV slider, Depth-of-Field aperture blur, Time-of-Day & Weather preview scrubbers, and PNG snapshot capture to gallery).
  - **Runtime Invariant:** Opening Settings or Photo Mode pauses traffic/physics safely without resetting active haul state, and clicking `[Apply]` persists atomically per driver profile.
  - **Performance Budget:** Zero per-frame UI allocations; Photo Mode shares main `GwtsRenderer` HDR pipeline (`< 0.5 ms` DoF pass).
  - **Asset/Data Spec:** Clean tabbed Compose landscape layout with 48dp+ sliders, segmented controls, and `testTag` identifiers.
  - **Edge Cases:** Photo Mode camera collision prevents flying underground below `SampleGroundSurface()` or outside active 3×3/HLOD boundary.
  - **Mobile Constraint:** All 5 tabs scroll comfortably on 1080×2400 landscape screens with safe-drawing insets.
  - **Verification:** UI instrumentation & ViewModel tests verify all 5 tabs bind to live engine/persistence and Photo Mode captures valid scene transforms cleanly.

**Phase 11 Exit Gate:**
- [ ] All Tasks `11.01`–`11.12` implemented, tested, and ticked `[x]`.
- [ ] All `126/126` tasks across Phases `01–11` verified `[x]`, `30/60/120 FPS` modes validated, 5-tab ETS2 Settings + Photo Mode complete, release AAB/APK ready.
- [ ] **Phase 11 Complete Status:** `[ ] NOT STARTED` -> **GWTS PRODUCTION RELEASE READY**.
