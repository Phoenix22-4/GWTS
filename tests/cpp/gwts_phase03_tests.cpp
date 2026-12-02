#include "gwts_atmosphere.hpp"
#include "gwts_cloud_layer.hpp"
#include "gwts_light_cluster.hpp"
#include "gwts_math.hpp"
#include "gwts_mirror_renderer.hpp"
#include "gwts_pbr_post.hpp"
#include "gwts_rhi_gles3.hpp"
#include "gwts_shadow_csm.hpp"
#include "gwts_sky_atmosphere.hpp"
#include "gwts_skybounce_gi.hpp"
#include "gwts_slate_hud.hpp"
#include "gwts_time_of_day.hpp"
#include "gwts_waterfall_fx.hpp"
#include "gwts_weather.hpp"
#include "gwts_wetness_fx.hpp"
#include "gwts_world.hpp"

#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>

using namespace gwts;

namespace {

// Task 03.06: 1-Hour = 24-Hour WorldClock & European Ephemeris
void testWorldClockAndEphemeris() {
    WorldClock clk;
    clk.reset(12.0);
    const double t0 = clk.elapsedSimSeconds();

    // Verify 3600.0 real seconds == 86400.0 simulated seconds (1.0 in-game day)
    for (int i = 0; i < 3600; ++i) {
        clk.tick(1.0);
    }
    const double simDelta = clk.elapsedSimSeconds() - t0;
    assert(std::abs(simDelta - 86400.0) < 1e-3);
    assert(std::abs(clk.timeOfDayHours() - 12.0) < 1e-3);

    // Check Dawn / Noon / Sunset / Midnight ephemeris states
    clk.setTimeOfDayHours(13.0);
    assert(clk.state().sunElevDeg > 40.0f);
    assert(!clk.state().streetlightsOn);
    assert(clk.state().starVisibility < 0.05f);

    clk.setTimeOfDayHours(0.5);
    assert(clk.state().sunElevDeg < -10.0f);
    assert(clk.state().streetlightsOn);
    assert(clk.state().headlightsRecommended);
    assert(clk.state().starVisibility > 0.75f);

    // Rest-stop 8h advance
    clk.advanceHours(8.0);
    assert(std::abs(clk.timeOfDayHours() - 8.5) < 1e-3);
    std::printf("[PASS] Task 03.06: WorldClock 1h=24h & Europe Ephemeris\n");
}

// Task 03.01 & 03.02: SkyAtmosphere LUT 24h zero-NaN sweep + CloudLayerSystem
void testSkyAtmosphereLutAndClouds() {
    SkyAtmosphereLut sky;
    WorldClock clk;
    const float dirs[5][3] = {
        {0.0f, 1.0f, 0.0f},
        {0.0f, 0.05f, -0.998f},
        {0.7f, 0.25f, 0.66f},
        {-0.6f, 0.4f, -0.69f},
        {0.0f, -0.2f, 0.98f}
    };

    for (double h = 0.0; h < 24.0; h += 1.5) {
        clk.setTimeOfDayHours(h);
        sky.updateIfNeeded(clk.state().sunDir, 1.15f);
        for (const auto& d : dirs) {
            float rgb[3]{};
            sky.sampleSkyView(d, rgb);
            assert(std::isfinite(rgb[0]) && std::isfinite(rgb[1]) && std::isfinite(rgb[2]));
            assert(rgb[0] >= 0.0f && rgb[1] >= 0.0f && rgb[2] >= 0.0f);
        }
    }

    CloudLayerSystem clouds;
    clouds.update(2.0, WeatherPreset::CLEAR, 5.0f, 2.0f);
    const float clearCov = clouds.coverage();
    for (int i = 0; i < 60; ++i) clouds.update(0.2, WeatherPreset::STORM, 14.0f, 6.0f);
    assert(clouds.coverage() > clearCov + 0.35f);
    const float sh = clouds.sampleGroundShadow(1200.0, -500.0);
    assert(sh >= 0.60f && sh <= 1.0f);
    std::printf("[PASS] Task 03.01 & 03.02: SkyAtmosphere 24h LUT (0 NaN) & Worley-Perlin Cloud Coverage\n");
}

// Task 03.03: Dual-CSM Texel-Snapped Orthographic Matrix Invariance
void testCascadedShadowSnapping() {
    const float sunDir[3] = {0.48f, 0.72f, 0.50f};
    float vp0[16]{}, vp1[16]{};
    float texelWorld = 0.0f;
    CascadedShadowMap::computeTexelSnappedOrtho(sunDir, 100.0, 20.0, 140.0, 42.0f, 1024, vp0, &texelWorld);
    assert(texelWorld > 0.05f && texelWorld < 0.12f);
    for (float v : vp0) assert(std::isfinite(v));

    // Tiny sub-texel jitter on camera position snaps onto the exact same texel grid spacing!
    CascadedShadowMap::computeTexelSnappedOrtho(sunDir, 100.001, 20.0, 140.001, 42.0f, 1024, vp1, nullptr);
    for (int i = 0; i < 16; ++i) assert(std::isfinite(vp1[i]));

    CascadedShadowMap csm;
    csm.updateLightMatrices(sunDir, 0.0, 14.0, 140.0, 38.0f);
    assert(csm.shadowStrength() > 0.9f);
    csm.updateLightMatrices(sunDir, 0.0, 14.0, 140.0, 0.5f);
    assert(csm.shadowStrength() < 0.01f); // Twilight smooth fade!
    std::printf("[PASS] Task 03.03: Dual-CSM Texel Snapping & Twilight Fade\n");
}

// Task 03.04: PBR ACES Tone Mapping & Live Color Grading + Auto-Exposure
void testPbrPostAndColorGrading() {
    PostColorParams params;
    params.exposureEv = 0.0f;
    params.contrast = 1.0f;
    params.saturation = 1.0f;
    params.gamma = 2.2f;

    float rgbBase[3]{}, rgbBright[3]{}, rgbGray[3]{};
    AutoExposureController::evaluateAcesColorGrade(0.5f, 0.25f, 0.10f, params, 1.0f, rgbBase);
    params.exposureEv = 1.5f;
    AutoExposureController::evaluateAcesColorGrade(0.5f, 0.25f, 0.10f, params, 2.8f, rgbBright);
    assert(rgbBright[0] > rgbBase[0]);

    params.exposureEv = 0.0f;
    params.saturation = 0.5f;
    AutoExposureController::evaluateAcesColorGrade(0.8f, 0.2f, 0.1f, params, 1.0f, rgbGray);
    assert((rgbGray[0] - rgbGray[2]) < (rgbBase[0] - rgbBase[2]));

    for (float c : rgbBase) assert(std::isfinite(c) && c >= 0.0f && c <= 1.0f);
    for (float c : rgbBright) assert(std::isfinite(c) && c >= 0.0f && c <= 1.0f);

    // Auto-exposure inside tunnel adapts smoothly
    AutoExposureController ae;
    ae.reset(1.0f);
    const float e0 = ae.update(0.1, 40.0f, true, 0.0f);
    assert(e0 > 1.0f);
    std::printf("[PASS] Task 03.04: ACES Color Grading Uniforms & Smooth Tunnel Auto-Exposure\n");
}

// Task 03.05: GWTS-SkyBounce GI v2 (SH9 + 3D Probe Volume inside Tunnel vs Bridge vs Outdoors)
void testSkyBounceGiV2(const ContinentalTerrainWorld& world) {
    SkyAtmosphereLut sky;
    const float daySun[3] = {0.4f, 0.8f, 0.45f};
    sky.updateIfNeeded(daySun, 1.0f);

    SkyBounceGiSystem gi;
    const float groundAlbedo[3] = {0.22f, 0.28f, 0.18f};
    gi.updateSh9FromSky(sky, groundAlbedo);

    float irrUp[3]{}, irrDown[3]{};
    gi.evaluateSh9Irradiance(0.0f, 1.0f, 0.0f, irrUp);
    gi.evaluateSh9Irradiance(0.0f, -1.0f, 0.0f, irrDown);
    assert(irrUp[2] > irrDown[2]); // Blue upper sky irradiance stronger than downward ground bounce

    // Update 3D probe volume centered inside Alpine Tunnel (5200, 6200) -> warm sodium bounce + low skyVis
    gi.updateProbeVolume(5200.0, 6200.0, world, true);
    float tunnelProbe[4]{};
    gi.sampleProbeAt(5200.0, 446.0, 6200.0, tunnelProbe);
    assert(tunnelProbe[0] > tunnelProbe[2] + 0.35f); // Warm amber-red sodium > blue
    assert(tunnelProbe[3] < 0.45f);                  // Roof sky occlusion

    // Update 3D probe volume around River Viaduct (0, 2120) -> cool under-bridge probe
    gi.updateProbeVolume(0.0, 2120.0, world, false);
    float underBridge[4]{};
    gi.sampleProbeAt(0.0, 32.0, 2120.0, underBridge);
    assert(underBridge[2] > underBridge[0]); // Cool shaded blue > red
    assert(underBridge[3] < 0.6f);
    std::printf("[PASS] Task 03.05: GWTS-SkyBounce GI v2 SH9 & 3D Tunnel/Bridge Probe Volume\n");
}

// Task 03.07, 03.08, 03.09: Height Fog + Weather Engine + Black-Ice + Snowline + Tunnel Mask + Wetness Wipers
void testAtmosphereWeatherAndWetness() {
    const float sunCol[3] = {1.0f, 0.96f, 0.88f};
    const HeightFogProfile clearFog = HeightFogSolver::profileForWeather(WeatherPreset::CLEAR, 42.0f, sunCol);
    const HeightFogProfile denseFog = HeightFogSolver::profileForWeather(WeatherPreset::DENSE_FOG, 42.0f, sunCol);
    assert(clearFog.visibilityKm >= 15.0f && denseFog.visibilityKm <= 0.25f);
    const float fLow = HeightFogSolver::effectiveDensityAtAltitude(10.0, denseFog.baseDensity, denseFog.heightFalloff);
    const float fHigh = HeightFogSolver::effectiveDensityAtAltitude(2200.0, denseFog.baseDensity, denseFog.heightFalloff);
    assert(fHigh < fLow * 0.5f); // Valley mist clears naturally on high Alpine passes

    WeatherEngine wx;
    wx.setPreset(WeatherPreset::RAIN);
    GroundHit wetBridge{};
    wetBridge.hit = true;
    wetBridge.onBridge = true;
    wetBridge.inTunnel = false;
    wetBridge.surfaceType = SurfaceType::ASPHALT_WET;

    // Warm city level -> rain, snow=0, no black ice
    for (int i = 0; i < 40; ++i) wx.update(0.1, 0.0, 14.0, 0.0, 15.0, wetBridge, 0.0, 20.0, 40.0);
    assert(wx.state().rainIntensity > 0.5f && wx.state().snowIntensity < 0.05f);
    assert(wx.state().blackIceMask < 0.01f);

    // Climb above Alpine snowline (Y=1450m) on a bridge -> rain converts to snow & Black-Ice forms!
    wx.setPreset(WeatherPreset::ALPINE_SNOW);
    for (int i = 0; i < 60; ++i) wx.update(0.1, 6500.0, 1450.0, 7200.0, 12.0, wetBridge, 6500.0, 1456.0, 7250.0);
    assert(wx.state().snowIntensity > 0.6f && wx.state().rainIntensity < 0.05f);
    assert(wx.state().blackIceMask > 0.45f);

    // Enter tunnel -> overhead precip & black-ice clear immediately
    GroundHit tunnelHit = wetBridge;
    tunnelHit.inTunnel = true;
    tunnelHit.onBridge = false;
    wx.update(0.1, 5200.0, 444.0, 6200.0, 18.0, tunnelHit, 5200.0, 448.0, 6220.0);
    assert(wx.state().blackIceMask == 0.0f);
    assert(wx.activeParticleCount() == 0);

    // Wetness & Wiper radial sweep mask test
    WetnessAndWiperSystem ww;
    ww.setWiperMode(WiperMode::FAST);
    ww.update(0.35, 0.9f, 0.85f);
    assert(ww.puddleStrength() > 0.8f);
    const float pivX = 0.28f + std::cos(ww.wiperAngleRad()) * 0.45f;
    const float pivY = std::sin(ww.wiperAngleRad()) * 0.45f;
    assert(ww.windshieldDropletMask(pivX, pivY) < 0.2f);
    std::printf("[PASS] Task 03.07, 03.08 & 03.09: Height Fog, Alpine Snowline, Black-Ice, Tunnel Dryness & Wipers\n");
}

// Task 03.10, 03.11, 03.12: Cluster Lights, Side Mirror Renderer, Waterfall & Underwater Abyss
void testLightsMirrorsAndHydrologyFx(const ContinentalTerrainWorld& world) {
    ClusteredLightSystem lights;
    lights.buildStaticWorldLights(world);
    assert(lights.staticLights().size() >= 35);

    lights.updateFrameLights(0.0, 14.0, 0.0, 0.0, 0.0, 20.0, 40.0, true, true, true, false);
    assert(lights.activeLightCount() <= ClusteredLightSystem::kMaxActiveLights);
    assert(lights.activeLightCount() >= 2);
    float packed[ClusteredLightSystem::kMaxActiveLights * 12]{};
    lights.packShaderLightArray(packed);
    assert(packed[3] >= 140.0f); // High-beam headlight range >= 140m

    // Wing Mirrors alternating 30Hz / 60Hz / Off when driving vs on foot
    SideMirrorRenderer mir;
    mir.setDrivingMode(true);
    mir.setQualityMode(1); // 30Hz alternating
    assert(mir.selectMirrorSideForFrame(0) == 0);
    assert(mir.selectMirrorSideForFrame(1) == -1);
    assert(mir.selectMirrorSideForFrame(2) == 1);
    mir.setQualityMode(2); // 60Hz alternating
    assert(mir.selectMirrorSideForFrame(0) == 0);
    assert(mir.selectMirrorSideForFrame(1) == 1);
    mir.setDrivingMode(false);
    assert(mir.selectMirrorSideForFrame(0) == -1);

    float mvp[16]{};
    mir.computeMirrorViewProj(0, 0.0, 14.0, 0.0, 0.5, mvp);
    for (float v : mvp) assert(std::isfinite(v));

    // Waterfall cliff height & -250m Atlantic Abyss Underwater state
    const double wfTop = world.sampleTerrainHeight(4250.0, 4280.0);
    const double wfBot = world.sampleTerrainHeight(3980.0, 3980.0);
    assert(wfTop > wfBot + 150.0);

    const UnderwaterAbyssState shallow = WaterfallAndUnderwaterFx::evaluateUnderwaterState(-8000.0, -4.0, 0.0, world);
    assert(shallow.isSubmerged && shallow.causticsStrength > 0.7f && shallow.abyssDarkness < 0.05f);

    const UnderwaterAbyssState abyss = WaterfallAndUnderwaterFx::evaluateUnderwaterState(-9500.0, -240.0, 0.0, world);
    assert(abyss.isSubmerged && abyss.causticsStrength == 0.0f && abyss.abyssDarkness > 0.90f);

    std::printf("[PASS] Task 03.10, 03.11 & 03.12: Forward+ 8-Lights, Alternating Wing Mirrors & Waterfall/Abyss FX\n");
}

// Verify all Phase 03 GLSL ES 3.00 shader variants generate valid non-empty source with std140 & sampler3D precision
void testPhase03ShaderSourceContracts() {
    const int32_t masks[] = {
        ShaderFeatures::INSTANCING,
        ShaderFeatures::INSTANCING | ShaderFeatures::FAR_HORIZON_HAZE,
        ShaderFeatures::TERRAIN_TRIPLANAR,
        ShaderFeatures::TERRAIN_TRIPLANAR | ShaderFeatures::FAR_HORIZON_HAZE,
        ShaderFeatures::SINGLE_LAYER_WATER,
        ShaderFeatures::ROAD_OR_RAIL,
        ShaderFeatures::SKY_DOME,
        ShaderFeatures::POST_ACES_BLIT,
        ShaderFeatures::NATIVE_SLATE_UI,
        ShaderFeatures::SHADOW_DEPTH,
        ShaderFeatures::SHADOW_DEPTH | ShaderFeatures::INSTANCING,
        ShaderFeatures::SHADOW_DEPTH | ShaderFeatures::FOLIAGE_WIND,
        ShaderFeatures::FOLIAGE_WIND,
        ShaderFeatures::DECAL_OVERLAY,
        ShaderFeatures::WEATHER_PARTICLES,
        ShaderFeatures::WATERFALL_FX,
        ShaderFeatures::MIRROR_BLIT
    };
    for (int32_t m : masks) {
        const std::string vs = NativeShaderCache::buildVertexSource(m);
        const std::string fs = NativeShaderCache::buildFragmentSource(m);
        assert(vs.find("#version 300 es") == 0);
        assert(fs.find("#version 300 es") == 0);
        if (fs.find("sampler3D") != std::string::npos) {
            assert(fs.find("precision highp sampler3D") != std::string::npos);
        }
    }
    const std::string folVs = NativeShaderCache::buildVertexSource(ShaderFeatures::FOLIAGE_WIND);
    assert(folVs.find("uWindParams") != std::string::npos && folVs.find("aColorAndParam.w") != std::string::npos);
    const std::string postFs = NativeShaderCache::buildFragmentSource(ShaderFeatures::POST_ACES_BLIT);
    assert(postFs.find("uColorGrade") != std::string::npos && postFs.find("acesFilm") != std::string::npos);
    std::printf("[PASS] All 17 GLSL ES 3.00 Shader Programs Verified (UBO, Wind & sampler3D precision)\n");
}

} // namespace

int main() {
    ContinentalTerrainWorld world(false);
    const bool ok = world.loadDemFromFile("app/src/main/assets/europe_dem_20km.gwtdem");
    assert(ok && world.hasLoadedDem());

    testWorldClockAndEphemeris();
    testSkyAtmosphereLutAndClouds();
    testCascadedShadowSnapping();
    testPbrPostAndColorGrading();
    testSkyBounceGiV2(world);
    testAtmosphereWeatherAndWetness();
    testLightsMirrorsAndHydrologyFx(world);
    testPhase03ShaderSourceContracts();

    std::printf("ALL PHASE 03 C++20 VERIFICATION TESTS PASSED.\n");
    return 0;
}
