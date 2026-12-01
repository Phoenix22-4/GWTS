cmake_minimum_required(VERSION 3.22.1)
project(gwts_engine LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

add_library(
    gwts_engine
    SHARED
    gwts_math.cpp
    gwts_spatial.cpp
    gwts_virtual_geo.cpp
    gwts_world.cpp
    gwts_time_of_day.cpp
    gwts_atmosphere.cpp
    gwts_sky_atmosphere.cpp
    gwts_cloud_layer.cpp
    gwts_shadow_csm.cpp
    gwts_pbr_post.cpp
    gwts_skybounce_gi.cpp
    gwts_light_cluster.cpp
    gwts_weather.cpp
    gwts_wetness_fx.cpp
    gwts_mirror_renderer.cpp
    gwts_waterfall_fx.cpp
    gwts_slate_hud.cpp
    gwts_shader_cache.cpp
    gwts_rhi_gles3.cpp
    gwts_jni.cpp
)

target_compile_options(
    gwts_engine
    PRIVATE
    -O3
    -Wall
    -Wextra
    -Wno-unused-parameter
)

find_library(log-lib log)
find_library(android-lib android)
find_library(GLESv3-lib GLESv3)
find_library(EGL-lib EGL)

target_link_libraries(
    gwts_engine
    ${log-lib}
    ${android-lib}
    ${GLESv3-lib}
    ${EGL-lib}
    z
    m
)
