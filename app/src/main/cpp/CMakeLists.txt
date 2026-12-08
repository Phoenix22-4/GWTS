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
    gwts_road_solver.cpp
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
    gwts_gltf_loader.cpp
    gwts_ktx2_loader.cpp
    gwts_meshlet_asset.cpp
    gwts_urban_builder.cpp
    gwts_foliage.cpp
    gwts_power_grid.cpp
    gwts_street_furniture.cpp
    gwts_vehicle_registry.cpp
    gwts_interactive_props.cpp
    gwts_decals.cpp
    gwts_asset_budget.cpp
    gwts_physics_rb.cpp
    gwts_narrowphase.cpp
    gwts_suspension.cpp
    gwts_tire_model.cpp
    gwts_powertrain.cpp
    gwts_braking.cpp
    gwts_trailer_coupling.cpp
    gwts_buoyancy.cpp
    gwts_flight_dynamics.cpp
    gwts_train_dynamics.cpp
    gwts_moto_damage.cpp
    gwts_crosswind.cpp
    gwts_door_animator.cpp
    gwts_entry_exit.cpp
    gwts_input_context.cpp
    gwts_class_truck.cpp
    gwts_class_van.cpp
    gwts_class_car.cpp
    gwts_class_bus.cpp
    gwts_class_moto.cpp
    gwts_class_train.cpp
    gwts_class_ship.cpp
    gwts_class_plane.cpp
    gwts_career.cpp
    gwts_audio.cpp
    gwts_character_skin.cpp
    gwts_player_mover.cpp
    gwts_foot_ik.cpp
    gwts_hand_ik.cpp
    gwts_interaction_ray.cpp
    gwts_walkaround.cpp
    gwts_pedestrian_mass.cpp
    gwts_crowd_scheduler.cpp
    gwts_ai_driver_visuals.cpp
    gwts_moving_platform.cpp
    gwts_footsteps.cpp
    gwts_renderer.cpp
    gwts_traffic_patterns.cpp
    gwts_intersections.cpp
    gwts_traffic_mass.cpp
    gwts_traffic_idm.cpp
    gwts_traffic_overtake.cpp
    gwts_rail_scheduler.cpp
    gwts_maritime_scheduler.cpp
    gwts_air_traffic.cpp
    gwts_traffic_law.cpp
    gwts_terminal_machinery.cpp
    gwts_traffic_watchdog.cpp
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
find_library(opensles-lib OpenSLES)

target_link_libraries(
    gwts_engine
    ${log-lib}
    ${android-lib}
    ${GLESv3-lib}
    ${EGL-lib}
    ${opensles-lib}
    z
    m
)
