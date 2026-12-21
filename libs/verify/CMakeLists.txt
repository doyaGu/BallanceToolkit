add_library(btk_verify ${BTK_LIB_TYPE}
    src/acceptance.cpp
    src/camera_occlusion.cpp
    src/constraints.cpp
    src/compare.cpp
    src/compare_scripts.cpp
    src/gaps.cpp
    src/geometry.cpp
    src/layer.cpp
    src/models.cpp
    src/movie.cpp
    src/native_branches.cpp
    src/native_evidence.cpp
    src/native_receivers.cpp
    src/penetration.cpp
    src/physics.cpp
    src/playback.cpp
    src/playtest.cpp
    src/report.cpp
    src/readability.cpp
    src/room_trials.cpp
    src/room_solutions.cpp
    src/shadow_render.cpp
    src/scenario_actions.cpp
    src/space.cpp
    src/specialized.cpp
    src/suites.cpp
    src/tolerance.cpp
    src/topology.cpp
    src/tempo.cpp
    src/traces.cpp
)
add_library(btk::verify ALIAS btk_verify)

target_include_directories(btk_verify
    PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include"
)

target_link_libraries(btk_verify
    PUBLIC
        btk_build_options
        btk::core
        btk::game
        btk::runtime
        btk::extract
        btk::route
        btk::autoplay
    PRIVATE
        btk_stb
)
