add_executable(btk_tests
    test_phase0_foundation.cpp
    test_phase1_core_game.cpp
    test_phase2_runtime_extract.cpp
    test_phase3_autoplay_core.cpp
    test_phase4_autoplay_solver.cpp
    test_phase5_kit.cpp
    test_phase5_route_rooms_plan.cpp
    test_phase6_view_verify.cpp
    test_phase7_cli.cpp
)

add_dependencies(btk_tests ballance)
target_compile_definitions(btk_tests
    PRIVATE
        BTK_BALLANCE_BIN="$<TARGET_FILE:ballance>"
)

target_link_libraries(btk_tests
    PRIVATE
        btk_build_options
        btk::core
        btk::game
        btk::kit
        btk::runtime
        btk::extract
        btk::view
        btk::route
        btk::rooms
        btk::plan
        btk::autoplay
        btk::verify
        Catch2::Catch2WithMain
)

catch_discover_tests(btk_tests)
