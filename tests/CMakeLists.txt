add_executable(btk_tests
    test_phase0_foundation.cpp
    test_phase1_core_game.cpp
    test_phase1_core_kit.cpp
    test_phase1_route_geom.cpp
    test_phase1_layout.cpp
    test_phase2_runtime_extract.cpp
    test_phase2_verify_cli.cpp
    test_phase3_autoplay_core.cpp
    test_phase4_autoplay_solver.cpp
    test_autoplay_policy.cpp
    test_phase5_kit.cpp
    test_phase5_route_rooms_plan.cpp
    test_phase6_view_verify.cpp
    test_phase7_cli.cpp
    test_specialized.cpp
)

add_dependencies(btk_tests btk)
target_compile_definitions(btk_tests
    PRIVATE
        BTK_BIN="$<TARGET_FILE:btk>"
)

target_link_libraries(btk_tests
    PRIVATE
        btk_build_options
        btk::view
        btk::rooms
        btk::plan
        btk::verify
        Catch2::Catch2WithMain
)

catch_discover_tests(btk_tests)
