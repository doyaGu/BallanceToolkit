add_executable(btk_tests
    test_phase0_foundation.cpp
    test_phase1_core_game.cpp
    test_core_kit_parity.cpp
    test_route_geometry_parity.cpp
    test_route_layout_parity.cpp
    test_scene_rooms.cpp
    test_advanced_geometry.cpp
    test_journey.cpp
    test_native_evidence.cpp
    test_phase2_runtime_extract.cpp
    test_verify_cli_parity.cpp
    test_phase3_autoplay_core.cpp
    test_rooms_parity.cpp
    test_plan_parity.cpp
    test_phase4_autoplay_solver.cpp
    test_extract_parity.cpp
    test_view_parity.cpp
    test_web3d_glb_parity.cpp
    test_autoplay_policy.cpp
    test_phase5_kit.cpp
    test_phase5_route_rooms_plan.cpp
    test_phase6_view_verify.cpp
    test_phase7_cli.cpp
    test_design.cpp
    test_client.cpp
    test_constraints.cpp
    test_physics.cpp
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
