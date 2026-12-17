cmake_minimum_required(VERSION 3.24)

project(ballance_toolkit
    VERSION 0.1.0
    DESCRIPTION "C++20 toolchain for building, checking, playing, and solving Ballance levels on top of libnmo"
    LANGUAGES C CXX
)

option(BTK_BUILD_SHARED "Build internal btk_* layer libraries as shared libraries" OFF)
option(BTK_BUILD_TESTS "Build Catch2 C++ unit and audit tests" ON)
option(BTK_ENABLE_ASAN "Enable AddressSanitizer" OFF)
option(BTK_ENABLE_UBSAN "Enable UndefinedBehaviorSanitizer" OFF)
option(BTK_ENABLE_TSAN "Enable ThreadSanitizer" OFF)
option(BTK_USE_CCACHE "Use ccache compiler launcher when available" ON)
option(BTK_BUILD_PYTHON_BINDINGS "Build optional nanobind Python compatibility module" OFF)

set(BTK_REPO_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/.." CACHE INTERNAL "BallanceToolkit repository root")

list(APPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/cmake")

include(CompilerOptions)
include(Dependencies)
include(EmbedAssets)
include(LayerAudit)

if(BTK_BUILD_SHARED)
    set(BTK_LIB_TYPE SHARED)
    if(WIN32)
        set(CMAKE_WINDOWS_EXPORT_ALL_SYMBOLS ON)
    endif()
else()
    set(BTK_LIB_TYPE STATIC)
endif()

# Enforce exact architectural layering matching tests/test_architecture_boundaries.py:
# core < game < (kit, runtime, extract) < (view, route) < (rooms, plan) < autoplay < verify
add_subdirectory(libs/core)
add_subdirectory(libs/game)
add_subdirectory(libs/kit)
add_subdirectory(libs/runtime)
add_subdirectory(libs/extract)
add_subdirectory(libs/view)
add_subdirectory(libs/route)
add_subdirectory(libs/rooms)
add_subdirectory(libs/plan)
add_subdirectory(libs/autoplay)
add_subdirectory(libs/verify)

add_subdirectory(apps/ballance)
add_subdirectory(apps/parity)
add_subdirectory(apps/bench_autoplay)

if(BTK_BUILD_PYTHON_BINDINGS)
    add_subdirectory(bindings/python)
endif()

if(BTK_BUILD_TESTS)
    enable_testing()
    btk_register_layer_audit()
    add_subdirectory(tests)
endif()
