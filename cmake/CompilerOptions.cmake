# C++20 compiler, warning, sanitizer, and ccache configuration.

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)

set(CMAKE_POSITION_INDEPENDENT_CODE ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

if(BTK_STATIC_RUNTIME AND MSVC)
    set(CMAKE_MSVC_RUNTIME_LIBRARY "MultiThreaded$<$<CONFIG:Debug>:Debug>")
endif()

if(BTK_USE_CCACHE AND NOT CMAKE_CXX_COMPILER_LAUNCHER)
    find_program(BTK_CCACHE_PROGRAM ccache)
    if(BTK_CCACHE_PROGRAM)
        set(CMAKE_C_COMPILER_LAUNCHER "${BTK_CCACHE_PROGRAM}")
        set(CMAKE_CXX_COMPILER_LAUNCHER "${BTK_CCACHE_PROGRAM}")
        message(STATUS "btk: using ccache (${BTK_CCACHE_PROGRAM})")
    endif()
endif()

add_library(btk_build_options INTERFACE)
target_compile_definitions(btk_build_options INTERFACE
    BTK_VERSION_STRING="${PROJECT_VERSION}"
)

if(MSVC)
    target_compile_options(btk_build_options INTERFACE
        /W4
        /permissive-
        /Zc:__cplusplus
        /utf-8
    )
    target_compile_definitions(btk_build_options INTERFACE
        NOMINMAX
        WIN32_LEAN_AND_MEAN
        _CRT_SECURE_NO_WARNINGS
    )
else()
    target_compile_options(btk_build_options INTERFACE
        -Wall
        -Wextra
        -Wpedantic
        -Wno-unused-parameter
    )
    if(BTK_STATIC_RUNTIME AND UNIX AND NOT APPLE)
        target_link_options(btk_build_options INTERFACE
            -static-libstdc++
            -static-libgcc
        )
    endif()
endif()

set(_btk_sanitizers "")
if(BTK_ENABLE_ASAN)
    list(APPEND _btk_sanitizers address)
endif()
if(BTK_ENABLE_UBSAN)
    list(APPEND _btk_sanitizers undefined)
endif()
if(BTK_ENABLE_TSAN)
    list(APPEND _btk_sanitizers thread)
endif()

if(_btk_sanitizers)
    if(MSVC)
        if(BTK_ENABLE_ASAN)
            target_compile_options(btk_build_options INTERFACE /fsanitize=address)
        endif()
    else()
        list(JOIN _btk_sanitizers "," _btk_san_list)
        target_compile_options(btk_build_options INTERFACE
            "-fsanitize=${_btk_san_list}"
            -fno-omit-frame-pointer
        )
        target_link_options(btk_build_options INTERFACE
            "-fsanitize=${_btk_san_list}"
        )
    endif()
endif()
