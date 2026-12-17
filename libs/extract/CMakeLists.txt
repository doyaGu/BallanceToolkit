add_library(btk_extract ${BTK_LIB_TYPE}
    src/check.cpp
    src/elements.cpp
    src/resource_cuts.cpp
    src/layer.cpp
    src/materials.cpp
    src/motion.cpp
    src/release.cpp
    src/scene.cpp
    src/summary.cpp
    src/surfaces.cpp
    src/unpack.cpp
)
add_library(btk::extract ALIAS btk_extract)

target_include_directories(btk_extract
    PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include"
)

target_link_libraries(btk_extract
    PUBLIC
        btk_build_options
        btk::core
        btk::game
)
