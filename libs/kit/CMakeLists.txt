add_library(btk_kit ${BTK_LIB_TYPE}
    src/architecture.cpp
    src/cage.cpp
    src/floors.cpp
    src/joints.cpp
    src/knot.cpp
    src/layer.cpp
    src/pieces.cpp
    src/polygons.cpp
    src/railings.cpp
    src/rails.cpp
    src/sculpt.cpp
    src/profiles.cpp
    src/shapes.cpp
)
add_library(btk::kit ALIAS btk_kit)

target_include_directories(btk_kit
    PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include"
)

target_link_libraries(btk_kit
    PUBLIC
        btk_build_options
        btk::core
)
