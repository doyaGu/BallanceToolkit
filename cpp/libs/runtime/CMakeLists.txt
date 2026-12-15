add_library(btk_runtime ${BTK_LIB_TYPE}
    src/bodies.cpp
    src/control.cpp
    src/harness.cpp
    src/layer.cpp
)
add_library(btk::runtime ALIAS btk_runtime)

target_include_directories(btk_runtime
    PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include"
)

target_link_libraries(btk_runtime
    PUBLIC
        btk_build_options
        btk::core
        btk::game
)
