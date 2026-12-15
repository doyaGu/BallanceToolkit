add_library(btk_extract ${BTK_LIB_TYPE}
    src/layer.cpp
    src/scene.cpp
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
