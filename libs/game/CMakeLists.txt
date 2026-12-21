add_library(btk_game ${BTK_LIB_TYPE}
    src/ballistics.cpp
    src/catalog.cpp
    src/death_zone_timing.cpp
    src/layer.cpp
)
add_library(btk::game ALIAS btk_game)

target_include_directories(btk_game
    PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include"
)

target_link_libraries(btk_game
    PUBLIC
        btk_build_options
        btk::core
)
