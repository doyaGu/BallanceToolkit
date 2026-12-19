add_library(btk_rooms ${BTK_LIB_TYPE}
    src/board.cpp
    src/catalog.cpp
    src/compile.cpp
    src/layer.cpp
    src/solve.cpp
    src/primitives.cpp
)
add_library(btk::rooms ALIAS btk_rooms)

target_include_directories(btk_rooms
    PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include"
)

target_link_libraries(btk_rooms
    PUBLIC
        btk_build_options
        btk::core
        btk::game
        btk::kit
        btk::extract
        btk::route
)
