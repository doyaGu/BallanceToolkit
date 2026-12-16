add_library(btk_autoplay ${BTK_LIB_TYPE}
    src/ballistics.cpp
    src/book.cpp
    src/explore.cpp
    src/graph_algo.cpp
    src/guide.cpp
    src/layer.cpp
    src/learn.cpp
    src/level.cpp
    src/modules.cpp
    src/objectives.cpp
    src/plan.cpp
    src/pool.cpp
    src/fork_session.cpp
    src/refine.cpp
    src/regions.cpp
    src/runner.cpp
    src/search.cpp
    src/seek.cpp
    src/seek_objectives.cpp
    src/solve.cpp
    src/solve_mechanisms.cpp
    src/solve_specials.cpp
    src/space.cpp
    src/steer.cpp
    src/ways.cpp
)
add_library(btk::autoplay ALIAS btk_autoplay)

target_include_directories(btk_autoplay
    PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include"
)

target_link_libraries(btk_autoplay
    PUBLIC
        btk_build_options
        btk::core
        btk::game
        btk::kit
        btk::runtime
        btk::extract
)
