add_library(btk_plan ${BTK_LIB_TYPE}
    src/archetypes.cpp
    src/compiler.cpp
    src/layer.cpp
    src/returns.cpp
    src/router.cpp
)
add_library(btk::plan ALIAS btk_plan)

target_include_directories(btk_plan
    PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include"
)

target_link_libraries(btk_plan
    PUBLIC
        btk_build_options
        btk::core
        btk::game
        btk::kit
        btk::route
)
