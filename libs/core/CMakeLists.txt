add_library(btk_core ${BTK_LIB_TYPE}
    src/bridge.cpp
    src/machine.cpp
    src/puzzle.cpp
    src/config.cpp
    src/embedded_assets_loader.cpp
    src/gltf.cpp
    src/jsonlines.cpp
    src/libnmo_bridge.cpp
    src/libnmo_locator.cpp
    src/nmo.cpp
    src/obj.cpp
    src/path.cpp
    src/process.cpp
    src/project.cpp
    src/project_extras.cpp
    src/registry.cpp
    src/shadow.cpp
    "${BTK_EMBEDDED_GENERATED_CPP}"
)
add_library(btk::core ALIAS btk_core)
add_dependencies(btk_core btk_embed_assets)

target_include_directories(btk_core
    PUBLIC
        "${CMAKE_CURRENT_SOURCE_DIR}/include"
)

target_link_libraries(btk_core
    PUBLIC
        btk_build_options
        yyjson
        tomlplusplus::tomlplusplus
)

if(UNIX AND NOT APPLE)
    target_link_libraries(btk_core PRIVATE ${CMAKE_DL_LIBS})
endif()
