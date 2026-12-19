add_library(btk_view ${BTK_LIB_TYPE}
    src/client.cpp
    src/canvas.cpp
    src/diagnostic_export.cpp
    src/layer.cpp
    src/overlays.cpp
    src/preview.cpp
    src/render.cpp
    src/sheet.cpp
    src/visual.cpp
    src/web3d.cpp
)
add_library(btk::view ALIAS btk_view)

target_include_directories(btk_view
    PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include"
)

target_link_libraries(btk_view
    PUBLIC
        btk_build_options
        btk::core
        btk::game
        btk::extract
    PRIVATE
        btk_stb
)
