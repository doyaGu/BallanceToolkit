add_library(btk_route ${BTK_LIB_TYPE}
    src/analysis.cpp
    src/attachments.cpp
    src/falls.cpp
    src/freeform.cpp
    src/layer.cpp
    src/layout.cpp
    src/pieces.cpp
    src/progression.cpp
    src/journey.cpp
    src/room_slice.cpp
    src/scenery.cpp
    src/scene_art.cpp
    src/scene_inlays.cpp
    src/scene_deck.cpp
    src/scene_graphs.cpp
    src/scene_source.cpp
    src/scene_rooms.cpp
    src/scene_transaction.cpp
    src/scene_tracks.cpp
    src/schema.cpp
    src/shadow_split.cpp
    src/specs.cpp
    src/vertical.cpp
)
add_library(btk::route ALIAS btk_route)

target_include_directories(btk_route
    PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include"
)

target_link_libraries(btk_route
    PUBLIC
        btk_build_options
        btk::core
        btk::game
        btk::kit
        btk::extract
)
