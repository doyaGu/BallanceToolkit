# Embed BallanceToolkit JSON specs, data catalogs, and preview assets into C++20
# read-only tables for single-binary portable execution (with external override support).

set(BTK_EMBEDDED_ASSET_SPECS
    "templates/graph.json|assets/templates/graph.json"
    "specs/game_rules.json|assets/specs/game_rules.json"
    "specs/gltf_rules.json|assets/specs/gltf_rules.json"
    "specs/machine_presets.json|assets/specs/machine_presets.json"
    "specs/mechanism_rules.json|assets/specs/mechanism_rules.json"
    "specs/physics_calibration.json|assets/specs/physics_calibration.json"
    "specs/piece_catalog.json|assets/specs/piece_catalog.json"
    "specs/plan_archetypes.json|assets/specs/plan_archetypes.json"
    "specs/room_catalog.json|assets/specs/room_catalog.json"
    "specs/script_rules.json|assets/specs/script_rules.json"
    "data/base_ballance_bb_manifest.json|data/base_ballance_bb_manifest.json"
    "data/level_materials.json|data/level_materials.json"
    "data/mechanism_parameters.json|data/mechanism_parameters.json"
    "data/motion_catalog.json|data/motion_catalog.json"
    "data/resource_catalog.json|data/resource_catalog.json"
    "route/piece_guide.json|assets/route/piece_guide.json"
    "web/editor.html|assets/web/editor.html"
    "web/live_page.html|assets/web/live_page.html"
    "web/view3d.js|assets/web/view3d.js"
    "web/timeline.html|assets/web/timeline.html"
    "web/tas.html|assets/web/tas.html"
    "web/visual.html|assets/web/visual.html"
    "verify/Playback.as|assets/verify/Playback.as"
    "verify/Playback.lua|assets/verify/Playback.lua"
    "verify/PlaybackEvents.lua|assets/verify/PlaybackEvents.lua"
    "verify/LevelLoader.lua|assets/verify/LevelLoader.lua"
    "verify/LifeParticles.lua|assets/verify/LifeParticles.lua"
    "verify/ToolkitProbe.mod.as|assets/verify/ToolkitProbe.mod.as"
)

set(BTK_EMBEDDED_GENERATED_CPP "${CMAKE_CURRENT_BINARY_DIR}/generated/btk_embedded_assets.cpp")
set(_btk_asset_deps "")
foreach(_entry IN LISTS BTK_EMBEDDED_ASSET_SPECS)
    string(REPLACE "|" ";" _parts "${_entry}")
    list(GET _parts 1 _rel_path)
    list(APPEND _btk_asset_deps "${BTK_REPO_ROOT}/${_rel_path}")
endforeach()

string(JOIN ";" _btk_asset_specs_arg ${BTK_EMBEDDED_ASSET_SPECS})

add_custom_command(
    OUTPUT "${BTK_EMBEDDED_GENERATED_CPP}"
    COMMAND "${CMAKE_COMMAND}"
        "-DREPO_ROOT=${BTK_REPO_ROOT}"
        "-DOUTPUT_CPP=${BTK_EMBEDDED_GENERATED_CPP}"
        "-DASSET_SPECS=${_btk_asset_specs_arg}"
        -P "${CMAKE_CURRENT_SOURCE_DIR}/cmake/GenerateEmbeddedAssets.cmake"
    DEPENDS
        "${CMAKE_CURRENT_SOURCE_DIR}/cmake/GenerateEmbeddedAssets.cmake"
        ${_btk_asset_deps}
    COMMENT "Embedding BallanceToolkit specs, catalogs, and web assets"
    VERBATIM
)

add_custom_target(btk_embed_assets DEPENDS "${BTK_EMBEDDED_GENERATED_CPP}")
set_source_files_properties("${BTK_EMBEDDED_GENERATED_CPP}" PROPERTIES GENERATED TRUE)
