# Embed BallanceToolkit JSON specs, data catalogs, and preview assets into C++20
# read-only tables for single-binary portable execution (with external override support).

set(BTK_EMBEDDED_ASSET_SPECS
    "specs/game_rules.json|ballance/specs/game_rules.json"
    "specs/gltf_rules.json|ballance/specs/gltf_rules.json"
    "specs/mechanism_rules.json|ballance/specs/mechanism_rules.json"
    "specs/physics_calibration.json|ballance/specs/physics_calibration.json"
    "specs/piece_catalog.json|ballance/specs/piece_catalog.json"
    "specs/plan_archetypes.json|ballance/specs/plan_archetypes.json"
    "specs/room_catalog.json|ballance/specs/room_catalog.json"
    "specs/script_rules.json|ballance/specs/script_rules.json"
    "data/base_ballance_bb_manifest.json|data/base_ballance_bb_manifest.json"
    "data/level_materials.json|data/level_materials.json"
    "data/mechanism_parameters.json|data/mechanism_parameters.json"
    "data/motion_catalog.json|data/motion_catalog.json"
    "data/resource_catalog.json|data/resource_catalog.json"
    "route/piece_guide.json|ballance/route/piece_guide.json"
    "web/live_page.html|ballance/live_page.html"
    "web/view3d.js|ballance/view3d.js"
    "web/timeline.html|ballance/verify/timeline.html"
    "verify/ToolkitProbe.mod.as|ballance/verify/ToolkitProbe.mod.as"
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
