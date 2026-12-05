"""Data-driven, layered tools for Ballance levels on top of libnmo's nmo CLI.

The package is strictly layered, lower layers never depending on higher ones:
core < game < (kit, runtime, extract) < (view, route) < (rooms, plan) <
autoplay < verify.  `tests/test_architecture_boundaries.py` holds the exact
table, rejects allowances no module uses, and rejects forwarding modules and
aliases: every name is imported from the module that defines it.

- specs (`ballance/specs/*.json`): declarative JSON specifications for retail
  game rules (`game_rules.json`), empirically measured IVP physics calibration
  (`physics_calibration.json`), route piece traits (`piece_catalog.json`),
  room-board topology/geometry (`room_catalog.json`), and planner archetypes
  (`plan_archetypes.json`);
- core: foundational types/vectors (`types`), unified diagnostics/gate results
  (`diagnostics`), generic handler/spec registries (`registry`), geometry,
  registry-driven analytic curves/paths (`formula`, `path`), spatial indexing,
  OBJ/AABB/shadow math, the nmo CLI wrapper and the single libnmo locator
  (`libnmo`), and atomic project packing that takes its level checks from the
  caller;
- game: retail Ballance facts backed by `specs/` (`catalog`, `measures`,
  `materials`, `resources`, `death_zone_timing`);
- kit: procedural original-style geometry (`floors`, `pieces`, `rails`,
  `railings`, `polygons`, `shapes`, `architecture`, registry-driven `sculpt`);
- extract: reading levels — retail extraction (`elements`, `resources`), the
  objects of a level file or built folder (`scene`), rule-driven `.nmo`
  checking (`check` `LEVEL_CHECK_RULES`) and checked release packing
  (`release`);
- view: rendering a scene from any side, overlays, sheets and GLB export;
- route: strictly acyclic canonical `route.json` compiler organized into
  hierarchical sub-packages:
  - `route.ir`: leaf IR (`identity`, `specs` `PIECE_CATALOG`, `ports`, `model`);
  - `route.mechanisms`: pure mechanism parameter schemas (`params`);
  - `route.adapters`: primitive handlers (`primitives`) + `PIECE_REGISTRY`
    dispatcher (`dispatch`);
  - layout/editing/templates/freeform/vertical/room_slice, clearance/layered
    death zones, shadow-safe 65k splitting, witness/gameplay, manifest & build,
    and the exported-scenery check the build runs (`scenery_check`);
- rooms & plan: data-driven authoring front-ends built strictly on `route` —
  multi-sector 3D room-board compiler (`rooms.catalog`, `LINK_EMITTERS`,
  `semantics`, `board`) and deterministic 3D obstacle-avoiding graph planner
  (`plan.archetypes`, `calibration`, `graph`, `router`, `compiler`);
- runtime: thin low-level execution layer (`harness`, `control`, `run_input`)
  depending strictly on `core` and `game` (shared by `autoplay` and `verify`
  so `autoplay` never depends on `verify`);
- autoplay: headless autonomous solving (`PoolConnection`, `MeasuredConnection`,
  `SimPool`, `PoolSim`, `Sim`, `space`, `Guide`, `Seeker`, `Solver`, `Refiner`)
  on scenes from `extract`, never on `route` or `view`, strictly below `verify`;
- verify: declarative `VERIFICATION_GATES` (`verify.gates`, `verify.report`),
  shared IVP parsers (`verify.ivp`), route/structural verifiers
  (`routes`, `compare`, `semantic_solver`, `anti_cheese`, `scenarios`, `shortcuts`, `tolerance`);
- cli / `__main__`: unified `python3 -m ballance` CLI and declarative
  `pipeline` runner orchestrating all layers from top-level entrypoints.
"""
