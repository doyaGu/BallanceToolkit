"""Tools for Ballance levels on top of libnmo's nmo CLI.

The package is strictly layered; lower layers never depend on higher ones
(except two explicit post-build release/scenery validation hooks):

- core: Ballance-agnostic foundations -- XZ/3D geometry and scalar validation
  (geometry), analytic curves and paths (formula, path), spatial indexing
  (space, surface), OBJ/AABB mesh primitives (obj), shadow triangle math
  (shadow), nmo CLI wrapper (nmo), and project manifests/atomic packing
  (project, evidence);
- game: facts measured from retail Ballance -- groups and element catalog
  (catalog), dimensions and trigger radii (measures), materials (materials),
  native resource specs (resources), and DepthTestCubes polling timing budget
  (death_zone_timing);
- kit: procedural original-style geometry -- grid floors (floors), off-grid
  pieces (pieces), rails (rails), railings (railings), polygons/shapes/sculpt
  (polygons, shapes, architecture, sculpt);
- extract: reading and checking retail/built `.nmo` files -- element/material/
  motion/resource extraction and static level release checks (check);
- view: drawing a level from any side with route/trace overlays (scene,
  render, overlays, sheet);
- route: the single canonical `route.json` compiler -- topology/layout
  (layout, pieces, freeform, vertical, room_slice, ports, editing, templates),
  clearance/layered death zones (spaces, clashes, passages, falls,
  layered_falls), witness/gameplay contracts (witness, gameplay), shadow-safe
  65k mesh partitioning (shadow_split), manifest and incremental builds
  (manifest, build, incremental);
- rooms: high-level multi-sector 3D room-board authoring & compiler built on
  top of route (primitives, semantics, board, plus slice compatibility);
- plan: deterministic 3D obstacle-avoiding router and `level_graph.json` ->
  `route.json` front-end (calibration, graph, router, compiler);
- verify & autoplay: live IVP verification gates (routes, compare, checkpoint,
  clearance, gameplay, play, scenarios, shortcuts, tolerance) and headless
  autonomous solving/search (sim, pool, terrain, search, guide, seek, solve).

The command line tools in apps/ballance/scripts are thin: they parse their
arguments and call into here.
"""
