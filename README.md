# BallanceToolkit

Tools to build, check, play and solve custom **Ballance** levels, on top of
[libnmo](https://github.com/doyaGu/libnmo). The custom maps in
[BallanceMaps](https://github.com/doyaGu/BallanceMaps) are made with it.

The toolchain grew inside libnmo (`apps/ballance`, `apps/ballance-editor`) and
was split out with its history. libnmo keeps only the small checkpoint
harness its engine tests use.

## What it does

### Author and build levels

- **Route compiler** (`ballance.route`): compiles a `route.json` of pieces
  (roads, rails, log bridges, floating platforms, the original mechanisms,
  free-form rail and floor paths, holed platforms) into a level project. It
  also lays the death zones, splits shadow meshes and places the start and
  checkpoints.
- **Room boards** (`ballance.rooms`): rooms and links on a multi-level 3D grid,
  compiled to a route.
- **Planner** (`ballance.plan`): turns a `level_graph.json` of nodes into an
  obstacle-avoiding route.
- **Procedural kit** (`ballance.kit`): floors, rails, railings, polygon
  platforms and architecture in the style of the original levels.
- **Packing** (`pack`, `scripts/ballance_pack_level.py`): packs a project into
  an `.nmo` atomically and refuses it if the level checks fail.
- **Scaffold and pipelines** (`init`, `pipeline`): a starter project, and one
  JSON file that runs plan → build → pack → verify → preview → solve.

### Read the original game

- **Extraction** (`ballance.extract`): exports element meshes, materials,
  resources and mechanism motion from the original levels
  (`ballance_level_elements.py`, `ballance_level_materials.py`,
  `ballance_resource_catalog.py`, `ballance_motion_catalog.py`).
- **Game data** (`ballance.game`, `ballance/specs/*.json`): the original
  game's dimensions, materials and resources, plus game rules and measured
  physics, kept as declarative tables.

### Check and verify

- **Static checks** (`check`): Virtools and Ballance structure rules for an
  `.nmo` file.
- **Structural compare** (`compare`): compares two `.nmo` files object by
  object.
- **Physics verification** (`verify`): plays the level in libnmo with IVP
  physics and checks it against declarative gates. The gates cover traversal,
  landings, clearance, death-zone timing, mechanism motion, multiple and decoy
  routes, replayable scenarios, shortcuts and perturbation tolerance.
- **Anti-cheese fuzzing** (`fuzz`): a fixed-seed fuzzer; each finding is
  confirmed by replaying it in a fresh world.
- **Camera and shadows** (`camera`, `shadow-check`): occlusion, continuity and
  lookahead diagnostics, plus a shadow regression check.

### Preview and play

- **Previews** (`preview`, `ballance_map_view.py`): renders views from any
  side, with camera-occlusion overlays and ball traces.
- **Scene export** (`export-scene`): GLB with toggleable diagnostic layers.
- **Play** (`ballance_play_level.py`): runs a level headless or in a window,
  from any sector, steered by you or by the autopilot.

### Solve levels by themselves

The solvers take any level: an original level's number (1..13), any `.nmo`
level file, or a level project folder, which is packed first. A project's
`route_sectors.json` gives each sector's starting ball, and an original's
comes from the game's level table. Any other level starts with the wooden
ball; `ballance_seek_level.py` and `solve` take `--ball` to change it.

- **Planned paths** (`ballance_autoplay.py`): searches a path over the level's
  ground and writes autopilot points for `nmo behavior run --steer`.
- **Search in the game** (`ballance_seek_level.py`, `solve`, `refine`):
  branches the running game with fork snapshots or a checkpoint pool,
  guided by cost estimates and an action book. Every route it finds is
  replayed in a fresh process before it counts.
- **Exploration and learning**: a level explorer with no plan
  (`ballance_explore_level.py`) and a PPO local-driving learner
  (`ballance_learn_level.py`, needs `.[learn]`).
- **Pool check** (`ballance_verify_pool_search.py`): the same sector search at
  several pool widths must keep the same candidates.

### Level editor

`editor/` is a browser level editor on top of the toolchain: a standard-library
HTTP server and plain JavaScript, with route editing, previews and local play.
Its development is paused.

## Layers

The package is layered, and a package imports only the ones below it:

```
core < game < (kit, runtime, extract) < (view, route) < (rooms, plan) < autoplay < verify
```

| Package | Holds | May import |
| --- | --- | --- |
| `core` | types, geometry, spec registries, OBJ and shadow math, the nmo CLI wrapper and native bridge, `libnmo` (the one place that finds libnmo), project packing | — |
| `game` | the original game's facts | core |
| `kit` | procedural geometry | core |
| `runtime` | the play harness, control sessions, run input | core, game |
| `extract` | reading levels: extraction, the objects of a level (`scene`), level checks, checked release packing (`release`) | core, game |
| `view` | rendering, overlays, sheets, GLB export | core, game, extract |
| `route` | the route compiler and the exported-scenery check its build runs | core, game, kit, extract |
| `rooms` | room boards | core, game, kit, extract, route |
| `plan` | the graph planner | core, game, kit, route |
| `autoplay` | the solver, on scenes from `extract` | core, game, kit, runtime, extract |
| `verify` | verification gates, fuzzing, the pool-backed solver checks | core, game, runtime, extract, route, autoplay |

`cli.py`, `scripts/` and `editor/` sit on top and may use any of them.
`tests/test_architecture_boundaries.py` enforces three rules:

- The table above is exact: an import outside it fails, and so does an
  allowance that no module uses.
- There are no module cycles.
- There are no forwarding modules and no aliases of imported names. Each name
  has one home, and callers import it from there.

Two more boundaries sit outside the package:

- The toolchain reaches libnmo only through `ballance/core/libnmo.py`. That
  covers the nmo CLI, the shared library and the Virtools tables, and the
  toolchain never looks for libnmo by a path relative to this repository.
- Nothing in `ballance/` depends on `editor/`.

## Requirements

- Python 3.10 or newer with NumPy and Pillow (`pip install -e .`; `.[learn]`
  adds PyTorch for the autoplay learner).
- A libnmo build. The `nmo` CLI is required. A shared build
  (`-DNMO_BUILD_SHARED=ON`) adds the in-process bridge and is much faster.
  Native play needs a build with IVP physics, and the search pool needs
  `-DNMO_ENABLE_CHECKPOINTS=ON`.
- The Ballance game files, for anything that plays levels or extracts from
  them.

Point the tools at libnmo with `NMO` (the CLI). They find the library and the
Virtools tables beside it; `NMO_LIBRARY`, `NMO_DATA_DIR` and `LIBNMO_ROOT`
override that. `python3 -m ballance doctor` reports what it found.

```sh
export NMO=/path/to/libnmo-build/cli/nmo BALLANCE=/path/to/Ballance
python3 -m ballance doctor
python3 -m ballance --help
```

See [docs/ballance-level-builder.md](docs/ballance-level-builder.md) for
building a level, and [editor/README.md](editor/README.md) for the editor.

## Tests

```sh
python3 -m unittest discover -s tests
python3 -m unittest discover -s editor/tests
npm --prefix editor test
```

Tests that need the CLI or the game skip without `NMO_TEST_CLI` and
`BALLANCE_GAME_DIR`; [CONTRIBUTING.md](CONTRIBUTING.md) lists the full native
setup.

## License

MIT, see [LICENSE](LICENSE).
