# BallanceToolkit

Tools to build, check, play and solve custom **Ballance** levels, on top of
[libnmo](https://github.com/doyaGu/libnmo). The custom maps in
[BallanceMaps](https://github.com/doyaGu/BallanceMaps) are made with it.

BallanceToolkit compiles to a single portable C++20 binary (`ballance`) with
embedded specs, catalogs and web assets. It uses libnmo for level files and
physics simulation.

## What it does

### Author and build levels

- **Route compiler** (`build`): compiles a `route.json` of pieces
  (roads, rails, log bridges, floating platforms, the original mechanisms,
  free-form rail and floor paths, holed platforms) into a level project. It
  also lays the death zones, splits shadow meshes and places the start and
  checkpoints.
- **Room boards** ([rooms library](libs/rooms/)): rooms and links on a multi-level 3D grid,
  compiled to a route.
- **Planner** (`plan`): turns a `level_graph.json` of nodes into an
  obstacle-avoiding route.
- **Procedural kit** ([kit library](libs/kit/)): floors, rails, railings, polygon
  platforms and architecture in the style of the original levels.
- **Packing** (`pack`): writes a project to an `.nmo` atomically after the level checks pass.
- **Scaffold and pipelines** (`new`, `pipeline`): starter projects and one
  JSON pipeline that runs plan → build → pack → verify → preview → solve.

### Read the original game

- **Extraction** (`extract elements`, `extract materials`, `extract resources`, `extract motions`):
  exports meshes, materials, resources and mechanism motion from the original levels.
- **Game data** in [assets/specs/](assets/specs/) and [data/](data/) includes game rules,
  piece definitions, catalogs and measured physics (embedded into the `ballance` binary).

### Check and verify

- **Static checks** (`check`, `check audit`, `check progression`, `check camera`, `check evidence`):
  Virtools and Ballance integrity rules, floor/solid audits, progression reachability,
  4-way camera occlusion and build evidence verification.
- **Structural compare** (`compare`): compares two `.nmo` files object by
  object.
- **Physics verification** (`verify`, `verify shadow`, `verify fuzz`, `verify scenarios`,
  `verify shortcuts`, `verify tolerance`, `verify motion`, `verify pool`, `verify client`):
  plays the level in libnmo with IVP physics against declarative gates, differential shadow
  checks, deterministic anti-cheese fuzzing, replayable scenarios, shortcut contracts,
  perturbation grids, native mechanism probes and worker-width determinism checks.

### Preview, edit and play

- **Previews and exports** (`view`, `view preview`, `view glb`, `view trace`):
  orthographic contact sheets, review panoramas, glTF 2.0 (`.glb`) diagnostic exports
  and offline HTML trace timelines.
- **Level editor** (`editor`, `dev`): `ballance dev --try` watches and previews in 3D;
  `ballance editor ROUTE WORKSPACE` opens the local interactive editing and play workflow.
- **Play** (`play`, `try`): runs a level headless or in a window,
  from any sector, steered by you or by the autopilot.

### Solve levels and track TAS records

`ballance tas seek` accepts an original level number (1–13), an `.nmo` file or a
project folder. The default mode optimizes frames. Use `--ball` to override
the starting ball for unranked searches.

For the original levels, SR minimizes active game time and HR maximizes
the final score including lives and the level bonus. Both modes start at
sector 1 with the original ball. Keep the same work directory to compare
new runs with replayed records.

```sh
ballance tas seek 1 --mode sr --work out/tas
ballance tas seek 1 --mode hr --work out/tas
ballance tas records --work out/tas
ballance tas seek 1 --mode hr --work out/tas --route
```

Use `--route-in FILE` to rescore an existing route. Records are stored under
`WORK/MODE/LEVEL/` as `route.ctl` and `best.json`. Ranked runs require an nmo
build with Energy and gameplay clock observations. HR uses pickup events
to plan detours and bound the score still available in each sector.

- `ballance tas solve` runs the checkpoint-pooled auto-solver with independent replay.
- `ballance tas refine` refines a route into pure arrow-key sequences via beam search.
- `ballance verify pool` checks search determinism across worker counts.

## Layers

The libraries live in [libs/](libs/) and follow a strict acyclic dependency order:

```
core < game < (kit, runtime, extract) < (view, route) < (rooms, plan) < autoplay < verify
```

| Library | Holds | May include |
| --- | --- | --- |
| `core` | types, geometry, embedded assets, OBJ and shadow math, process runner, `libnmo` locator/bridge/CLI wrapper, project packing | — |
| `game` | the original game's facts and rules | core |
| `kit` | procedural geometry | core |
| `runtime` | the play harness, control sessions, run input | core, game |
| `extract` | reading levels: extraction, scene loading, level checks, unpack, checked release packing | core, game |
| `view` | rendering, overlays, sheets, GLB export | core, game, extract |
| `route` | the route compiler, incremental builds, layered falls and scenery check | core, game, kit, extract |
| `rooms` | room boards | core, game, kit, extract, route |
| `plan` | the graph planner | core, game, kit, route |
| `autoplay` | navigation, simulation pool, search, solver, refinement and policy learning | core, game, kit, runtime, extract |
| `verify` | verification gates, fuzzing, specialized probes and pool checks | core, game, runtime, extract, route, autoplay |

The CLI in [apps/ballance/](apps/ballance/) sits on top and may link any layer.
Two CTest audits enforce these boundaries automatically:

- [cmake/RunLayerAudit.cmake](cmake/RunLayerAudit.cmake) (`btk_layer_audit`) enforces
  the 11-layer include table above and ensures only `libs/core/` loads or directly
  references `libnmo`.
- [libs/autoplay/Modules.cmake](libs/autoplay/Modules.cmake) and
  [cmake/RunAutoplayAudit.cmake](cmake/RunAutoplayAudit.cmake) (`btk_autoplay_audit`)
  enforce internal module boundaries within `btk_autoplay`.

## Requirements

- CMake 3.24 or newer and a C++20 compiler.
- A libnmo build. The `nmo` CLI is required. A shared build
  (`-DNMO_BUILD_SHARED=ON`) adds the in-process bridge and is much faster.
  Native play needs a build with IVP physics, and the search pool needs
  `-DNMO_ENABLE_CHECKPOINTS=ON`.
- The Ballance game files, for anything that plays levels or extracts from
  them.

## Quick start

```sh
make install                                      # installs to ~/.local/bin by default
export PATH="$HOME/.local/bin:$PATH"
ballance config set nmo /path/to/libnmo-build/cli/nmo
ballance config set game /path/to/Ballance
ballance doctor --fix                             # checks everything, extracts the game meshes once
ballance completion                               # how to turn on Tab completion (zsh, bash, fish, powershell)

ballance new my-level                             # route.json + pipeline.json
cd my-level
ballance dev --try                                # rebuilds on every save, plays each build through
ballance install build/my-level.nmo               # into the mod loader's maps (or --slot N)
```

`ballance dev` rebuilds the level, packs `build/<name>.nmo`, checks it and
renders previews each time a project file changes, and keeps watching when an
edit breaks the build. It serves a live preview at `http://127.0.0.1:8765/`
(`--open` opens it, `--no-serve` leaves it out): the level in 3D, lit and
textured as the game draws it, with every piece numbered and coloured by
sector. Drag to turn it, right-drag to pan, scroll to zoom. Picking a piece
shows its JSON and opens `route.json` at its line; a failed build shows its
error and the line of the piece it names, and each warning links to the
piece it is about. `route.json` points at a JSON Schema in `.ballance/`,
so editors such as VS Code complete piece kinds and their fields. A route
error names the sector and piece, and a misspelled kind names the one it
probably meant.

`ballance try` has the autopilot play a built level through without a
window and prints the time to each checkpoint and to the balloon and where
the ball fell, stood still or passed a reward by (`--sector N` starts later,
`--json` prints it whole; it exits 1 when the level was not finished).
`ballance dev --try` does it after every build, and the live preview draws
the ball's path and marks those places on the level.

`ballance pieces` lists every piece a route can lay, `ballance pieces lift`
describes one with its fields and an example, and
`ballance pieces --gallery pieces/ --open` builds every example and draws it
on one page, to browse and copy from; each opens in 3D as well.

Settings are looked up in this order: a command's flag (`--nmo`, `--game`,
`--elements`), then the environment (`NMO`, `BALLANCE`,
`BALLANCE_ELEMENTS_DIR`), then `ballance.toml` in the project or a folder
above it, then your settings file (`ballance config path`). `ballance config`
shows each value and where it came from. The library and the Virtools tables
are found beside the CLI; `NMO_LIBRARY`, `NMO_DATA_DIR` and `LIBNMO_ROOT`
override that.

Any level, original or custom, can be looked at and changed without a
project. `LEVEL` is an original's number, a `.nmo` file or a project folder:

```sh
ballance info 3                                   # sectors, what each holds, markers, textures, problems
ballance textures LEVEL --export pngs/            # every texture as a PNG
ballance textures LEVEL --set Floor_Side=me.png -o out.nmo
ballance edit LEVEL -o out.nmo --rename P_Box_01=P_Box_09 --move P_Box_09=10,0,4 --sector P_Box_09=2
ballance compare 3 out.nmo                        # what changed, object by object (--raw: every field)
```

`info` reports what the game itself would not: elements in no sector (the
game never brings them in), marker counts that do not fit the sectors, and
textures that name files the game lacks. `edit` applies its edits in order
to a copy and names any problem the edits introduced.

Run all tools as `ballance` subcommands. `ballance --help` lists them, and
`ballance <command> -h` explains one.

[docs/map-making.md](docs/map-making.md) walks through making a first level.
See [docs/ballance-level-builder.md](docs/ballance-level-builder.md) for
building a level.

## Tests

```sh
make test
make test-asan
```

For simulation and retail-level tests, set `NMO_TEST_CLI` to the `nmo` executable
and `BALLANCE` to the game directory. Set `NMO_TEST_PHYSICS=1` for IVP physics
checks and `NMO_TEST_ENERGY=1` for gameplay clock and reward checks.

See [CONTRIBUTING.md](CONTRIBUTING.md) for the development setup.

## License

MIT, see [LICENSE](LICENSE).
