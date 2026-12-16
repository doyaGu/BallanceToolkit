# BallanceToolkit

Tools to build, check, play and solve custom **Ballance** levels, on top of
[libnmo](https://github.com/doyaGu/libnmo). The custom maps in
[BallanceMaps](https://github.com/doyaGu/BallanceMaps) are made with it.

The default `ballance` command is the C++20 application in [cpp/](cpp/).
It uses libnmo for level files and simulation. Python is optional for
legacy extensions and the older standalone tools.

## What it does

### Author and build levels

- **Route compiler** (`build`): compiles a `route.json` of pieces
  (roads, rails, log bridges, floating platforms, the original mechanisms,
  free-form rail and floor paths, holed platforms) into a level project. It
  also lays the death zones, splits shadow meshes and places the start and
  checkpoints.
- **Room boards** ([rooms library](cpp/libs/rooms/)): rooms and links on a multi-level 3D grid,
  compiled to a route.
- **Planner** (`plan`): turns a `level_graph.json` of nodes into an
  obstacle-avoiding route.
- **Procedural kit** ([kit library](cpp/libs/kit/)): floors, rails, railings, polygon
  platforms and architecture in the style of the original levels.
- **Packing** (`pack`) writes a project to an `.nmo` atomically after the level checks pass.
- **Scaffold and pipelines** (`init`, `pipeline`): a starter project, and one
  JSON file that runs plan → build → pack → verify → preview → solve.

### Read the original game

- **Extraction** (`elements`, `materials`, `resources`, `motion-catalog`)
  exports meshes, materials, resources and mechanism motion from the original levels.
- **Game data** in [ballance/specs/](ballance/specs/) includes game rules,
  piece definitions and measured physics.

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

- **Previews** (`preview`, `view`): renders views from any
  side, with camera-occlusion overlays and ball traces.
- **Scene export** (`export-scene`): GLB with toggleable diagnostic layers.
- **Play** (`play`): runs a level headless or in a window,
  from any sector, steered by you or by the autopilot.

### Solve levels and track TAS records

`ballance seek` accepts an original level number (1–13), an `.nmo` file or a
project folder. The default mode optimizes frames. Use `--ball` to override
the starting ball for unranked searches.

For the original levels, SR minimizes active game time and HR maximizes
the final score including lives and the level bonus. Both modes start at
sector 1 with the original ball. Keep the same work directory to compare
new runs with replayed records.

```sh
ballance seek 1 --mode sr --work out/tas
ballance seek 1 --mode hr --work out/tas
ballance records --work out/tas
ballance seek 1 --mode hr --work out/tas --route
```

Use `--route-in FILE` to rescore an existing route. Records are stored under
`WORK/MODE/LEVEL/` as `route.ctl` and `best.json`. Ranked runs require an nmo
build with Energy and gameplay clock observations. HR uses pickup events
to plan detours and bound the score still available in each sector.

- `autopilot` writes steering points for `nmo behavior run --steer`.
- `explore` searches terrain patches and gaps. `learn` trains a driving policy.
- `verify-pool-search` checks search determinism across worker counts.

### Level editor

`ballance editor ROUTE WORKSPACE` opens the local editing and play workflow.
See [editor/README.md](editor/README.md) for the browser editor.

## Layers

The native libraries are in [cpp/libs/](cpp/libs/). The autoplay module
lists its sources and dependencies in [Modules.cmake](cpp/libs/autoplay/Modules.cmake).
The native include audit runs with the C++ tests.

### Legacy Python package

The following import rules apply to `ballance/` and its Python callers.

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

- The Python package reaches libnmo only through `ballance/core/libnmo.py`. That
  covers the nmo CLI, the shared library and the Virtools tables, and the
  toolchain never looks for libnmo by a path relative to this repository.
- Nothing in `ballance/` depends on `editor/`.

## Requirements

- CMake 3.24 or newer and a C++20 compiler. The Makefile builds the native CLI.
- For old `--extension` plugins, set `BTK_EXTENSION_PYTHON` to a Python 3.11+
  interpreter with the legacy package installed in a separate environment.
  The Python entry point is `ballance-legacy`.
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
ballance completion                               # how to turn on Tab completion (zsh, bash)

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
window, about ten seconds for a seven-sector level, and prints the time to
each checkpoint and to the balloon and where the ball fell, stood still or
passed a reward by, each with the piece it was nearest (`--sector N` starts
later, `--json` prints it whole; it exits 1 when the level was not
finished). `ballance dev --try` does it after every build, and the live
preview draws the ball's path and marks those places on the level.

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

Run the native tools as `ballance` subcommands. `ballance --help` lists them, and
`ballance <command> -h` explains one. Besides building, checking and solving,
the toolkit includes `play`, `seek`, `analyze`, `view`, `elements` and
`resources`. Legacy scripts under `scripts/` use the Python environment.

[docs/map-making.md](docs/map-making.md) walks through making a first level.
See [docs/ballance-level-builder.md](docs/ballance-level-builder.md) for
building a level.

## Tests

```sh
make test-native
```

For native simulation tests, set `NMO_TEST_CLI` to the nmo executable and
`BALLANCE` to the game directory. Set `NMO_TEST_PHYSICS=1` for IVP tests
and `NMO_TEST_ENERGY=1` for the gameplay clock and reward checks.

The legacy Python and editor suites have separate dependencies.

```sh
python3 -m unittest discover -s tests
python3 -m unittest discover -s editor/tests
npm --prefix editor test
```

See [CONTRIBUTING.md](CONTRIBUTING.md) for the development setup.

## License

MIT, see [LICENSE](LICENSE).
