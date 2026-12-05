# BallanceToolkit

Tools to build, check, play and solve custom **Ballance** levels, on top of
[libnmo](https://github.com/doyaGu/libnmo). The custom maps in
[BallanceMaps](https://github.com/doyaGu/BallanceMaps) are made with it.

The toolchain grew inside libnmo (`apps/ballance`, `apps/ballance-editor`) and
was split out with its history. libnmo keeps only the small checkpoint
harness its engine tests use.

## What is here

| Path | What it holds |
| --- | --- |
| `ballance/` | The `ballance` Python package and `python3 -m ballance`: route compiler, room boards, planner, procedural kit, level checks, verification gates, previews and the autoplay solver |
| `ballance/specs/` | Declarative game rules, physics calibration and piece catalogs |
| `scripts/` | Level scripts: build, pack, check, verify, extract elements, play and seek a level |
| `data/` | Shared catalogs (materials, mechanisms, motions, resources, base BB manifest) |
| `editor/` | The browser level editor, a separate application on top of the toolchain (development paused) |
| `docs/` | Builder guide, level format, free-form geometry, native resources, scenarios |
| `tests/` | The toolchain's unit and native tests |

## Requirements

- Python 3.10 or newer with NumPy and Pillow (`pip install -e .`; `.[learn]`
  adds PyTorch for the autoplay learner).
- A libnmo build. The `nmo` CLI is required; a shared build
  (`-DNMO_BUILD_SHARED=ON`) adds the in-process bridge and is much faster.
  Native play needs a build with IVP physics, and the search pool needs
  `-DNMO_ENABLE_CHECKPOINTS=ON`.
- The Ballance game files, for anything that plays or extracts from levels.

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
