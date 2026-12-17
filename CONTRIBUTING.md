# Contributing

The toolchain reaches libnmo only from outside: through the `nmo` CLI, the
shared library built beside it (`-DNMO_BUILD_SHARED=ON`, used in process when
present) and libnmo's Virtools tables. `libs/core/` (`libnmo_locator.cpp`,
`libnmo_bridge.cpp`, `nmo.cpp`) finds them:

- the CLI from `--nmo`, `$NMO`, `$NMO_BIN`, `$NMO_TEST_CLI` or `nmo` on PATH;
- the shared library from `$NMO_LIBRARY` or next to the CLI;
- the tables from `$NMO_DATA_DIR`, else beside the CLI the way nmo finds its
  own (`share/libnmo/data` of an install, `data/` of a build tree), else
  `$LIBNMO_ROOT/data` of a libnmo checkout.

Nothing in this repository may find libnmo by its position on disk, and no
library outside `libs/core/` may load or directly reference `libnmo` symbols.

## Commits

Use imperative subjects that start with a capitalized verb (`Add rail gauge
check`), without Conventional Commit prefixes. Stage exact files or hunks.

## C++20 code and builds

Build out-of-tree using CMake 3.24+ and a C++20 compiler. Keep both Release and
Debug+ASan/UBSan builds warning-free under `-Wall -Wextra -Wpedantic`:

```sh
make build
make test
make test-asan
```

By default `Makefile` builds into `/Volumes/RamBuild/ballance-toolkit-*` when
available, otherwise `/tmp/ballance-toolkit-*`. Use `-DBTK_BUILD_SHARED=ON` for
Debug/ASan test builds so test binaries share library objects, and static
Release builds for single-binary portable CLI installation (`make install`).

Architectural boundaries are checked on every CTest run:

- `btk_layer_audit` (`cmake/RunLayerAudit.cmake`) enforces the 11-layer include
  DAG and the `libs/core/` libnmo boundary.
- `btk_autoplay_audit` (`cmake/RunAutoplayAudit.cmake` +
  `libs/autoplay/Modules.cmake`) enforces internal module ownership and acyclic
  dependencies inside `btk_autoplay`.

For full simulation and retail-level test coverage, pass the external game and
`nmo` paths:

```sh
NMO_TEST_CLI=/path/to/nmo BALLANCE=/path/to/Ballance NMO_TEST_PHYSICS=1 make test
```

Missing native assets cause simulation-dependent assertions to skip; verify
with `NMO_TEST_CLI`, `BALLANCE` and `NMO_TEST_PHYSICS=1` before submitting
changes that touch physics, extraction or runtime behavior.

## Authored maps and shared tooling

Commit reusable generators, validators, native resource descriptions and tests
with small, self-contained fixtures. Keep complete authored routes, recorded
solutions, map-specific scenarios, previews and production notes local. A test
that needs a particular authored map belongs with that map's local tests.

Use `.local/ballance/` for map inputs, local tests and archives, and `out/` for
generated levels and reports. Both are ignored. `data/` tracks only
the five shared catalogs listed in the [builder guide](docs/ballance-level-builder.md#the-data).
Existing ignored map inputs may remain there for local path compatibility.
Adding a shared catalog requires an explicit exception in `.gitignore`.

Ignore rules do not protect content pasted into an already tracked file. Review
the staged diff for map data, solutions and map-dependent documentation before
committing. Stage exact files or hunks:

```sh
git diff --cached --name-only
git diff --cached --check
git diff --cached
```

A prepared workspace may install `.git/hooks/pre-commit` to run
`.local/ballance/check_staged.py`. That local guard checks staged paths, known
map references and JSON route payloads, including forced additions and renamed
route files. It allows the shared catalogs and generic code fixtures. The hook
and its checker are workspace-local and are not installed by cloning; check
their presence before relying on them.
