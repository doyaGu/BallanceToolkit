# Contributing

The toolchain reaches libnmo only from outside: through the `nmo` CLI, the
shared library built beside it (`-DNMO_BUILD_SHARED=ON`, used in process when
present) and libnmo's Virtools tables. `ballance/core/libnmo.py` finds them:

- the CLI from `--nmo`, `$NMO`, `$NMO_BIN`, `$NMO_TEST_CLI` or `nmo` on PATH;
- the shared library from `$NMO_LIBRARY` or next to the CLI;
- the tables from `$NMO_DATA_DIR`, else beside the CLI the way nmo finds its
  own (`share/libnmo/data` of an install, `data/` of a build tree), else
  `$LIBNMO_ROOT/data` of a libnmo checkout.

Nothing in this repository may find libnmo by its position on disk.

## Commits

Use imperative subjects that start with a capitalized verb (`Add rail gauge
check`), without Conventional Commit prefixes. Stage exact files or hunks.

## Python and browser code

The toolchain (repository root) and the editor (`editor/`) each
have a `ruff.toml` and a pinned `requirements-dev.txt`. Use four-space indentation,
a 100-character line limit and single-quoted strings. Ruff checks unused imports,
undefined names and compressed statements as well as formatting. CLI and test
entry points may adjust `sys.path` before importing the application.

Use descriptive names for state and domain objects. Give branches and exception
handlers their own blocks, and split functions when validation, file generation
and process control obscure one another. Keep short mathematical names where
they make vector and matrix expressions easier to read.

The editor's browser code uses Prettier and ESLint, pinned in `package-lock.json`.
Use braces for control flow, one variable declaration per statement and no comma
expressions. HTML contains the page structure; executable code lives in separate
JavaScript files. Preserve script loading order and request-token handling.

With a Python virtual environment active, run these commands from the repository
root. NumPy and Pillow support rendering and its tests; Node.js 24 runs the
frontend tooling:

```sh
python3 -m pip install numpy Pillow -r requirements-dev.txt
make check-style
make test

python3 -m pip install -r editor/requirements-dev.txt
npm --prefix editor ci
make -C editor check-style
make -C editor test
```

Each directory also provides `make format`; it changes files, while `check-style`
only checks them. Review the diff after formatting. Native tests need `BALLANCE`,
`BALLANCE_ELEMENTS`, `NMO_TEST_CLI` and, for the optional physics cases,
`NMO_TEST_PHYSICS=1`. Use absolute paths with `make -C`. Missing native assets cause
those tests to skip; a passing run with skips does not establish native coverage.

The two test suites are separate. The editor may depend on the toolchain, but
no toolchain module, test, launcher or build fingerprint may depend on the editor.
Application-only changes must leave toolchain evidence current. See the
[editor guide](editor/README.md) for workspace and playback behavior.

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

The normal toolchain and editor test commands above run their tracked suites.
A prepared workspace may also have `.local/ballance/inventory.json` and a local
test runner. When that runner is present, run the preserved map tests separately:

```sh
python3 .local/ballance/run_tests.py
python3 .local/ballance/run_tests.py --editor
```

These local files are not supplied by a fresh clone. Native cases use the same
asset environment variables as the tracked tests. Keep complete map inputs out
of tracked tests; retain reusable assertions with small independent fixtures.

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

## Ballance toolchain regression coverage

The tracked suite exercises shared behavior with small generated routes and
traces. It runs without the ignored map inputs or `.local/ballance/` archives.

| Tests | Coverage |
| --- | --- |
| `test_tolerance_contracts.py` | Perturbation grids, scenario references, release-state identity, death outcomes, zero-control replay consistency and report evidence |
| `test_shortcut_contracts.py` | Local coordinates, ambiguous anchors, route splices, checkpoint retention, landing identity, required conditions and time savings |
| `test_floor_transitions.py` | Thickness stations, custom profiles, closed side walls, brick bands, UV seams, inclined platforms and reversed or mirrored ports |

Run the tolerance and shortcut tests without native assets:

```sh
python3 -m unittest discover -s tests -p '*_contracts.py' -v
```

Their runner tests use `verification_fixtures.py` to build real metadata and
substitute external native dependencies and execution. Compilation, trace
parsing, verdicts and evidence hashes use the production code. These synthetic
logs test the checks; they do not establish that a ball can traverse a level.

`test_floor_transitions.py` also has an opt-in native case that plays two small
generated routes, including a rail approach to an inclined platform. Run it
with absolute paths to the game, extracted meshes and CLI:

```sh
BALLANCE=/path/to/Ballance BALLANCE_ELEMENTS=/path/to/extracted-elements \
NMO_TEST_CLI=/path/to/nmo NMO_TEST_PHYSICS=1 \
python3 -m unittest discover -s tests -p test_floor_transitions.py -v
```

Without that environment, the geometry tests run and the native case skips.
For full coverage, use the same environment with `make test`.
Record skips when reporting results, and validate authored maps separately in
their local workspace. See the [free-form geometry guide](docs/ballance-freeform.md#build-and-validate)
for the related geometry and traversal tests.
