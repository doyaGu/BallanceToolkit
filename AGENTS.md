# Agent Instructions

## Git workflow

- Work in the current checkout; do not use git worktrees unless the user asks for them.
- Stage exact files or hunks only. Do not broad-stage the repository.
- Do not stage or commit documentation files unless the user asks for documentation changes.
- Keep authored maps, recorded solutions and map-only tests out of Git (`.local/`, `out/`,
  ignored `data/` files); see CONTRIBUTING.md.

## Building

- Build out-of-tree only (for example `/Volumes/RamBuild/ballance-toolkit-release` or
  `/tmp/ballance-toolkit-release`); never build inside the repository working tree.
- Use `-DBTK_BUILD_SHARED=ON` for Debug/ASan/UBSan test builds and static Release builds
  for single-binary portable CLI installation.

## Layers

- Keep the 11 libraries layered as README "Layers" describes; the table in
  `cmake/RunLayerAudit.cmake` is the source of truth (`btk_layer_audit`), and
  `libs/autoplay/Modules.cmake` (`btk_autoplay_audit`) governs `btk_autoplay` internal modules.
  Change README and the audit tables together.
- Include headers directly from the library that defines them. Do not add forwarding headers
  or compatibility aliases; update callers instead.

## libnmo

- Reach libnmo only through `libs/core/` (`libnmo_locator.cpp`, `libnmo_bridge.cpp`, `nmo.cpp`).
  Never locate libnmo by a path relative to this repository or load `libnmo` outside `btk_core`.
- Build libnmo out of its own tree, in a fixed build directory per configuration.

## Commit messages

- Use the imperative subject style: start with a capitalized verb (`Add rail gauge check`).
- Do not use Conventional Commit prefixes or scopes (`feat: ...`, `fix: ...`).
- Do not add AI attribution trailers.
