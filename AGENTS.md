# Agent Instructions

## Git workflow

- Work in the current checkout; do not use git worktrees unless the user asks for them.
- Stage exact files or hunks only. Do not broad-stage the repository.
- Do not stage or commit documentation files unless the user asks for documentation changes.
- Keep authored maps, recorded solutions and map-only tests out of Git (`.local/`, `out/`,
  ignored `data/` files); see CONTRIBUTING.md.

## libnmo

- Reach libnmo only through `ballance/core/libnmo.py` (CLI, shared library, Virtools tables).
  Never locate libnmo by a path relative to this repository.
- Build libnmo out of its own tree, in a fixed build directory per configuration.

## Commit messages

- Use the imperative subject style: start with a capitalized verb (`Add rail gauge check`).
- Do not use Conventional Commit prefixes or scopes (`feat: ...`, `fix: ...`).
- Do not add AI attribution trailers.
