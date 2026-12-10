"""Where the toolkit's settings live: the nmo CLI, the game and the cache.

Each setting is looked up in order, and the first one found wins:

1. the command's own flag (`--nmo`, `--game`, `--elements`);
2. the environment (`NMO`, `BALLANCE`, `BALLANCE_ELEMENTS_DIR`);
3. `ballance.toml` in the working directory or the nearest folder above it;
4. the user's config file (`ballance config path` prints where it is).

`apply()` copies the file settings into the environment variables the rest of
the toolkit already reads, so every command and script sees them the same way.
"""

from __future__ import annotations

import hashlib
import json
import os
import sys
import tomllib
from dataclasses import dataclass
from pathlib import Path

PROJECT_FILE = 'ballance.toml'
APP = 'ballance-toolkit'


@dataclass(frozen=True)
class Setting:
    key: str
    env: str
    help: str
    path: bool = True


SETTINGS: tuple[Setting, ...] = (
    Setting('nmo', 'NMO', 'the nmo CLI of a libnmo build'),
    Setting('game', 'BALLANCE', "the Ballance installation (holds '3D Entities')"),
    Setting(
        'elements',
        'BALLANCE_ELEMENTS_DIR',
        'extracted game meshes (default: extracted once into the cache)',
    ),
)
BY_KEY = {setting.key: setting for setting in SETTINGS}


def _home_dir(variable: str, fallback: str) -> Path:
    raw = os.environ.get(variable)
    return Path(raw) if raw else Path.home() / fallback


def user_config_path() -> Path:
    """The user's config file: `$BALLANCE_CONFIG`, else the platform's config folder."""
    raw = os.environ.get('BALLANCE_CONFIG')
    if raw:
        return Path(raw)
    if sys.platform == 'win32':
        return _home_dir('APPDATA', 'AppData/Roaming') / APP / 'config.toml'
    return _home_dir('XDG_CONFIG_HOME', '.config') / APP / 'config.toml'


def cache_dir() -> Path:
    """Where derived files (extracted game meshes) are kept between runs."""
    raw = os.environ.get('BALLANCE_CACHE_DIR')
    if raw:
        return Path(raw)
    if sys.platform == 'win32':
        return _home_dir('LOCALAPPDATA', 'AppData/Local') / APP / 'cache'
    return _home_dir('XDG_CACHE_HOME', '.cache') / APP


def game_cache_dir(game: Path, what: str) -> Path:
    """A cache folder for one game installation, named by the installation's path."""
    tag = hashlib.sha1(str(game.resolve()).encode('utf-8')).hexdigest()[:12]
    return cache_dir() / what / tag


def project_config_path(start: Path | None = None) -> Path | None:
    """The nearest `ballance.toml` at or above start (default: the working directory)."""
    here = (start or Path.cwd()).resolve()
    for folder in (here, *here.parents):
        candidate = folder / PROJECT_FILE
        if candidate.is_file():
            return candidate
    return None


def read(path: Path) -> dict[str, str]:
    """The known settings in one config file, with relative paths made absolute."""
    try:
        raw = tomllib.loads(path.read_text(encoding='utf-8'))
    except tomllib.TOMLDecodeError as exc:
        raise ValueError(f'{path}: {exc}') from exc
    unknown = sorted(set(raw) - set(BY_KEY))
    if unknown:
        raise ValueError(f'{path}: unknown settings {unknown}; known: {sorted(BY_KEY)}')
    values: dict[str, str] = {}
    for key, value in raw.items():
        if not isinstance(value, str) or not value:
            raise ValueError(f'{path}: {key} must be a non-empty string')
        if BY_KEY[key].path:
            value = str((path.parent / Path(value).expanduser()).resolve())
        values[key] = value
    return values


def write(path: Path, values: dict[str, str]) -> None:
    """Write settings as `key = "value"` lines, keeping only known keys."""
    path.parent.mkdir(parents=True, exist_ok=True)
    lines = ['# Ballance toolkit settings; `ballance config` reads and changes them.']
    for setting in SETTINGS:
        if values.get(setting.key):
            lines.append(f'{setting.key} = {json.dumps(values[setting.key])}  # {setting.help}')
    path.write_text('\n'.join(lines) + '\n', encoding='utf-8')


def layers(start: Path | None = None) -> list[tuple[str, Path, dict[str, str]]]:
    """The config files that apply, weakest first: (name, path, settings)."""
    found: list[tuple[str, Path, dict[str, str]]] = []
    user = user_config_path()
    if user.is_file():
        found.append(('user', user, read(user)))
    project = project_config_path(start)
    if project is not None and project.resolve() != user.resolve():
        found.append(('project', project, read(project)))
    return found


def resolved(start: Path | None = None) -> dict[str, tuple[str, str]]:
    """Each setting's value and where it came from ('env', 'project' or 'user')."""
    out: dict[str, tuple[str, str]] = {}
    for name, _path, values in layers(start):
        for key, value in values.items():
            out[key] = (value, name)
    for setting in SETTINGS:
        value = os.environ.get(setting.env)
        if value and _applied.get(setting.env) != value:
            out[setting.key] = (value, 'env')
    return out


_applied: dict[str, str] = {}  # variables apply() set from a file, so they still read as the file's


def apply(start: Path | None = None) -> dict[str, tuple[str, str]]:
    """Put file settings into the environment, leaving variables already set alone."""
    values = resolved(start)
    for key, (value, source) in values.items():
        if source != 'env':
            os.environ[BY_KEY[key].env] = value
            _applied[BY_KEY[key].env] = value
    return values


def add_game_argument(
    parser, help: str = "The Ballance installation (holds '3D Entities')"
) -> None:
    """`--game`, defaulting to the saved or environment setting and required only without one."""
    default = os.environ.get('BALLANCE') or os.environ.get('BALLANCE_GAME_DIR')
    parser.add_argument(
        '--game',
        type=Path,
        default=Path(default) if default else None,
        required=default is None,
        help=f'{help} (default: your settings{f", now {default}" if default else ""})',
    )
