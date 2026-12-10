"""What a map maker reaches for besides building: settings, installing a level,
watching a project for changes, and the tool scripts run as `ballance <command>`.

`ballance.cli` registers these as subcommands; nothing here imports the CLI.
"""

from __future__ import annotations

import os
import shutil
import sys
import types
from dataclasses import dataclass
from pathlib import Path

from .core import config


@dataclass(frozen=True)
class ScriptCommand:
    script: str
    help: str


# `ballance <name> ...` runs scripts/<script> with the rest of the command line.
SCRIPT_COMMANDS: dict[str, ScriptCommand] = {
    'play': ScriptCommand(
        'ballance_play_level.py', 'Watch a level played in a window, or play it yourself'
    ),
    'seek': ScriptCommand(
        'ballance_seek_level.py', 'Play a level through by seeking its way in the game itself'
    ),
    'autopilot': ScriptCommand(
        'ballance_autoplay.py', 'Plan autopilot points that play a level through'
    ),
    'explore': ScriptCommand(
        'ballance_explore_level.py', 'Play a level through with no plan, by trying it'
    ),
    'learn': ScriptCommand(
        'ballance_learn_level.py',
        'Learn to play a level along a route already found (needs .[learn])',
    ),
    'analyze': ScriptCommand(
        'ballance_analyze_level.py', 'Report regions, ball changes and mechanisms without playing'
    ),
    'view': ScriptCommand(
        'ballance_map_view.py', 'Draw a level from any side, with a route and a ball path on it'
    ),
    'elements': ScriptCommand(
        'ballance_level_elements.py', "Export the game's element meshes as OBJ files"
    ),
    'materials': ScriptCommand(
        'ballance_level_materials.py', "Extract the original levels' materials"
    ),
    'resources': ScriptCommand(
        'ballance_resource_catalog.py', 'List the native resources, or describe one'
    ),
    'motion-catalog': ScriptCommand(
        'ballance_motion_catalog.py', 'Refresh measured mechanism motion bounds from the game'
    ),
    'verify-scenarios': ScriptCommand(
        'ballance_verify_scenarios.py', 'Replay an authored gameplay scenario suite'
    ),
    'verify-shortcuts': ScriptCommand(
        'ballance_verify_shortcuts.py', 'Verify same-sector speedrun cuts and completion times'
    ),
    'verify-tolerance': ScriptCommand(
        'ballance_verify_tolerance.py', 'Measure fixed-input tolerance on a perturbation grid'
    ),
    'verify-native-motion': ScriptCommand(
        'ballance_verify_native_motion.py', 'Probe native mechanisms in copies of the originals'
    ),
    'verify-pool-search': ScriptCommand(
        'ballance_verify_pool_search.py',
        'Check a sector search keeps its candidates at several pool widths',
    ),
    'check-evidence': ScriptCommand(
        'ballance_check_evidence.py', 'Check a report, trace or preview still matches its inputs'
    ),
}


def scripts_dir() -> Path:
    return Path(__file__).resolve().parents[1] / 'scripts'


def run_script(name: str, argv: list[str]) -> int:
    """Run one tool script as `ballance <name>`, returning its exit code."""
    command = SCRIPT_COMMANDS[name]
    path = scripts_dir() / command.script
    if not path.is_file():
        raise FileNotFoundError(
            f'`ballance {name}` runs scripts/{command.script} of a source checkout, which this '
            'install lacks; install the toolkit with `pip install -e <checkout>`'
        )
    # Run it as `python3 script.py` would: its own __main__ module, and argv[0]
    # (not the script's path, as runpy.run_path sets) naming the command.
    module = types.ModuleType('__main__')
    module.__file__ = str(path)
    module.__spec__ = None
    saved_argv, saved_main = sys.argv, sys.modules.get('__main__')
    sys.argv = [f'ballance {name}', *argv]
    sys.modules['__main__'] = module
    try:
        exec(compile(path.read_text(encoding='utf-8'), str(path), 'exec'), module.__dict__)
    except SystemExit as stop:
        code = stop.code
        if code is None:
            return 0
        if isinstance(code, int):
            return code
        print(code, file=sys.stderr)
        return 1
    finally:
        sys.argv = saved_argv
        if saved_main is not None:
            sys.modules['__main__'] = saved_main
    return 0


# --- settings -------------------------------------------------------------


def config_lines(start: Path | None = None) -> list[str]:
    """Each setting, where its value came from, and the files read."""
    values = config.resolved(start)
    width = max(len(setting.key) for setting in config.SETTINGS)
    lines = []
    for setting in config.SETTINGS:
        value, source = values.get(setting.key, (None, None))
        if setting.key == 'elements' and value is None and 'game' in values:
            cached = config.game_cache_dir(Path(values['game'][0]), 'elements')
            if cached.is_dir():
                value, source = str(cached), 'extracted from the game'
        shown = f'{value}  ({source})' if value else f'unset  ({setting.help})'
        lines.append(f'{setting.key:{width}s} = {shown}')
    project = config.project_config_path(start)
    lines.append(f'user file:    {config.user_config_path()}')
    lines.append(f'project file: {project or f"none (a {config.PROJECT_FILE} here or above)"}')
    lines.append(f'cache:        {config.cache_dir()}')
    return lines


def config_file(project: bool) -> Path:
    return Path.cwd() / config.PROJECT_FILE if project else config.user_config_path()


def set_setting(key: str, value: str | None, *, project: bool) -> Path:
    """Set (or with value None, remove) one setting in the user or project file."""
    if key not in config.BY_KEY:
        raise ValueError(f'unknown setting {key!r}; known: {", ".join(config.BY_KEY)}')
    path = config_file(project)
    values = config.read(path) if path.is_file() else {}
    if value is None:
        values.pop(key, None)
    else:
        if config.BY_KEY[key].path:
            value = str(Path(value).expanduser().resolve())
        values[key] = value
    config.write(path, values)
    return path


# --- installing a level into the game ------------------------------------


def level_slot(game: Path, slot: int) -> Path:
    if not 1 <= slot <= 13:
        raise ValueError(f'level slot must be 1..13, not {slot}')
    return game / '3D Entities' / 'Level' / f'Level_{slot:02d}.NMO'


def maps_dir(game: Path) -> Path:
    """The Ballance Mod Loader's custom maps folder."""
    return game / 'ModLoader' / 'Maps'


def install_level(level: Path, game: Path, *, slot: int | None, name: str | None) -> dict:
    """Copy a packed level into the game: as a custom map, or over one original slot.

    Replacing a slot first keeps the original beside it as `.orig`, once, so
    `restore_level` can put it back.
    """
    if not level.is_file():
        raise FileNotFoundError(
            f'{level} is not a packed level; `ballance pipeline` or `ballance dev` writes one'
        )
    if not (game / '3D Entities').is_dir():
        raise FileNotFoundError(f"{game} is not a Ballance installation (no '3D Entities')")
    if slot is not None:
        target = level_slot(game, slot)
        backup = target.with_name(target.name + '.orig')
        if target.is_file() and not backup.exists():
            shutil.copy2(target, backup)
        shutil.copyfile(level, target)
        return {'installed': str(target), 'mode': 'slot', 'slot': slot, 'original': str(backup)}
    if not (game / 'ModLoader').is_dir():
        raise FileNotFoundError(
            f'{game} has no Ballance Mod Loader (ModLoader folder);'
            ' pass --slot N to replace an original level instead'
        )
    target = maps_dir(game) / f'{name or level.stem}.nmo'
    target.parent.mkdir(parents=True, exist_ok=True)
    shutil.copyfile(level, target)
    return {'installed': str(target), 'mode': 'maps'}


def restore_level(game: Path, slot: int) -> dict:
    target = level_slot(game, slot)
    backup = target.with_name(target.name + '.orig')
    if not backup.is_file():
        return {'restored': None, 'slot': slot, 'note': f'{target.name} was never replaced'}
    os.replace(backup, target)
    return {'restored': str(target), 'slot': slot}


# --- watching a project ---------------------------------------------------

WATCHED_SUFFIXES = frozenset(
    {
        '.json',
        '.obj',
        '.mtl',
        '.gltf',
        '.glb',
        '.bin',
        '.png',
        '.bmp',
        '.tga',
        '.jpg',
        '.jpeg',
        '.toml',
    }
)


def snapshot(folder: Path, skip: tuple[Path, ...]) -> dict[str, tuple[int, int]]:
    """Size and modification time of every source file of a project."""
    skipped = tuple(path.resolve() for path in skip)
    seen: dict[str, tuple[int, int]] = {}
    for root, dirs, files in os.walk(folder):
        here = Path(root).resolve()
        dirs[:] = [
            d
            for d in dirs
            if not d.startswith('.') and d != '__pycache__' and (here / d).resolve() not in skipped
        ]
        for name in files:
            path = here / name
            if path.suffix.lower() in WATCHED_SUFFIXES:
                try:
                    stat = path.stat()
                except FileNotFoundError:
                    continue
                seen[str(path)] = (stat.st_size, stat.st_mtime_ns)
    return seen


def changed(before: dict[str, tuple[int, int]], after: dict[str, tuple[int, int]]) -> list[str]:
    return sorted(
        path for path in before.keys() | after.keys() if before.get(path) != after.get(path)
    )
