"""What a map maker reaches for besides building: settings, installing a level,
watching a project for changes, and the tool scripts run as `ballance <command>`.

`ballance.cli` registers these as subcommands; nothing here imports the CLI.
"""

from __future__ import annotations

import contextlib
import difflib
import os
import re
import shutil
import signal
import subprocess
import sys
import tempfile
import types
from dataclasses import dataclass
from pathlib import Path

from .core import config
from .core.nmo import Nmo
from .extract.summary import textures as level_textures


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


def is_game(folder: Path) -> bool:
    """Whether folder holds a Ballance installation."""
    return (folder / '3D Entities' / 'Gameplay.nmo').is_file()


def game_candidates() -> list[Path]:
    """Where Ballance is usually installed on this platform, most likely first:
    Program Files and drive roots on Windows, a Wine prefix elsewhere, and a
    Ballance folder in the home folder everywhere."""
    home = Path.home()
    found: list[Path] = []
    if sys.platform == 'win32':
        for variable in ('ProgramFiles(x86)', 'ProgramFiles', 'ProgramW6432'):
            if os.environ.get(variable):
                found.append(Path(os.environ[variable]) / 'Ballance')
        drive = Path(os.environ.get('SystemDrive', 'C:') + '\\')
        found += [drive / 'Ballance', drive / 'Games' / 'Ballance']
    else:
        prefix = Path(os.environ.get('WINEPREFIX') or home / '.wine') / 'drive_c'
        found += [
            prefix / 'Program Files (x86)' / 'Ballance',
            prefix / 'Program Files' / 'Ballance',
            prefix / 'Ballance',
        ]
    found += [home / 'Ballance', home / 'Games' / 'Ballance']
    return found


def find_game() -> Path | None:
    """The first usual install folder that holds the game, if any."""
    return next((folder for folder in game_candidates() if is_game(folder)), None)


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


# --- textures ------------------------------------------------------------


def export_textures(level: Path, nmo: Nmo, out: Path, game: Path | None) -> list[dict]:
    """Every texture of a level as a PNG in out: images inside the file and, from
    the game's Textures folder, the ones it names."""
    from PIL import Image

    out.mkdir(parents=True, exist_ok=True)
    written = []
    found = level_textures(level, nmo, game)
    for texture in found:
        target = out / f'{texture["name"]}.png'
        target.unlink(missing_ok=True)
        source = None
        if texture['embedded']:
            with tempfile.TemporaryDirectory(dir=out) as tmp:
                nmo.run(
                    'texture',
                    'extract',
                    '--out-dir',
                    tmp,
                    '--id',
                    str(texture['id']),
                    '--format',
                    'png',
                    str(level),
                )
                images = list(Path(tmp).glob('*.png'))
                if images:
                    os.replace(images[0], target)
        elif texture['file'] and game is not None:
            source = game / 'Textures' / Path(texture['file'].replace('\\', '/')).name
            if not source.is_file():
                matches = [
                    p
                    for p in (game / 'Textures').iterdir()
                    if p.name.lower() == source.name.lower()
                ]
                source = matches[0] if matches else None
            if source is not None:
                with Image.open(source) as image:
                    image.save(target)
        written.append(
            {
                'name': texture['name'],
                'png': str(target) if target.is_file() else None,
                'from': 'file' if texture['embedded'] else (str(source) if source else None),
            }
        )
    return written


def replace_textures(level: Path, nmo: Nmo, images: dict[str, Path], out: Path) -> Path:
    """A copy of the level with those textures' images replaced (and stored in the file)."""
    names = {t['name'] for t in nmo.data('texture', 'list', str(level))['textures']}
    unknown = sorted(set(images) - names)
    if unknown:
        raise ValueError(f'no texture named {", ".join(unknown)} in {level.name}')
    for name, image in images.items():
        if not image.is_file():
            raise FileNotFoundError(f'{image} does not exist')
    out.parent.mkdir(parents=True, exist_ok=True)
    staging = out.with_name(f'.{out.name}.partial')
    shutil.copyfile(level, staging)
    try:
        for name, image in images.items():
            step = staging.with_name(staging.name + '.next')
            nmo.run(
                'texture',
                'replace',
                '--name',
                name,
                '--file',
                str(image),
                str(staging),
                '-o',
                str(step),
            )
            os.replace(step, staging)
        nmo.run('validate', 'all', str(staging))
        os.replace(staging, out)
    finally:
        for leftover in (staging, staging.with_name(staging.name + '.next')):
            leftover.unlink(missing_ok=True)
    nmo.invalidate(out)
    return out


# --- quick edits ----------------------------------------------------------

EDIT_OPS = ('rename', 'move', 'delete', 'sector')


def _object_id(objects: list[dict], ref: str) -> int:
    """An object named ref (or '#<id>'), refusing a name several objects share."""
    if ref.startswith('#') and ref[1:].isdigit():
        wanted = int(ref[1:])
        if not any(obj['id'] == wanted for obj in objects):
            raise ValueError(f'no object #{wanted}')
        return wanted
    matches = [obj for obj in objects if obj['name'] == ref]
    if not matches:
        close = difflib.get_close_matches(ref, [obj['name'] for obj in objects], n=3)
        hint = f'; did you mean {", ".join(close)}?' if close else ''
        raise ValueError(f'no object named {ref!r}{hint}')
    if len(matches) > 1:
        ids = ', '.join(f'#{obj["id"]} ({obj["class_name"]})' for obj in matches)
        raise ValueError(f'{len(matches)} objects are named {ref!r}: {ids}; name one as #<id>')
    return matches[0]['id']


def _pair(op: str, value: str) -> tuple[str, str]:
    name, sep, rest = value.partition('=')
    if not sep or not name or not rest:
        raise ValueError(f'--{op} takes NAME=VALUE, not {value!r}')
    return name, rest


def edit_level(level: Path, nmo: Nmo, ops: list[tuple[str, str]], out: Path) -> list[str]:
    """Apply the edits in order to a copy of the level, check it, and write it to out.

    rename OLD=NEW, move NAME=X,Y,Z, delete NAME, sector NAME=N (move an
    element into sector N's group, out of any other sector's).
    """
    if not ops:
        raise ValueError('no edits given')
    out.parent.mkdir(parents=True, exist_ok=True)
    staging = out.with_name(f'.{out.name}.partial')
    step = staging.with_name(staging.name + '.next')
    shutil.copyfile(level, staging)
    done: list[str] = []
    try:
        for op, value in ops:
            objects = nmo.data('object', 'list', str(staging))['objects']
            if op == 'rename':
                old, new = _pair(op, value)
                nmo.run(
                    'object',
                    'rename',
                    str(_object_id(objects, old)),
                    new,
                    str(staging),
                    '-o',
                    str(step),
                )
                done.append(f'renamed {old} to {new}')
            elif op == 'move':
                name, where = _pair(op, value)
                try:
                    x, y, z = (float(part) for part in where.split(','))
                except ValueError:
                    raise ValueError(f'--move takes NAME=X,Y,Z, not {value!r}') from None
                ident = _object_id(objects, name)
                nmo.run(
                    'entity',
                    'set-position',
                    '--id',
                    str(ident),
                    f'{x:g}',
                    f'{y:g}',
                    f'{z:g}',
                    str(staging),
                    '-o',
                    str(step),
                )
                done.append(f'moved {name} to ({x:g}, {y:g}, {z:g})')
            elif op == 'delete':
                nmo.run(
                    'object',
                    'delete',
                    str(_object_id(objects, value)),
                    str(staging),
                    '-o',
                    str(step),
                )
                done.append(f'deleted {value}')
            elif op == 'sector':
                name, number = _pair(op, value)
                if not number.isdigit() or int(number) < 1:
                    raise ValueError(f'--sector takes NAME=N with N a sector number, not {value!r}')
                ident = str(_object_id(objects, name))
                target = f'Sector_{int(number):02d}'
                for group, members in nmo.groups(staging).items():
                    if (
                        group.startswith('Sector_')
                        and group != target
                        and any(str(member['id']) == ident for member in members)
                    ):
                        nmo.run(
                            'group', 'remove', '--name', group, ident, str(staging), '-o', str(step)
                        )
                        os.replace(step, staging)
                        nmo.invalidate(staging)
                nmo.run(
                    'group',
                    'add',
                    '--name',
                    target,
                    '--create',
                    ident,
                    str(staging),
                    '-o',
                    str(step),
                )
                done.append(f'put {name} in sector {int(number)}')
            else:
                raise ValueError(f'unknown edit {op!r}; edits: {", ".join(EDIT_OPS)}')
            os.replace(step, staging)
            nmo.invalidate(staging)
        nmo.run('validate', 'all', str(staging))
        os.replace(staging, out)
    finally:
        staging.unlink(missing_ok=True)
        step.unlink(missing_ok=True)
        nmo.invalidate(staging)
    nmo.invalidate(out)
    return done


# --- the play window that `dev --play` keeps open -------------------------


INSTANCE = re.compile(r'^(.*)\[\d+\]$')
SECTOR_GROUP = re.compile(r'^Sector_(\d+)$')
CHANGE_ORDER = (
    'added', 'removed', 'renamed', 'moved', 'turned', 'reshaped', 'shown', 'hidden', 'regrouped'
)


def _vector(value: object) -> tuple[float, float, float] | None:
    if isinstance(value, (list, tuple)) and len(value) == 3:
        try:
            return (float(value[0]), float(value[1]), float(value[2]))
        except (TypeError, ValueError):
            return None
    return None


def _number(value: float) -> str:
    return f'{value:.2f}'.rstrip('0').rstrip('.')


def _point(p: tuple[float, float, float]) -> str:
    return '(' + ', '.join(_number(v) for v in p) + ')'


def _groups_text(names: list[str]) -> str:
    sectors = sorted(int(m[1]) for n in names if (m := SECTOR_GROUP.match(n)))
    others = sorted(n for n in names if not SECTOR_GROUP.match(n))
    parts = [f'sector {n}' for n in sectors] + others
    return ', '.join(parts)


def describe_changes(
    diffs: list,
    before: dict[str, object] | None = None,
    after: dict[str, object] | None = None,
) -> dict:
    """compare_nmo's field-by-field diffs, gathered by object into what a map
    maker did: objects added, removed, renamed, moved, turned, reshaped, shown,
    hidden or put in other groups, materials changed, and what else differs.
    before and after give each object's position in the two levels: an object
    removed and one added at the same place in the same groups were renamed."""
    objects: dict[str, dict] = {}

    def entry(subject: str) -> dict:
        found = INSTANCE.match(subject)
        name = found.group(1) if found else subject
        return objects.setdefault(name, {'name': name, 'changes': {}, 'joined': [], 'left': []})

    materials: dict[str, list[str]] = {'added': [], 'removed': [], 'changed': []}
    groups: dict[str, list[str]] = {'added': [], 'removed': []}
    other: list[str] = []
    for diff in diffs:
        kind, subject, message = diff.category, diff.subject, diff.message
        if kind == 'entity' and message.startswith(('extra', 'missing')):
            entry(subject)['changes']['added' if message.startswith('extra') else 'removed'] = ''
        elif kind in ('marker', 'checkpoint') and message.startswith('marker list'):
            was, now = list(diff.reference or ()), list(diff.candidate or ())
            gone = [n for n in was if n not in now]
            new = [n for n in now if n not in was]
            text = f'{subject}: {len(was)} to {len(now)} markers'
            if new:
                text += ', adds ' + ', '.join(new)
            if gone:
                text += ', drops ' + ', '.join(gone)
            other.append(text)
        elif kind in ('marker', 'checkpoint') and message.startswith('visibility'):
            entry(subject)['changes']['shown' if diff.candidate else 'hidden'] = ''
        elif kind == 'transform' or (
            kind in ('marker', 'checkpoint') and message.startswith('world transform')
        ):
            was, now = _vector(diff.reference), _vector(diff.candidate)  # positions
            if was and now and max(abs(a - b) for a, b in zip(was, now)) > 1e-3:
                distance = sum((a - b) ** 2 for a, b in zip(was, now)) ** 0.5
                entry(subject)['changes']['moved'] = (
                    f'{_point(was)} to {_point(now)}, {_number(distance)} units'
                )
            else:
                entry(subject)['changes']['turned'] = 'turned or scaled in place'
        elif kind == 'mesh':
            if 'world_bbox' in message:
                continue  # follows from a move or a new shape, said by those
            detail = ''
            if 'triangle_count' in message:
                detail = f'{diff.reference} to {diff.candidate} triangles'
            elif 'materials' in message:
                detail = 'other materials'
            entry(subject)['changes'].setdefault('reshaped', detail)
        elif kind == 'visibility':
            entry(subject)['changes']['shown' if diff.candidate else 'hidden'] = ''
        elif kind == 'group' and message.startswith('members differ'):
            for name, _class in diff.reference or ():
                entry(name)['left'].append(subject)
            for name, _class in diff.candidate or ():
                entry(name)['joined'].append(subject)
        elif kind == 'group' and message.startswith(('extra', 'missing')):
            groups['added' if message.startswith('extra') else 'removed'].append(subject)
        elif kind == 'group':
            other.append(f'group {subject}: {message}')
        elif kind == 'material':
            key = 'changed'
            if message.startswith(('extra', 'missing')):
                key = 'added' if message.startswith('extra') else 'removed'
            materials[key].append(subject)
        else:
            other.append(f'{kind} {subject}: {message}')

    _pair_renames(objects, before or {}, after or {})
    changed = []
    for item in objects.values():
        changes = item['changes']
        if 'added' in changes:
            changes['added'] = f'in {_groups_text(item["joined"])}' if item['joined'] else ''
        elif 'removed' in changes:
            changes['removed'] = f'was in {_groups_text(item["left"])}' if item['left'] else ''
        elif item['joined'] or item['left']:
            moves = []
            if item['left']:
                moves.append(f'out of {_groups_text(item["left"])}')
            if item['joined']:
                moves.append(f'into {_groups_text(item["joined"])}')
            changes['regrouped'] = ', '.join(moves)
        if changes:
            changed.append({'name': item['name'], 'changes': changes})
    changed.sort(key=lambda c: (min(CHANGE_ORDER.index(k) for k in c['changes']), c['name']))
    return {
        'objects': changed,
        'groups': {key: sorted(names) for key, names in groups.items() if names},
        'materials': {key: sorted(names) for key, names in materials.items() if names},
        'other': other,
    }


def _pair_renames(objects: dict[str, dict], before: dict, after: dict) -> None:
    removed = [o for o in objects.values() if 'removed' in o['changes']]
    added = [o for o in objects.values() if 'added' in o['changes']]
    for old in removed:
        at = _vector(before.get(old['name']))
        if at is None:
            continue
        same = [
            new
            for new in added
            if 'added' in new['changes']
            and sorted(new['joined']) == sorted(old['left'])
            and (there := _vector(after.get(new['name']))) is not None
            and max(abs(a - b) for a, b in zip(at, there)) <= 1e-3
        ]
        if len(same) != 1:
            continue
        new = same[0]
        new['changes'] = {'renamed': f'was {old["name"]}'}
        new['joined'] = []
        old['changes'] = {}
        old['left'] = []


def change_tally(changes: dict) -> str:
    """How many objects each kind of change touched, as "3 moved, 1 removed"."""
    counts = {verb: 0 for verb in CHANGE_ORDER}
    for item in changes['objects']:
        for verb in item['changes']:
            counts[verb] += 1
    return ', '.join(f'{n} {verb}' for verb, n in counts.items() if n)


def change_lines(changes: dict, limit: int = 60) -> list[str]:
    """The changes as text, one object a line, the verb first."""
    lines: list[str] = []
    rows = [
        (verb, item['name'], detail)
        for item in changes['objects']
        for verb, detail in sorted(
            item['changes'].items(), key=lambda kv: CHANGE_ORDER.index(kv[0])
        )
    ]
    width = max((len(name) for _, name, _ in rows[:limit]), default=0)
    for verb, name, detail in rows[:limit]:
        lines.append(f'  {verb:9} {name:{width}}  {detail}'.rstrip())
    if len(rows) > limit:
        lines.append(f'  ... and {len(rows) - limit} more (--raw lists every difference)')
    for what in ('groups', 'materials'):
        for key, names in changes.get(what, {}).items():
            shown = ', '.join(names[:8]) + (f' and {len(names) - 8} more' if len(names) > 8 else '')
            lines.append(f'  {what} {key}: {shown}')
    for text in changes['other'][:20]:
        lines.append(f'  also: {text}')
    if len(changes['other']) > 20:
        lines.append(f'  ... and {len(changes["other"]) - 20} more (--raw lists every difference)')
    return lines


def start_player(command: list[str]) -> subprocess.Popen:
    """Start a play window in a process group of its own, so stop_player can
    close the nmo window that `ballance play` starts as well as `play` itself."""
    if os.name == 'nt':
        return subprocess.Popen(command, creationflags=subprocess.CREATE_NEW_PROCESS_GROUP)
    return subprocess.Popen(command, start_new_session=True)


def stop_player(player: subprocess.Popen | None, timeout: float = 5.0) -> None:
    """Close a play window started by start_player, with everything it started."""
    if player is None or player.poll() is not None:
        return
    if os.name == 'nt':
        subprocess.run(
            ['taskkill', '/T', '/F', '/PID', str(player.pid)], capture_output=True, check=False
        )
    else:
        with contextlib.suppress(ProcessLookupError):
            os.killpg(player.pid, signal.SIGTERM)
    try:
        player.wait(timeout=timeout)
    except subprocess.TimeoutExpired:
        if os.name != 'nt':
            with contextlib.suppress(ProcessLookupError):
                os.killpg(player.pid, signal.SIGKILL)
        player.wait(timeout=timeout)
