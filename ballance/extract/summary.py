"""What a Ballance level holds, read from any level file: its sectors and what
is in each, the markers and physics groups, its textures, and the mistakes a
level file can carry that the game will not report.
"""

from __future__ import annotations

import re
from collections import Counter
from pathlib import Path

from ..core.nmo import Nmo
from ..game.catalog import mechanism_of

SECTOR = re.compile(r'Sector_(\d+)$')
MARKERS = {
    'start': 'PS_Levelstart',
    'checkpoints': 'PC_Checkpoints',
    'reset_points': 'PR_Resetpoints',
    'balloon': 'PE_Levelende',
}
PHYSICS = {'floors': 'Phys_Floors', 'rails': 'Phys_FloorRails', 'stoppers': 'Phys_FloorStopper'}
# elements the game brings in sector by sector; markers (PS_, PC_, PR_, PE_) stand outside
PLACED = 'P_'


def textures(path: Path, nmo: Nmo, game: Path | None = None) -> list[dict]:
    """Each texture: its id and name, whether its image is inside the file, the
    file it names otherwise, and whether the game has that file."""
    available = None
    if game is not None and (game / 'Textures').is_dir():
        available = {entry.name.lower() for entry in (game / 'Textures').iterdir()}
    found = []
    for texture in nmo.data('texture', 'list', str(path))['textures']:
        entry = {
            'id': texture['id'],
            'name': texture['name'],
            'embedded': not texture.get('is_external', False),
            'width': texture.get('width', 0),
            'height': texture.get('height', 0),
            'file': None,
            'in_game': None,
        }
        if not entry['embedded']:
            shown = nmo.data('texture', 'show', str(texture['id']), str(path))
            names = [name for name in shown.get('slot_filenames') or () if name]
            entry['file'] = names[0] if names else None
            if available is not None and entry['file']:
                entry['in_game'] = Path(entry['file'].replace('\\', '/')).name.lower() in available
        found.append(entry)
    return found


def level_summary(path: Path, nmo: Nmo, *, game: Path | None = None) -> dict:
    """The sectors, elements, markers, physics groups and textures of a level file."""
    groups = nmo.groups(path)
    member_groups: dict[str, list[str]] = {}
    for group, members in groups.items():
        for member in members:
            member_groups.setdefault(member['name'], []).append(group)

    def kinds(names) -> dict[str, int]:
        counted = Counter()
        for name in names:
            mechanism = mechanism_of(name, member_groups.get(name, []))
            if mechanism is not None:
                counted[mechanism.name] += 1
        return dict(sorted(counted.items(), key=lambda item: (-item[1], item[0])))

    sector_groups = sorted(
        ((int(match.group(1)), group) for group in groups if (match := SECTOR.fullmatch(group))),
    )
    sectors = [
        {
            'sector': number,
            'objects': len(groups[group]),
            'holds': kinds(member['name'] for member in groups[group]),
        }
        for number, group in sector_groups
    ]
    markers = {key: [m['name'] for m in groups.get(group, ())] for key, group in MARKERS.items()}
    every_element = {name for name in member_groups if mechanism_of(name, member_groups[name])}
    in_sectors = {m['name'] for _, group in sector_groups for m in groups[group]}
    textures_found = textures(path, nmo, game)
    info = nmo.data('file', 'info', str(path))

    problems: list[str] = []
    count = len(sectors)
    numbers = [number for number, _ in sector_groups]
    if numbers != list(range(1, count + 1)):
        problems.append(f'sector groups are not numbered 1..{count}: {numbers}')
    if len(markers['start']) != 1:
        problems.append(f'{len(markers["start"])} starts (PS_Levelstart holds one)')
    if len(markers['balloon']) != 1:
        problems.append(f'{len(markers["balloon"])} balloons (PE_Levelende holds one)')
    if count and len(markers['checkpoints']) != count - 1:
        problems.append(
            f'{len(markers["checkpoints"])} checkpoints for {count} sectors (one between each two)'
        )
    if count and len(markers['reset_points']) != count:
        problems.append(
            f'{len(markers["reset_points"])} reset points for {count} sectors (one each)'
        )
    loose = sorted(name for name in every_element - in_sectors if name.startswith(PLACED))
    if loose:
        problems.append(
            f'{len(loose)} elements in no sector, so the game never brings them in: '
            + ', '.join(loose[:8])
            + (' ...' if len(loose) > 8 else '')
        )
    missing = [t['file'] for t in textures_found if t['in_game'] is False]
    if missing:
        problems.append(
            f'{len(missing)} textures name files the game lacks, so they show blank: '
            + ', '.join(missing[:8])
            + (' ...' if len(missing) > 8 else '')
        )

    return {
        'file': str(path),
        'size_bytes': path.stat().st_size,
        'objects': info.get('object_count'),
        'groups': len(groups),
        'sectors': sectors,
        'markers': {key: len(names) for key, names in markers.items()},
        'elements': kinds(every_element),
        'physics': {key: len(groups.get(group, ())) for key, group in PHYSICS.items()},
        'textures': {
            'count': len(textures_found),
            'embedded': sum(t['embedded'] for t in textures_found),
            'missing_in_game': missing,
        },
        'problems': problems,
    }


def _count(n: int, noun: str) -> str:
    return f'{n} {noun}' if n == 1 else f'{n} {noun}s'


def summary_lines(summary: dict, start_ball: str | None = None) -> list[str]:
    """The summary as a short report."""
    markers = summary['markers']
    sectors = summary['sectors']
    head = (
        f'{Path(summary["file"]).name}  ({summary["size_bytes"] // 1024} KB, '
        f'{summary["objects"]} objects, {summary["groups"]} groups)'
    )
    play = [_count(len(sectors), 'sector'), _count(markers['checkpoints'], 'checkpoint')]
    if start_ball:
        play.insert(0, f'starts as {start_ball}')
    lines = [head, '  ' + ', '.join(play)]
    for sector in sectors:
        holds = ', '.join(f'{name} x{n}' if n > 1 else name for name, n in sector['holds'].items())
        lines.append(f'  sector {sector["sector"]:2d}: {holds or "nothing placed"}')
    physics = summary['physics']
    lines.append(
        f'  physics: {_count(physics["floors"], "floor")}, {_count(physics["rails"], "rail")}, '
        f'{_count(physics["stoppers"], "stopper")}'
    )
    tex = summary['textures']
    lines.append(
        f'  textures: {tex["count"]} ({tex["embedded"]} inside the file, '
        f'{tex["count"] - tex["embedded"]} from the game folder)'
    )
    if summary['problems']:
        lines.append('  problems:')
        lines.extend(f'    {problem}' for problem in summary['problems'])
    else:
        lines.append('  no problems found')
    return lines
