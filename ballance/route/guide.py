"""The piece guide: what each route piece is, its fields and a small example.

`piece_guide.json` beside this module holds one entry per piece kind, and one per
mechanism module.  Each entry's example is laid in a route of its own
(`example_route`), so the guide's examples can be built, drawn and tested.
"""

from __future__ import annotations

import difflib
import json
from functools import lru_cache
from pathlib import Path
from typing import Any

GUIDE_PATH = Path(__file__).resolve().with_name('piece_guide.json')
GROUPS = ('floors', 'wood', 'rails', 'mechanisms', 'free-form', 'vertical', 'puzzles')
LEAD_IN: list[dict[str, Any]] = [{'road': 10}]
LEAD_OUT: list[dict[str, Any]] = [{'road': 10}]
LAST_SECTOR: list[dict[str, Any]] = [{'road': 15}]


@lru_cache(maxsize=1)
def entries() -> tuple[dict[str, Any], ...]:
    data = json.loads(GUIDE_PATH.read_text(encoding='utf-8'))
    return tuple(data['entries'])


def find(name: str) -> dict[str, Any]:
    """The entry named by its id, piece kind, module name or title."""
    wanted = name.strip().lower()
    for entry in entries():
        names = {entry['id'].lower(), entry['title'].lower()}
        if entry['id'].startswith('module:'):
            names.add(entry['id'].split(':', 1)[1].lower())
        elif entry['kind'] == entry['id']:
            names.add(entry['kind'])
        if wanted in names:
            return entry
    known = [entry['id'] for entry in entries()] + [entry['title'] for entry in entries()]
    close = difflib.get_close_matches(name, known, n=3, cutoff=0.5)
    hint = f'; did you mean {", ".join(close)}?' if close else '; `ballance pieces` lists them'
    raise ValueError(f'no piece named {name!r}{hint}')


def example_pieces(entry: dict[str, Any]) -> tuple[list[dict[str, Any]], range]:
    """The first sector of the entry's example route, and where its example
    pieces are in that sector."""
    before = list(entry.get('before', ()))
    example = list(entry['example'])
    after = list(entry.get('after', ()))
    sector = [*LEAD_IN, *before, *example, *after, *LEAD_OUT]
    first = len(LEAD_IN) + len(before)
    return sector, range(first, first + len(example))


def example_route(entry: dict[str, Any]) -> dict[str, Any]:
    """A two-sector route that shows the entry's example, ready to build."""
    sector, _featured = example_pieces(entry)
    return {
        'schema_version': 1,
        'name': slug(entry),
        'start': {'x': 0, 'z': 0, 'heading': '+x'},
        'sectors': [sector, list(LAST_SECTOR)],
    }


def featured_pointers(entry: dict[str, Any]) -> list[str]:
    """JSON pointers of the example's pieces in example_route."""
    _sector, featured = example_pieces(entry)
    return [f'/sectors/0/{index}' for index in featured]


def slug(entry: dict[str, Any]) -> str:
    return entry['id'].replace('module:', '').replace('_', '-').lower()


def grouped() -> list[tuple[str, list[dict[str, Any]]]]:
    by_group: dict[str, list[dict[str, Any]]] = {}
    for entry in entries():
        by_group.setdefault(entry['group'], []).append(entry)
    order = [group for group in GROUPS if group in by_group]
    order += sorted(group for group in by_group if group not in GROUPS)
    return [(group, by_group[group]) for group in order]


def example_text(entry: dict[str, Any]) -> str:
    """The example as it is written in a route's sector, one piece a line."""
    return '\n'.join(json.dumps(piece, ensure_ascii=False) for piece in entry['example'])


def entry_lines(entry: dict[str, Any]) -> list[str]:
    name = entry['id'].split(':', 1)[1] if entry['id'].startswith('module:') else entry['kind']
    lines = [f'{entry["title"]} ({name}, {entry["group"]})', f'  {entry["summary"]}']
    if entry.get('balls'):
        lines.append(f'  balls: {entry["balls"]}')
    lines.append('  fields:')
    width = max(len(field) for field in entry['fields'])
    lines.extend(f'    {field.ljust(width)}  {text}' for field, text in entry['fields'].items())
    lines.append('  example:')
    lines.extend(f'    {line},' for line in example_text(entry).splitlines())
    if entry.get('before') or entry.get('after'):
        joined = ', '.join(json.dumps(p) for p in entry.get('before', ())) or '-'
        lines.append(f'  comes after: {joined}')
        joined = ', '.join(json.dumps(p) for p in entry.get('after', ())) or '-'
        lines.append(f'  goes on to:  {joined}')
    return lines
