"""Road network, latch and progression transactions against the current draft."""

from copy import deepcopy
import json
import re

from ballance.core.latch import latch_schedule
from ballance.plan.returns import areas, plan_return
from ballance.route.layout import Layout
from ballance.route.progression import analyze_progression


def _items(route):
    scripts = route.setdefault('scripts', [])
    return scripts.setdefault('items', []) if isinstance(scripts, dict) else scripts


def overview(session):
    route = deepcopy(session.route)
    layout = Layout(route)
    nodes = areas(layout)
    lines = []
    labels = []
    for seg in layout.main_segments:
        a, b = seg['start_pos'], seg['end_pos']
        lines.append([a, b])
        if seg['what'] != 'area':
            continue
        origin = layout.parts[seg['step']].origin
        name = seg['name']
        item = nodes.get(name, {})
        labels.append(
            dict(
                name=name,
                sector=seg['sector'],
                point=[(u + v) / 2 for u, v in zip(a, b)],
                ports=list(item.get('ports', {})),
                pointer=origin.pointer,
                editable=not origin.instances
                and bool(re.fullmatch(r'/sectors/\d+/\d+', origin.pointer)),
            )
        )
    objects = {}
    manifest = session.current / 'manifest.json'
    if manifest.exists():
        for obj in json.loads(manifest.read_text(encoding='utf8'))['scenes'][0]['objects']:
            position = obj.get('transform', {}).get('position') or obj.get('position')
            if position:
                objects[obj['name']] = position
    for prop in route.get('props', []):
        objects[prop['name']] = prop.get('position', [0, 0, 0])
    return dict(
        areas=labels,
        lines=lines,
        branches=[b['waypoints_3d'] for b in layout.branch_records],
        checkpoints=[p for p, _ in layout.checkpoints],
        objects=objects,
        props=[p['name'] for p in route.get('props', [])],
        latches=[s for s in _items(route) if s.get('kind') == 'latch'],
        progression=route.get('progression'),
        sectors=len(layout.sectors),
    )


def change(route, action, piece):
    if not isinstance(piece, dict):
        raise ValueError('Expected design details')
    if action == 'connect':
        return plan_return(route, **piece)
    candidate = deepcopy(route)
    if action == 'name_area':
        path = piece['pointer']
        if (
            not re.fullmatch(r'/sectors/\d+/\d+', path)
            or not isinstance(piece['name'], str)
            or not piece['name'].strip()
        ):
            raise ValueError('Choose an unnamed area and provide a name')
        _, _, i, j = path.split('/')
        item = candidate['sectors'][int(i)][int(j)]
        if 'area' not in item or item.get('name'):
            raise ValueError('Select an unnamed area')
        item['name'] = piece['name'].strip()
        Layout(candidate)
        return candidate, {}
    if action == 'progression':
        report = analyze_progression(piece, sectors=len(route['sectors']))
        candidate['progression'] = deepcopy(piece)
        return candidate, report
    if action not in ('save_latch', 'remove_latch'):
        raise ValueError('Unknown design operation')
    scripts = _items(candidate)
    key = piece['id']
    matches = [i for i, s in enumerate(scripts) if s.get('id') == key]
    if len(matches) > 1 or matches and scripts[matches[0]].get('kind') != 'latch':
        raise ValueError('Script ID already in use')
    if action == 'remove_latch':
        if not matches:
            raise ValueError('Unknown latch')
        scripts.pop(matches[0])
    else:
        if piece.get('kind') != 'latch' or latch_schedule(piece)['sector'] > len(route['sectors']):
            raise ValueError('Invalid latch or sector')
        if matches:
            scripts[matches[0]] = deepcopy(piece)
        else:
            scripts.append(deepcopy(piece))
    return candidate, {}
