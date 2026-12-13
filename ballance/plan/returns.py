"""Plan explicit optional return roads without renumbering checkpoints."""

from copy import deepcopy
from dataclasses import replace
from math import dist
import re

from ..core.geometry import back_of, left_of, right_of
from ..core.space import Volume, bounds, inflate
from ..kit.floors import RISE
from ..route.clashes import part_boxes
from ..route.ir.identity import part_id
from ..route.layout import Layout
from ..route.spaces import route_space
from ..route.witness import scan_proximity_hazards
from .router import CorridorRequest, PortPose, route_free_segment


def areas(layout):
    """Free ports in the area's incoming frame, with stable source locations."""
    result = {}
    for seg in layout.main_segments:
        name = seg['name']
        if seg['what'] != 'area' or name not in layout.nodes:
            continue
        _, h, step, sides, _ = layout.nodes[name]
        origin = layout.parts[step].origin
        d = tuple(seg['start_heading'])
        labels = {d: 'straight', left_of(d): 'left', right_of(d): 'right'}
        ports = {labels[out]: PortPose(x, h + RISE, z, out) for (x, z), out in sides}
        result[name] = dict(
            sector=seg['sector'],
            step=step,
            ports=ports,
            pointer=origin.pointer,
            editable=not origin.instances
            and bool(re.fullmatch(r'/sectors/\d+/\d+', origin.pointer)),
        )
    return result


def _obstacles(layout, route):
    space = route_space(layout)
    for part in layout.parts:
        # Mesh assets are optional at design time. Bound native objects separately.
        geometry = replace(part, marks=[], module_floors=[], elements=[], modules=[])
        solid, room = part_boxes(geometry, None)
        for box in solid + room:
            space.add(Volume(part_id(part), 'road', box))
        for _, _, position, *rest in part.elements + part.modules:
            space.add(Volume(part_id(part), 'mechanism', inflate(bounds([position]), 5)))
    for i, (p, _) in enumerate(layout.checkpoints, 1):
        space.add(Volume(f'checkpoint/{i}', 'activation', inflate(bounds([p]), 7)))
    scripts = route.get('scripts') or []
    moves = {}
    for script in scripts.get('items', []) if isinstance(scripts, dict) else scripts:
        if script.get('kind') == 'latch':
            for action in script['moves']:
                moves.setdefault(action['target'], []).extend((action['from'], action['to']))
    for prop in route.get('props', []):
        p = prop.get('position', [0, 0, 0])
        radius = 2.0
        definition = route.get('prop_defs', {}).get(prop.get('def'), prop)
        for shape in definition.get('parts', []):
            if 'box' in shape:
                box = shape['box']
                radius = max(
                    radius, dist(box.get('center', [0] * 3), [0] * 3) + dist(box['half'], [0] * 3)
                )
        swept = [p, *moves.get(prop['name'], [])]
        space.add(Volume('prop/' + str(prop['name']), 'prop', inflate(bounds(swept), radius)))
    return space


def plan_return(
    route, source, target, *, edge_id, side=None, target_side=None, max_expansions=1200
):
    """Return an independent draft and preview. Search closest facing ports first."""
    if not isinstance(edge_id, str) or not re.fullmatch(r'[A-Za-z][A-Za-z0-9_.-]*', edge_id):
        raise ValueError('Road ID must start with a letter and contain letters, digits, _, . or -')
    if type(max_expansions) is not int or not 1 <= max_expansions <= 10000:
        raise ValueError('Expected a search budget of 1..10000 per port pair')
    layout = Layout(route)
    nodes = areas(layout)
    if source not in nodes or target not in nodes:
        raise ValueError('Select two named main-route areas')
    a, b = nodes[source], nodes[target]
    if a['sector'] <= b['sector'] or not a['editable']:
        raise ValueError('Choose an editable source area later than the destination sector')
    if any(br['branch_id'] == edge_id for br in layout.branch_records):
        raise ValueError('Duplicate branch ID: ' + edge_id)
    pairs = sorted(
        (dist(p.pos3(), q.pos3()), s, t, p, q)
        for s, p in a['ports'].items()
        if not side or side == s
        for t, q in b['ports'].items()
        if not target_side or target_side == t
    )
    if not pairs:
        raise ValueError('No available pair of area ports')
    space = _obstacles(layout, route)
    ignore = tuple(part_id(layout.parts[n['step']]) for n in (a, b))
    failures = []
    for _, s, t, p, q in pairs:
        req = CorridorRequest(
            edge_id, 1, p, replace(q, heading=back_of(q.heading)), ignore_owners=ignore
        )
        try:
            path = route_free_segment(req, space, max_expansions=max_expansions)
            hits = space.query([v.box for v in path.volumes], ignore=ignore)
            if hits:
                raise ValueError(f'Final road intersects {hits[0]["owner"]}')
            candidate = deepcopy(route)
            candidate['schema_version'] = 1
            _, _, i, j = a['pointer'].split('/')
            piece = candidate['sectors'][int(i)][int(j)]
            branch = dict(
                id=edge_id,
                side=s,
                role='optional',
                end_mode='rejoin',
                to=target,
                cross_sector=True,
                rise=0,
                route=[
                    dict(
                        floor_path=dict(
                            segments=path.segments, width=path.width, section='v', step=2.0
                        )
                    )
                ],
            )
            piece.setdefault('branches', []).append(branch)
            after = Layout(candidate)
            if after.checkpoints != layout.checkpoints or after.balloon != layout.balloon:
                raise ValueError('Road changes checkpoint or finish placement')
            hazards = scan_proximity_hazards(after)['hazards']
            if hazards:
                raise ValueError(f'Unsafe checkpoint or finish proximity: {hazards[0]}')
            return candidate, dict(
                id=edge_id,
                source=source,
                target=target,
                side=s,
                target_side=t,
                points=path.world_points,
                expanded=path.expansions_used,
                length=sum(dist(u, v) for u, v in zip(path.world_points, path.world_points[1:])),
                warning='Bidirectional road. Test for shortcuts in both directions before release.',
            )
        except ValueError as exc:
            failures.append(f'{s} → {t}: {exc}')
    raise ValueError('No verified return road. ' + ' | '.join(failures))
