"""Authored placement permissions and fixed parent ownership for scenery."""

import math

from ..kit.floors import RISE, WALL
from ..game.resources import resource, scenery_resource, catalog
from ..core.geometry import at
from ..core.nmo import compose_matrix, place
from ..core.obj import Mesh, Triangle, read_obj
from ..core.project import mesh_owners, object_mesh
from .spaces import part_id
from .modules import MODULE_FLOORS


def surface_at(triangle: Triangle, x: float, z: float) -> float | None:
    a, b, c = triangle.points
    denominator = (b[2] - c[2]) * (a[0] - c[0]) + (c[0] - b[0]) * (a[2] - c[2])
    if abs(denominator) < 1e-10:
        return None
    u = ((b[2] - c[2]) * (x - c[0]) + (c[0] - b[0]) * (z - c[2])) / denominator
    v = ((c[2] - a[2]) * (x - c[0]) + (a[0] - c[0]) * (z - c[2])) / denominator
    w = 1.0 - u - v
    return u * a[1] + v * b[1] + w * c[1] if min(u, v, w) >= -1e-5 else None


def surface_contact(box: tuple, triangles: list[Triangle]) -> bool:
    """Verify the capital's 4 corners and center contact the parent floor's actual
    top or underside (y - WALL) surface within the verifier's contact tolerances."""
    if not triangles:
        return True
    x0, x1, _, top, z0, z1 = box
    probes = [(x, z) for x in (x0, x1) for z in (z0, z1)] + [((x0 + x1) / 2.0, (z0 + z1) / 2.0)]
    return all(
        any(
            y is not None
            and (
                y - 0.02 <= top <= y + RISE + 0.02
                or y - WALL - 0.02 <= top <= y - WALL + RISE + 0.02
            )
            for y in (surface_at(t, x, z) for t in triangles)
        )
        for x, z in probes
    )


def _mesh_to_triangles(mesh: Mesh) -> list[Triangle]:
    by_idx: list[tuple[float, float, float] | None] = [None] * (mesh.count + 1)
    for (pt_line, _, _), idx in mesh.corners.items():
        _, x, y, z = pt_line.split()
        by_idx[idx] = (float(x), float(y), float(z))
    tris: list[Triangle] = []
    for line in mesh.lines:
        if not line.startswith('f '):
            continue
        refs = [int(tok.split('/')[0]) for tok in line[2:].split()]
        pts = [by_idx[r] for r in refs if by_idx[r] is not None]
        for k in range(1, len(pts) - 1):
            tris.append(Triangle(None, [pts[0], pts[k], pts[k + 1]], None, None))
    return tris


def part_surface_triangles(part, assets=None) -> list[Triangle]:
    """Actual world-space triangles of a part's supporting floor surfaces."""
    tris: list[Triangle] = []
    for grid, piece in part.floors:
        probe = Mesh()
        grid.build(probe, pieces=[piece])
        tris.extend(_mesh_to_triangles(probe))
    for function, (x, z), *rest in part.extras:
        probe = Mesh()
        function(probe, x, z, *rest)
        tris.extend(_mesh_to_triangles(probe))
    if assets is not None:
        for kind, _, position, turn in part.module_floors:
            for floor in MODULE_FLOORS.get(kind, ()):
                if floor.support:
                    continue
                mesh_path = assets.out / assets.mesh(floor.name)
                if mesh_path.is_file():
                    mat = compose_matrix(position, [0.0, turn, 0.0], [1.0, 1.0, 1.0])
                    for t in read_obj(mesh_path):
                        tris.append(Triangle(t.material, [place(mat, p) for p in t.points], None, None))
        for kind, position, turn in part.marks:
            mesh_path = assets.out / assets.mesh(kind)
            if mesh_path.is_file():
                mat = compose_matrix(position, [0.0, turn, 0.0], [1.0, 1.0, 1.0])
                for t in read_obj(mesh_path):
                    tris.append(Triangle(t.material, [place(mat, p) for p in t.points], None, None))
    return tris


def symmetric(positions, balloon):
    if len(positions) != 2 or balloon is None:
        return False
    (x, y, z), (dx, dz) = balloon
    local = [
        ((p[0] - x) * dx + (p[2] - z) * dz, (p[0] - x) * dz - (p[2] - z) * dx, p[1] - y)
        for p in positions
    ]
    a, b = local
    return (
        abs(a[0] - b[0]) < 1e-5
        and abs(a[2] - b[2]) < 1e-5
        and abs(a[1] + b[1]) < 1e-5
        and a[1] * b[1] < 0
    )


def supported(box, regions, surface_tris=None):
    x0, x1, _, top, z0, z1 = box
    candidates = [
        r
        for r in regions
        if r[2] - 0.02 <= top <= r[3] + RISE + 0.02
        and r[0] <= x1 + 0.02
        and r[1] >= x0 - 0.02
        and r[4] <= z1 + 0.02
        and r[5] >= z0 - 0.02
    ]
    # A triangulated platform has many adjacent regions. Its capital can
    # span several; require their union to cover the entire footprint.
    xs = sorted({x0, x1, *[max(x0, min(x1, r[k])) for r in candidates for k in (0, 1)]})
    zs = sorted({z0, z1, *[max(z0, min(z1, r[k])) for r in candidates for k in (4, 5)]})
    covered = bool(candidates) and all(
        any(
            r[0] - 0.02 <= (a + b) / 2 <= r[1] + 0.02 and r[4] - 0.02 <= (c + d) / 2 <= r[5] + 0.02
            for r in candidates
        )
        for a, b in zip(xs, xs[1:])
        for c, d in zip(zs, zs[1:])
    )
    if not covered:
        return False
    if surface_tris:
        return surface_contact(box, surface_tris)
    return True


def policy(settings, identifier, mode, parent):
    value = settings.get(identifier, {})
    if not isinstance(value, dict) or set(value) - {
        'mode',
        'max_shift',
        'allow_brace',
        'allow_omit',
        'parent',
        'position',
        'yaw',
    }:
        raise ValueError(
            f'{identifier}: placement rule accepts mode, max_shift, '
            'allow_brace, allow_omit and parent'
        )
    result = {
        'mode': mode,
        'max_shift': 15.0,
        'allow_brace': False,
        'allow_omit': False,
        'parent': parent,
    } | value
    if not isinstance(result['parent'], str) or not result['parent']:
        raise ValueError(f'{identifier}: parent must be an entity ID')
    if result['mode'] not in ('locked', 'nearby', 'attached'):
        raise ValueError(f'{identifier}: mode must be locked, nearby or attached')
    if mode != 'nearby' and result['mode'] == 'nearby':
        raise ValueError(f'{identifier}: a support cannot discard its attachment')
    if mode == 'nearby' and result['mode'] == 'attached':
        raise ValueError(f'{identifier}: lamps move as an assembly; use nearby or locked')
    if mode == 'nearby' and result['parent'] != parent:
        raise ValueError(f'{identifier}: cannot change a lamp assembly parent')
    if mode == 'locked' and result['parent'] != parent and result['mode'] == 'locked':
        raise ValueError(f'{identifier}: reparenting a native support requires attached mode')
    distance = result['max_shift']
    if (
        isinstance(distance, bool)
        or not isinstance(distance, (int, float))
        or not math.isfinite(distance)
        or not 0 <= distance <= 40
    ):
        raise ValueError(f'{identifier}: max_shift must be within 0..40')
    if any(type(result[k]) is not bool for k in ('allow_brace', 'allow_omit')):
        raise ValueError(f'{identifier}: allow_brace and allow_omit must be boolean')
    if result['allow_brace'] and result['mode'] != 'attached':
        raise ValueError(f'{identifier}: a brace requires attached mode')
    return result


def candidates(layout, lamps, poles, solid_by_part, box_at, settings, surface_by_part=None):
    """Assign stable accessory IDs before fitting, including omitted candidates."""
    surface_by_part = surface_by_part or {}
    actors = []
    parts = {part_id(p): p for p in layout.parts}
    for i, position in enumerate(lamps):
        identity, parent = getattr(layout, 'lamp_anchors', {}).get(
            tuple(position), (f'lamp/{i}', 'marker')
        )
        _, lamp = scenery_resource('lamp')
        actors.append(
            {
                'id': identity,
                'role': 'lamp',
                'kinds': tuple(lamp['attachments']['assembly']['parts']),
                'anchor': position,
                'parent': parent,
                'turn': 0,
                'default': resource('Balloon')['attachments']['lamps']['mode']
                if parent == 'marker/finish'
                else lamp['placement']['mode'],
            }
        )
    counters = {}
    for position in layout.pillars:
        parent = next((part_id(p) for p in layout.parts if position in p.pillars), None)
        if parent is None:
            # Compatibility for programmatic layouts: bind once at the original
            # position, never search other floors after the column moves.
            parent = next(
                (
                    key
                    for key, regions in solid_by_part.items()
                    if supported(box_at(position, ('Pillar',))[0], regions, surface_by_part.get(key))
                ),
                None,
            )
        if parent is None:
            raise ValueError(f'Pillar at {position}: no parent platform supports its capital')
        index = counters.get(parent, 0)
        counters[parent] = index + 1
        actors.append(
            {
                'id': f'{parent}/pillar/{index}',
                'role': 'pillar',
                'kinds': ('Pillar',),
                'anchor': position,
                'parent': parent,
                'turn': 0,
                'default': scenery_resource('pillar')[1]['placement']['mode'],
            }
        )
    for kind, sector, position, turn in layout.supports:
        parent = next(
            (
                part_id(p)
                for p in layout.parts
                for module, _, where, rotation in p.module_floors
                if where == position
                and rotation == turn
                and any(f.name == kind and f.support for f in MODULE_FLOORS[module])
            ),
            None,
        )
        if parent is None:
            raise ValueError(
                f'{kind} at {position}: no owning native module; attach it explicitly in the route'
            )
        actors.append(
            {
                'id': f'{parent}/support/{kind}',
                'role': 'module',
                'kinds': (kind,),
                'sector': sector,
                'anchor': position,
                'parent': parent,
                'turn': turn,
                'default': resource('FanTower')['attachments'].get(kind, {}).get('mode', 'locked'),
            }
        )
    actors.extend(authored(layout, parts))
    # Manifest numbering groups every lamp column before platform columns.
    actors.sort(key=lambda a: a['role'] != 'lamp')
    known = {a['id'] for a in actors}
    if set(settings) - known:
        raise ValueError(f'unknown scenery rule IDs: {sorted(set(settings) - known)}')
    for actor in actors:
        rule = policy(settings, actor['id'], actor.pop('default'), actor['parent'])
        parent = rule['parent']
        if actor['role'] != 'lamp' and parent not in parts:
            raise ValueError(f'{actor["id"]}: unknown parent {parent}')
        if 'position' in rule:
            from ..core.path import vector

            actor['anchor'] = list(vector(rule['position'], 'scenery position'))
        if 'yaw' in rule:
            if type(rule['yaw']) not in (int, float) or not math.isfinite(rule['yaw']):
                raise ValueError('scenery yaw must be a finite angle')
            actor['turn'] = rule['yaw'] % 360
        actor['parent'], actor['rule'] = parent, rule
        actor['regions'] = solid_by_part.get(parent, [])
        actor['surface_tris'] = surface_by_part.get(parent, [])
        actor['source'] = (
            parts[parent].origin.data() if parent in parts and parts[parent].origin else None
        )
    for i, position in enumerate(poles):
        actors.append(
            {
                'id': f'finish/pole/{i}',
                'role': 'pole',
                'kinds': ('Stick',),
                'anchor': position,
                'parent': 'finish/balloon',
                'turn': 0,
                'regions': [],
                'source': None,
                'rule': {
                    'mode': resource('Balloon')['attachments']['poles']['mode'],
                    'max_shift': 0.0,
                    'allow_brace': False,
                    'allow_omit': False,
                    'parent': 'finish/balloon',
                },
            }
        )
    return actors


def authored(layout, parts):
    """Place native scenery relative to the owning piece's exit frame.

    at is [along, right, up], measured from its V-bottom datum. A lantern
    keeps its complete column; a column must meet its parent's underside.
    """
    values = getattr(layout, 'resource_scenery', [])
    if not isinstance(values, list):
        raise ValueError('scenery.instances must be a list')
    descriptions, actors, seen = catalog(), [], set()
    for value in values:
        if (
            not isinstance(value, dict)
            or not {'id', 'resource', 'parent', 'at'} <= set(value)
            or set(value) - {'id', 'resource', 'parent', 'at', 'yaw'}
        ):
            raise ValueError('a scenery instance needs id, resource, parent and at')
        identifier, name, parent, offset = (value[k] for k in ('id', 'resource', 'parent', 'at'))
        if not isinstance(identifier, str) or not identifier or identifier in seen:
            raise ValueError('scenery instance IDs must be nonempty and unique')
        seen.add(identifier)
        spec = descriptions.get(name) if isinstance(name, str) else None
        if not spec or not spec.get('placement', {}).get('authorable'):
            raise ValueError(
                f'{name}: not an authorable scenery resource; finish poles use scenery.finish_poles'
            )
        if not isinstance(parent, str) or parent not in parts:
            raise ValueError(f'{identifier}: unknown parent {parent}')
        if (
            not isinstance(offset, list)
            or len(offset) != 3
            or any(
                isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v)
                for v in offset
            )
        ):
            raise ValueError(f'{identifier}: at needs finite [along, right, up] coordinates')
        yaw = value.get('yaw', 0)
        if type(yaw) not in (int, float) or not math.isfinite(yaw):
            raise ValueError('scenery yaw must be a finite angle')
        p, h, heading = parts[parent].end
        x, z = at(p, heading, offset[0], offset[1])
        actors.append(
            {
                'id': f'scenery/id/{identifier}',
                'role': spec['placement']['role'],
                'kinds': tuple(spec['attachments']['assembly']['parts']),
                'parent': parent,
                'anchor': [x, h + offset[2], z],
                'turn': yaw % 360,
                'default': spec['placement']['mode'],
            }
        )
    return actors


def bind_objects(layout, manifest):
    """Link author identities to native names, without changing game naming."""
    objects = manifest['scenes'][0]['objects']
    owners = mesh_owners(objects)
    parts = {part_id(p): p for p in layout.parts}
    for binding in layout.scenery_bindings:
        parent = parts.get(binding['parent'])
        names = []
        if parent:
            if parent.floors or parent.extras:
                sec = layout.sectors[parent.sector - 1]
                chunk_count = max(1, len(sec.floor_files))
                for chunk_idx in range(chunk_count):
                    names.append(f'A{parent.sector:02d}_Floor_{chunk_idx + 2:02d}')
            for module, _, position, _ in parent.module_floors:
                for floor in MODULE_FLOORS[module]:
                    if floor.support:
                        continue
                    names.extend(
                        o['name']
                        for o in objects
                        if object_mesh(o, owners) == f'{floor.name}.obj'
                        and o.get('transform', {}).get('position') == position
                    )
        binding['parent_objects'] = names
        binding['parent_positions'] = {
            o['name']: o.get('transform', {}).get('position', [0, 0, 0])
            for o in objects
            if o['name'] in names
        }
