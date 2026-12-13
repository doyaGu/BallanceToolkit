"""Check declared ports in world space, including translated docking positions."""

import re
from collections import Counter
from math import dist, hypot

from ..core.geometry import number, vector
from ..core.space import bounds, sweep_hit
from ..core.surface import cross, dot, interpolate, sub


def _names(value):
    names = [value] if isinstance(value, str) else value
    if not isinstance(names, list) or not names or not all(isinstance(n, str) and n for n in names):
        raise ValueError('Expected an object name or nonempty list of names')
    return names


def _edge_intervals(obj, start, unit, length, eps):
    for tri in obj.triangles:
        a, b, c = tri.points
        if cross(sub(b, a), sub(c, a))[1] <= 1e-10:
            continue
        for p, q in ((a, b), (b, c), (c, a)):
            v, w = sub(p, start), sub(q, start)
            t, u = dot(v, unit), dot(w, unit)
            if max(t, u) <= 0 or min(t, u) >= length:
                continue
            if max(hypot(*cross(v, unit)), hypot(*cross(w, unit))) <= eps:
                yield (1 if t < u else -1, max(0, min(t, u)), min(length, max(t, u)))


def _gaps(intervals, sign, length, eps):
    cursor = 0
    for lo, hi in sorted((lo, hi) for side, lo, hi in intervals if side == sign):
        if lo > cursor + eps:
            yield cursor, lo
        cursor = max(cursor, hi)
    if length > cursor + eps:
        yield cursor, length


def _joint(objects, joint, eps):
    if not isinstance(joint, dict) or set(joint) - {
        'id',
        'left',
        'right',
        'start',
        'end',
        'positions',
    }:
        raise ValueError('Joint accepts id, left, right, start, end and positions')
    start, end = (vector(joint.get(k), k) for k in ('start', 'end'))
    length = dist(start, end)
    if length <= eps or hypot(start[0] - end[0], start[2] - end[2]) <= eps:
        raise ValueError('Joint must have nonzero horizontal width')
    unit = tuple(v / length for v in sub(end, start))
    sides = [_names(joint.get(k)) for k in ('left', 'right')]
    positions = joint.get('positions', {})
    if not isinstance(positions, dict) or set(positions) - set(sides[0] + sides[1]):
        raise ValueError('Dock positions must name members of this joint')
    spans = []
    for names in sides:
        edges = []
        for name in names:
            if name not in objects:
                raise ValueError(f'Unknown joint object {name!r}')
            obj = objects[name]
            offset = sub(vector(positions.get(name, obj.at)), obj.at)
            edges.extend(_edge_intervals(obj, sub(start, offset), unit, length, eps))
        spans.append(edges)

    # Top faces on opposite sides of a contact line traverse it in opposite directions.
    def missing(sign):
        return [
            (side, lo, hi)
            for side, edges, direction in zip(('left', 'right'), spans, (sign, -sign))
            for lo, hi in _gaps(edges, direction, length, eps)
        ]

    best = min((missing(1), missing(-1)), key=lambda gaps: sum(b - a for _, a, b in gaps))
    return [
        dict(
            kind='open_joint',
            side=side,
            gap=b - a,
            start=interpolate(start, end, a / length),
            end=interpolate(start, end, b / length),
        )
        for side, a, b in best
    ]


def _walking_surface(obj):
    # Tower housings and retaining walls also use Phys_Floors. Do not infer
    # walkability from that group alone. Custom materials can be declared explicitly.
    if re.fullmatch(r'A[0-9]+_(?:Block|Wall)_[0-9]+(?:_Part[0-9]+)?', obj.name):
        return False
    for t in obj.triangles:
        if not (t.material or '').startswith(('Floor_Top', 'Floor_Trafo', 'Floor_Wood')):
            continue
        a, b, c = t.points
        if cross(sub(b, a), sub(c, a))[1] > 1e-10:
            return True
    return False


def _face(t):
    return (t.material, tuple(t.points), tuple(t.uvs or ()))


def _layers(objects, props, findings):
    views = {}
    for name, obj in objects.items():
        base, sep, index = name.rpartition('_View')
        if sep and index.isdigit() and base in objects and not objects[base].visible:
            views.setdefault(base, []).append(obj)
    required = {p['name']: p for p in props if p.get('shadow') == 'layered'}
    count = 0
    for name in sorted(set(views) | set(required)):
        original = objects.get(name)
        parts = views.get(name, [])
        if not original or original.visible or not any('Shadow' in o.groups for o in parts):
            findings.append(dict(kind='missing_layered_views', object=name))
            continue
        expected = Counter(_face(t) for t in original.triangles)
        actual = Counter(_face(t) for p in parts for t in p.triangles)
        if expected != actual:
            findings.append(
                dict(
                    kind='changed_surface',
                    object=name,
                    missing=sum((expected - actual).values()),
                    extra=sum((actual - expected).values()),
                )
            )
        else:
            count += sum(expected.values())
        for part in parts:
            if not part.visible or 'Phys_Floors' in part.groups:
                findings.append(dict(kind='invalid_display_layer', object=part.name))
            if name in required:
                materials = required[name].get('shadow_materials')
                for t in part.triangles:
                    a, b, c = t.points
                    receives = (materials is None or t.material in materials) and cross(
                        sub(b, a), sub(c, a)
                    )[1] > 1e-10
                    if receives != ('Shadow' in part.groups):
                        findings.append(
                            dict(kind='incorrect_receiver_layer', object=part.name, at=a)
                        )
                        break
    return len(views), count


def _sweep(objects, spec):
    """Sweep one translated object's world AABB against explicit keep-out objects."""
    if not isinstance(spec, dict) or set(spec) - {'target', 'to', 'avoid', 'clearance'}:
        raise ValueError('A sweep accepts target, to, avoid and clearance')
    target = spec.get('target')
    if not isinstance(target, str) or target not in objects:
        raise ValueError(f'Unknown moving object {target!r}')
    moving = objects[target]
    end = vector(spec.get('to'), 'to')
    gap = number(spec.get('clearance', 0), 'clearance')
    if gap < 0:
        raise ValueError('Sweep clearance must be nonnegative')

    def box(obj):
        if not obj.triangles:
            raise ValueError(f'Empty mesh: {obj.name}')
        return bounds([p for tri in obj.triangles for p in tri.points])

    hull = box(moving)
    for name in _names(spec.get('avoid')):
        if name == target or name not in objects:
            raise ValueError(f'Invalid obstacle {name!r}')
        obstacle = box(objects[name])
        expanded = tuple(obstacle[i] - hull[i ^ 1] + moving.at[i // 2] for i in range(6))
        hit = sweep_hit(moving.at, end, expanded, gap)
        if hit is not None:
            yield dict(
                kind='swept_bounds_contact',
                target=target,
                obstacle=name,
                at=hit,
                scope='Conservative translated bounding boxes, including contact',
            )


def inspect_surfaces(scene, spec=None, *, props=()):
    """Check visible walking surfaces by default, including unannotated packed levels."""
    if spec is None:
        spec = {}
    if not isinstance(spec, dict) or set(spec) - {
        'tolerance',
        'joints',
        'receivers',
        'solids',
        'sweeps',
    }:
        raise ValueError('surface_checks accepts tolerance, joints, receivers, solids and sweeps')
    objects = {}
    duplicates = set()
    for obj in scene:
        if obj.name in objects:
            duplicates.add(obj.name)
        objects[obj.name] = obj
    for name in duplicates:
        del objects[name]
    eps = number(spec.get('tolerance', 0.0001), 'tolerance')
    if not 0 < eps <= 0.1:
        raise ValueError('Joint tolerance must be positive and <= 0.1')
    findings = []
    sweeps = spec.get('sweeps', [])
    if not isinstance(sweeps, list):
        raise ValueError('sweeps must be an array')
    for sweep in sweeps:
        findings.extend(_sweep(objects, sweep))
    joints = spec.get('joints', [])
    if not isinstance(joints, list):
        raise ValueError('joints must be an array')
    for i, joint in enumerate(joints):
        for gap in _joint(objects, joint, eps):
            findings.append(dict(joint=joint.get('id', i), **gap))
    receivers = [
        obj
        for obj in scene
        if obj.visible and 'Phys_Floors' in obj.groups and _walking_surface(obj)
    ]
    if 'receivers' in spec:
        receivers = []
        for name in _names(spec['receivers']) if spec['receivers'] != [] else []:
            if name not in objects:
                raise ValueError(f'Unknown or ambiguous receiver {name!r}')
            receivers.append(objects[name])
    explicit = {r.name for r in receivers} if 'receivers' in spec else set()
    for prop in props:
        if prop.get('shadow') == 'deck':
            explicit.add(prop['name'])
            name = prop['name']
            if name not in objects:
                findings.append(dict(kind='missing_deck', object=name))
            elif objects[name] not in receivers:
                receivers.append(objects[name])
    layers, matched = _layers(objects, props, findings)
    for obj in receivers:
        if not obj.visible or 'Shadow' not in obj.groups or not obj.triangles:
            findings.append(
                dict(
                    kind='missing_receiver',
                    object=obj.name,
                    at=obj.at,
                    severity='error' if obj.name in explicit else 'warning',
                )
            )
    solids = spec.get('solids', [])
    for name in _names(solids) if solids != [] else []:
        if name not in objects:
            raise ValueError(f'Unknown or ambiguous solid {name!r}')
        edges, faces = Counter(), Counter()
        for tri in objects[name].triangles:
            a, b, c = tri.points
            faces[tuple(sorted((a, b, c)))] += 1
            for p, q in ((a, b), (b, c), (c, a)):
                edges[tuple(sorted((p, q)))] += 1
        bad = [e for e, n in edges.items() if n != 2]
        repeated = sum(n - 1 for n in faces.values())
        if bad or repeated or not faces:
            findings.append(
                dict(
                    kind='invalid_solid',
                    object=name,
                    duplicate_faces=repeated,
                    nonmanifold_edges=len(bad),
                    examples=bad[:3],
                )
            )
    return dict(
        status=(
            'failed'
            if any(f.get('severity') != 'warning' for f in findings)
            else 'review'
            if findings
            else 'passed'
        ),
        joints=len(joints),
        sweeps=len(sweeps),
        receivers=len(receivers),
        solids=len(solids),
        tolerance=eps,
        findings=findings,
        layered_objects=layers,
        triangles_matched=matched,
    )
