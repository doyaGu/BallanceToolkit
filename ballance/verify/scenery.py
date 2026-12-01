"""Validate exported placements with the same spatial rules as the builder.

Attachment checks use final object transforms and parent mesh surfaces, not
just the placement journal's claim that a column was kept or moved.
"""

from __future__ import annotations

import math

from ..core.space import Space, Volume, bounds, overlap
from ..game.measures import CLASH_HEADROOM
from ..route.spaces import route_space, SCENERY_MARGIN
from ..route.attachments import supported, surface_contact, symmetric

SCENERY = ('Tower_', 'Floor_Columns_', 'Stick_', 'Support_Scenery')


def _inset(box, eps=1e-3):
    out = []
    for k in (0, 2, 4):
        lo, hi = box[k], box[k + 1]
        if hi - lo > 2 * eps:
            out.extend((lo + eps, hi - eps))
        else:
            out.extend((lo, hi))
    return tuple(out)


def _contact(box, binding, objects):
    if not supported(box, binding['regions']):
        return False
    triangles = [
        t for name in binding['parent_objects'] if name in objects for t in objects[name].triangles
    ]
    return bool(triangles) and surface_contact(box, triangles)


def _tower_hits_floor(tower_box, floor_objs) -> bool:
    """Check physical Tower bounds against actual exported floor triangles + headroom."""
    tb = _inset(tower_box)
    for obj, obj_bb in floor_objs:
        if not overlap(tb, obj_bb):
            continue
        for tri in obj.triangles:
            tbb = bounds(tri.points)
            expanded = (tbb[0], tbb[1], tbb[2], tbb[3] + CLASH_HEADROOM, tbb[4], tbb[5])
            if overlap(tb, _inset(expanded)):
                return True
    return False


def check(scene, layout, bindings=None):
    space = route_space(layout)
    found = []
    objects = {obj.name: obj for obj in scene}
    registered = {name for b in bindings or [] for name in b['objects']}
    for obj in scene:
        if (
            not (
                obj.name in registered
                or obj.name.startswith(SCENERY)
                or '_FanTower_Pillar_' in obj.name
            )
            or not obj.triangles
        ):
            continue
        boxes = (
            [bounds(t.points) for t in obj.triangles]
            if obj.name == 'Support_Scenery'
            else [bounds([p for t in obj.triangles for p in t.points])]
        )
        seen = set()
        for contact in space.query(boxes, margin=SCENERY_MARGIN if bindings is not None else 0):
            if contact['owner'] not in seen:
                found.append({'object': obj.name, **contact})
                seen.add(contact['owner'])
    if bindings is None:
        return found
    occupied, assemblies = Space(), []
    floor_objs = []
    for obj in scene:
        if (
            'Phys_Floors' in obj.groups
            and obj.triangles
            and obj.name not in registered
            and not obj.name.startswith(SCENERY)
            and '_FanTower_Pillar_' not in obj.name
        ):
            obb = bounds([p for t in obj.triangles for p in t.points])
            floor_objs.append((obj, (obb[0], obb[1], obb[2], obb[3] + CLASH_HEADROOM, obb[4], obb[5])))
    for binding in bindings:

        def problem(reason):
            found.append(
                {
                    'object': ', '.join(binding['objects']) or binding['id'],
                    'kind': 'attachment',
                    'rule': reason,
                    'owner': binding['parent'],
                    'entity_id': binding['id'],
                    'source': binding['source'],
                    'where': binding['position'] or binding['anchor'],
                    'sector': binding.get('sector', 0),
                    'piece': 'scenery',
                    'branch': None,
                }
            )

        if binding['position'] is None:
            if not binding['rule']['allow_omit']:
                problem('omission was not permitted')
            continue
        names = binding['objects']
        if not names or any(name not in objects or not objects[name].triangles for name in names):
            problem('missing assembly object or mesh')
            continue
        members = [objects[name] for name in names]
        position = members[0].at
        if binding['role'] == 'lamp':
            from ..route.scenery import on_floor
            from ..game.measures import TOWER_HALF

            tower_obj = next((m for m in members if m.name.startswith('Tower_')), members[0])
            tower_box = bounds([p for t in tower_obj.triangles for p in t.points])
            if on_floor(layout, position[0], position[2], TOWER_HALF, position[1]) or _tower_hits_floor(
                tower_box, floor_objs
            ):
                problem('lamp over floor')
        if any(math.dist(obj.at, position) > 1e-4 for obj in members):
            problem('lamp and supporting column no longer share their attachment frame')
        rule, anchor = binding['rule'], binding['anchor']
        if rule['mode'] == 'locked' and math.dist(position, anchor) > 1e-4:
            problem('locked placement moved')
        if (
            abs(position[1] - anchor[1]) > 1e-4
            or math.dist((position[0], position[2]), (anchor[0], anchor[2]))
            > rule['max_shift'] + 1e-4
        ):
            problem('placement exceeds its allowed movement')
        if binding['role'] in ('pillar', 'module'):
            parents = binding['parent_objects']
            if not parents or any(name not in objects for name in parents):
                problem('owning platform or module is missing')
            elif any(
                math.dist(objects[name].at, expected) > 1e-4
                for name, expected in binding['parent_positions'].items()
            ):
                problem('parent moved away from its attachment frame')
            box = bounds([p for t in members[0].triangles for p in t.points])
            brace = binding['brace']
            if brace:
                if not rule['allow_brace']:
                    problem('side brace was not permitted')
                original = tuple(v + anchor[k // 2] - position[k // 2] for k, v in enumerate(box))
                if not _contact(original, binding, objects):
                    problem('brace anchor has no contact with its owning platform')
                mesh = objects.get('Support_Scenery')
                faces = mesh.triangles[slice(*brace['faces'])] if mesh else []
                vertices = [p for t in faces for p in t.points]
                if not vertices or any(
                    not any(math.dist(p, q) <= 0.51 for p in vertices)
                    for q in [brace['anchor'], *brace['ends']]
                ):
                    problem('brace does not reach its recorded attachment points')
                if any(
                    abs(brace['ends'][0][k] - (box[2 * k] + box[2 * k + 1]) / 2) > 0.02
                    for k in (0, 2)
                ):
                    problem('column moved away from the brace')
            elif binding['role'] == 'pillar' or rule['mode'] == 'attached':
                if not _contact(box, binding, objects):
                    problem('capital has no contact with its owning platform')
        boxes = [bounds([p for t in obj.triangles for p in t.points]) for obj in members]
        if binding['brace'] and 'Support_Scenery' in objects:
            boxes += [
                bounds(t.points)
                for t in objects['Support_Scenery'].triangles[slice(*binding['brace']['faces'])]
            ]
        assemblies.append((binding, boxes))
        for box in boxes:
            occupied.add(Volume(binding['id'], 'scenery separation', box))
    for binding, boxes in assemblies:
        for contact in occupied.query(boxes, ignore=(binding['id'],)):
            found.append(
                {
                    'object': ', '.join(binding['objects']),
                    'sector': binding.get('sector', 0),
                    'piece': 'scenery',
                    'branch': None,
                    'entity_id': binding['id'],
                    **contact,
                }
            )
    poles = [
        objects[b['objects'][0]].at
        for b in bindings
        if b['role'] == 'pole' and b['objects'] and b['objects'][0] in objects
    ]
    balloon = (
        (objects['PE_Balloon_01'].at, layout.balloon[1])
        if 'PE_Balloon_01' in objects
        else layout.balloon
    )
    if len([b for b in bindings if b['role'] == 'pole']) == 2 and not symmetric(poles, balloon):
        found.append(
            {
                'object': 'finish poles',
                'sector': len(layout.sectors),
                'piece': 'finish',
                'branch': None,
                'kind': 'attachment',
                'rule': 'finish pair is not symmetric about the balloon',
                'where': layout.balloon[0],
            }
        )
    return found
