"""Writing a laid-out route as a level: the folder `nmo patch apply
--project <out>/manifest.json` turns into a level file."""

from __future__ import annotations

import json
import sys
from pathlib import Path

from ..core.obj import Mesh
from ..core import project
from ..game.materials import load_presets
from ..kit.railings import railing
from . import scenery
from . import attachments, motions
from .props import prepare as prepare_props
from .motion_stops import prepare as prepare_motion_stops
from .spaces import route_space, SCENERY_MARGIN
from .falls import write_fall_zones
from .assets import Assets, MissingMesh
from .clashes import clashes
from .layout import Layout, Sector
from .manifest import build_manifest, level_object


SHADOW_PAD = 2.5
SHADOW_VERTICAL_GAP = 2.5
SHADOW_HEIGHT_BAND = 8.0
SHADOW_BALL_HEIGHT = 4.0  # Ball diameter (wmax.y - y_surface in TT Simple Shadow)


def _mesh_bbox(mesh: Mesh) -> tuple[float, float, float, float, float, float] | None:
    if not mesh.corners:
        return None
    xs: list[float] = []
    ys: list[float] = []
    zs: list[float] = []
    for point_line, _, _ in mesh.corners:
        _, x, y, z = point_line.split()
        xs.append(float(x))
        ys.append(float(y))
        zs.append(float(z))
    return (min(xs), max(xs), min(ys), max(ys), min(zs), max(zs))


def _xz_overlap(
    a: tuple[float, float, float, float, float, float],
    b: tuple[float, float, float, float, float, float],
    pad: float = SHADOW_PAD,
) -> bool:
    return (min(a[1], b[1]) - max(a[0], b[0]) > -pad) and (
        min(a[5], b[5]) - max(a[4], b[4]) > -pad
    )


def _vertical_overlap(
    a: tuple[float, float, float, float, float, float],
    b: tuple[float, float, float, float, float, float],
) -> bool:
    return _xz_overlap(a, b) and (
        abs(a[3] - b[3]) > SHADOW_VERTICAL_GAP or abs(a[2] - b[2]) > SHADOW_VERTICAL_GAP
    )


def _aabb_shadow_hazard(
    a: tuple[float, float, float, float, float, float],
    b: tuple[float, float, float, float, float, float],
) -> bool:
    """True if overlapping chunks let a ball on the lower bleed shadow upward onto the higher."""
    if not _xz_overlap(a, b):
        return False
    if a[3] > b[3] + SHADOW_VERTICAL_GAP and a[2] <= b[3] + SHADOW_BALL_HEIGHT:
        return True
    if b[3] > a[3] + SHADOW_VERTICAL_GAP and b[2] <= a[3] + SHADOW_BALL_HEIGHT:
        return True
    return False


def _union_bbox(
    a: tuple[float, float, float, float, float, float],
    b: tuple[float, float, float, float, float, float],
) -> tuple[float, float, float, float, float, float]:
    return (
        min(a[0], b[0]),
        max(a[1], b[1]),
        min(a[2], b[2]),
        max(a[3], b[3]),
        min(a[4], b[4]),
        max(a[5], b[5]),
    )


def split_sector_floors(sector: Sector) -> list[Mesh]:
    """Partition a sector's floors into shadow-safe non-vertically-overlapping chunks.

    Virtools TT Simple Shadow / TT RealShadowMapping test each Shadow entity's
    world AABB and project planar XZ UVs onto every vertex of its mesh. Keeping
    vertically overlapping or elevation-separated fragments in distinct meshes
    prevents ball shadows from bleeding onto upper/lower decks.
    """
    fragments: list[tuple[object, tuple[float, float, float, float, float, float]]] = []
    for floors in sector.floors:
        probe = Mesh()
        floors.build(probe)
        bb = _mesh_bbox(probe)
        if bb is not None:
            fragments.append((('floors', floors), bb))
    for extra in sector.extras:
        function, (x, z), *rest = extra
        probe = Mesh()
        function(probe, x, z, *rest)
        bb = _mesh_bbox(probe)
        if bb is not None:
            fragments.append((('extra', extra), bb))

    if not fragments:
        return [Mesh()]

    # Fast path: if all fragments share a compact vertical band and have zero
    # vertical XZ overlap, keep a single sector<N>.obj mesh.
    any_vertical_overlap = any(
        _vertical_overlap(fragments[i][1], fragments[j][1])
        for i in range(len(fragments))
        for j in range(i + 1, len(fragments))
    )

    all_y_top = [bb[3] for _, bb in fragments]
    all_y_bot = [bb[2] for _, bb in fragments]
    if (
        not any_vertical_overlap
        and (max(all_y_top) - min(all_y_top)) <= SHADOW_HEIGHT_BAND
        and (max(all_y_bot) - min(all_y_bot)) <= SHADOW_HEIGHT_BAND
    ):
        mesh = Mesh()
        for kind, item in (frag[0] for frag in fragments):
            if kind == 'floors':
                item.build(mesh)
            else:
                fn, (x, z), *rest = item
                fn(mesh, x, z, *rest)
        return [mesh]

    # Greedy shadow-safe packing: keep fragments together only if they never
    # overlap vertically in XZ and stay within tight top & bottom height bands so
    # a tall ramp can never drag an upper deck's fmin.y below a lower deck.
    chunks: list[tuple[list[tuple[object, tuple[float, float, float, float, float, float]]], tuple[float, float, float, float, float, float]]] = []
    for frag in fragments:
        _, fbb = frag
        placed = False
        for idx, (items, cbb) in enumerate(chunks):
            if any(_vertical_overlap(fbb, mbb) for _, mbb in items):
                continue
            cand_top_lo = min(min(mbb[3] for _, mbb in items), fbb[3])
            cand_top_hi = max(max(mbb[3] for _, mbb in items), fbb[3])
            cand_bot_lo = min(min(mbb[2] for _, mbb in items), fbb[2])
            cand_bot_hi = max(max(mbb[2] for _, mbb in items), fbb[2])
            if (cand_top_hi - cand_top_lo) > SHADOW_HEIGHT_BAND or (cand_bot_hi - cand_bot_lo) > SHADOW_HEIGHT_BAND:
                continue
            cand_bb = _union_bbox(cbb, fbb)
            if any(
                _aabb_shadow_hazard(cand_bb, obb)
                and not _aabb_shadow_hazard(cbb, obb)
                and not _aabb_shadow_hazard(fbb, obb)
                for oidx, (_, obb) in enumerate(chunks)
                if oidx != idx
            ):
                continue
            items.append(frag)
            chunks[idx] = (items, cand_bb)
            placed = True
            break
        if not placed:
            chunks.append(([frag], fbb))

    meshes: list[Mesh] = []
    for items, _ in chunks:
        mesh = Mesh()
        for kind, item in (frag[0] for frag in items):
            if kind == 'floors':
                item.build(mesh)
            else:
                fn, (x, z), *rest = item
                fn(mesh, x, z, *rest)
        meshes.append(mesh)
    return meshes


def write_sector(sector: Sector, index: int, out: Path) -> None:
    """The sector's floors, split into shadow-safe non-overlapping chunks as
    sector<N>.obj (plus sector<N>_02.obj, ... when vertically overlapping),
    its rails as rails<N>.obj and its railings as railings<N>.obj."""
    floor_meshes = split_sector_floors(sector)
    sector.floor_files = []
    for chunk_idx, mesh in enumerate(floor_meshes, start=1):
        fname = f'sector{index}.obj' if chunk_idx == 1 else f'sector{index}_{chunk_idx:02d}.obj'
        mesh.write(out / fname)
        sector.floor_files.append(fname)
    if sector.rails.runs:
        sector.rails.write(out / f'rails{index}.obj')
    if sector.decoration.count:
        sector.decoration.write(out / f'ribs{index}.obj')
    if sector.railings:
        mesh = Mesh()
        for path in sector.railings:
            railing(mesh, path)
        mesh.write(out / f'railings{index}.obj')


def build(
    route: dict | Path,
    out: Path,
    elements: Path | None,
    name: str,
    *,
    incremental: bool = False,
    game=None,
    nmo=None,
) -> int:
    """Build in isolation and publish a complete generation, retaining history."""
    try:
        route_dir = route.resolve().parent if isinstance(route, Path) else None
        request = {'source_file': str(route.resolve())} if isinstance(route, Path) else route
        with project.generation(out, request) as staged:
            if isinstance(route, Path):
                route = json.loads(route.read_text(encoding='utf-8'))
            if not isinstance(route, dict):
                raise ValueError('route must be a JSON object')
            _build(
                route,
                staged,
                elements,
                name,
                previous=out if incremental else None,
                game=game,
                nmo=nmo,
                route_dir=route_dir,
            )
    except MissingMesh as error:
        print(error, file=sys.stderr)
        return 2
    print(out / 'manifest.json')
    return 0


def _build(
    route: dict,
    out: Path,
    elements: Path | None,
    name: str,
    *,
    previous: Path | None = None,
    game=None,
    nmo=None,
    route_dir: Path | None = None,
) -> int:
    """Lays route out and writes it to out: manifest.json, the OBJ meshes it
    names, and route_points.json.  With elements (a folder of the game's
    meshes, from ballance_level_elements.py) the level uses them and stands
    the scenery; without, boxes stand in.  Returns an exit status."""
    out.mkdir(parents=True, exist_ok=True)
    layout = Layout(route)
    from .gameplay import compile_contracts

    gameplay = compile_contracts(route, layout)
    from ..game.resources import resource

    if layout.last_ball not in resource('Balloon')['needs_ball']:
        # Every original level turns the ball back to wood before the
        # balloon; none lets a paper or stone ball reach its bridge.
        layout.warn(
            f'the ball reaches the balloon as {layout.last_ball.lower()}; '
            'the original levels always turn it back to wood first'
        )
    for message in layout.warnings:
        print(f'warning: {message}', file=sys.stderr)
    kinds = sorted(
        {kind for kind, _, _ in layout.elements} | {kind for kind, _, _, _ in layout.modules}
    )
    assets = Assets(
        out, kinds, [kind for kind, _, _, _ in layout.modules + layout.module_floors], elements
    )
    prepare_motion_stops(layout, assets)
    towers = scenery.towers(layout) if assets.game else []
    decoration = route.get('scenery', {})
    if not isinstance(decoration, dict) or set(decoration) - {
        'finish_poles',
        'omit_supports',
        'rules',
        'instances',
    }:
        raise ValueError('scenery accepts finish_poles, omit_supports, rules and instances')
    layout.resource_scenery = decoration.get('instances', [])
    # Validate author references even when a stand-in build cannot draw scenery.
    attachments.authored(layout, {attachments.part_id(p): p for p in layout.parts})
    if layout.resource_scenery and not assets.game:
        layout.warn('scenery resource instances need --elements; placement checks skipped')
    rules = decoration.get('rules', {})
    if not isinstance(rules, dict) or any(
        not isinstance(k, str) or not isinstance(v, dict) for k, v in rules.items()
    ):
        raise ValueError('scenery rules must map accessory IDs to rule objects')
    if rules and not assets.game:
        layout.warn('scenery placement rules need --elements; attachment checks skipped')
    omitted = decoration.get('omit_supports', [])
    if not isinstance(omitted, list) or any(not isinstance(kind, str) for kind in omitted):
        raise ValueError('omit_supports needs a list of module support kinds')
    unknown = set(omitted) - {kind for kind, _, _, _ in layout.supports}
    if unknown:
        raise ValueError(f'unknown module support kinds: {sorted(unknown)}')
    sticks = scenery.sticks(layout, decoration.get('finish_poles')) if assets.game else []
    placements = [
        {
            'kind': kind,
            'from': position,
            'to': None,
            'action': 'omitted by design',
            'reason': 'scenery.omit_supports',
        }
        for kind, _, position, _ in layout.supports
        if kind in omitted
    ]
    layout.supports = [s for s in layout.supports if s[0] not in omitted]
    if assets.game:
        towers, layout.pillars, sticks, fitted = scenery.fit(layout, assets, towers, sticks, rules)
        placements.extend(fitted)
    (out / 'scenery_placement.json').write_text(
        json.dumps(placements, indent=2) + '\n', encoding='utf-8'
    )
    from .incremental import write as write_sectors

    write_sectors(layout, route, out, elements, previous, write_sector)
    presets = load_presets()
    built_props = prepare_props(route, layout, out, presets, assets=assets, route_dir=route_dir)
    if built_props:
        project.write_json(out / 'props.json', {'schema_version': 1, 'props': built_props})
    manifest = build_manifest(presets, assets, layout, name, towers, sticks, props=built_props)
    attachments.bind_objects(layout, manifest)
    from .resources import describe as describe_resources

    project.write_json(out / 'resources.json', describe_resources(layout, assets, manifest))
    project.write_json(
        out / 'spatial_constraints.json',
        {
            'schema_version': 1,
            'native_assets': assets.game,
            'margin': SCENERY_MARGIN,
            'occupancy': route_space(layout).data(),
            'passages': layout.passages,
            'attachments': layout.scenery_bindings,
            'mechanisms': motions.describe(layout),
            'scope': 'Rail and ball sweeps, authored floor and landing corridors, '
            'native finish motion, scenery assemblies '
            'and attachment contacts. '
            'Native mechanism sweeps and force fields use measured recipes. '
            'Bounds are conservative; unsupported mechanisms and camera '
            'envelopes remain unmodeled.',
        },
    )
    # Touching one of these boxes is what makes the ball fall off ("Ball
    # Off"); the original fall zones are hidden.
    objects = manifest['scenes'][0]['objects']
    for index, mesh in enumerate(write_fall_zones(objects, out, route.get('death_zones')), start=1):
        objects.append(
            level_object(f'Quader{index:02d}', mesh, [0, 0, 0], ['DepthTestCubes'], visible=False)
        )
    conflicts = clashes(layout, assets)
    for message in conflicts:
        print(f'warning: {message}', file=sys.stderr)
    (out / 'manifest.json').write_text(json.dumps(manifest, indent=2) + '\n', encoding='utf-8')
    (out / 'route_points.json').write_text(json.dumps(layout.points) + '\n', encoding='utf-8')
    (out / 'route_sectors.json').write_text(
        json.dumps(layout.sector_starts) + '\n', encoding='utf-8'
    )
    (out / 'route_plan.txt').write_text(layout.plan(), encoding='utf-8')
    (out / 'source_map.json').write_text(
        json.dumps(layout.source_map(), indent=2) + '\n', encoding='utf-8'
    )
    project.write_json(out / 'connections.json', layout.connection_report())
    project.write_json(out / 'gameplay_contracts.json', gameplay)
    if assets.game:
        from ..view.scene import load_project
        from ..verify.scenery import check

        findings = check(load_project(out, hidden=True), layout, layout.scenery_bindings)
        if findings:
            first = findings[0]
            raise ValueError(
                f'exported scenery failed {first.get("rule", first["kind"])}: '
                f'{first["object"]} ({len(findings)} findings)'
            )
    from .dynamics import generate

    generate(layout, out, game, nmo)
    project.record(out, route, layout.warnings + conflicts, assets.game)
    return 0
