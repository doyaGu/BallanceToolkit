"""Writing a laid-out route as a level: the folder `nmo patch apply
--project <out>/manifest.json` turns into a level file."""

from __future__ import annotations

import json
import sys
from pathlib import Path

from ..core.obj import MAX_MESH_VERTICES, Mesh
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
    """Partition a sector's floors into shadow-safe, vertex-bounded chunks.

    Virtools TT Simple Shadow / TT RealShadowMapping test each Shadow entity's
    world AABB and project planar XZ UVs onto every vertex of its mesh. Keeping
    vertically overlapping or elevation-separated fragments in distinct meshes
    (splitting multi-piece Floors grids per Piece and checking AABB bleed
    order-independently against all fragments) prevents ball shadows from
    bleeding onto upper/lower decks while respecting the 65,535-vertex CKMesh cap.
    """
    # Each fragment: (spec, bbox, vertex_count)
    fragments: list[tuple[tuple, tuple[float, float, float, float, float, float], int]] = []
    for floors in sector.floors:
        pieces = getattr(floors, 'pieces', None)
        if pieces and len(pieces) > 1:
            for piece in pieces:
                probe = Mesh()
                floors.build(probe, pieces=[piece])
                bb = _mesh_bbox(probe)
                if bb is not None:
                    fragments.append((('floor_piece', (floors, piece)), bb, probe.count))
        else:
            probe = Mesh()
            floors.build(probe)
            bb = _mesh_bbox(probe)
            if bb is not None:
                fragments.append((('floors', floors), bb, probe.count))
    for extra in sector.extras:
        function, (x, z), *rest = extra
        probe = Mesh()
        function(probe, x, z, *rest)
        bb = _mesh_bbox(probe)
        if bb is not None:
            fragments.append((('extra', extra), bb, probe.count))

    if not fragments:
        return [Mesh()]

    # Build a 2D spatial grid index (cell = 20u) for fast XZ neighbor lookups.
    cell_size = 20.0
    grid: dict[tuple[int, int], list[int]] = {}
    for fi, (_, bb, _) in enumerate(fragments):
        ix0 = int((bb[0] - SHADOW_PAD) // cell_size)
        ix1 = int((bb[1] + SHADOW_PAD) // cell_size)
        iz0 = int((bb[4] - SHADOW_PAD) // cell_size)
        iz1 = int((bb[5] + SHADOW_PAD) // cell_size)
        for ix in range(ix0, ix1 + 1):
            for iz in range(iz0, iz1 + 1):
                grid.setdefault((ix, iz), []).append(fi)

    def _near_indices(bb: tuple[float, float, float, float, float, float]) -> set[int]:
        ix0 = int((bb[0] - SHADOW_PAD) // cell_size)
        ix1 = int((bb[1] + SHADOW_PAD) // cell_size)
        iz0 = int((bb[4] - SHADOW_PAD) // cell_size)
        iz1 = int((bb[5] + SHADOW_PAD) // cell_size)
        out_set: set[int] = set()
        for ix in range(ix0, ix1 + 1):
            for iz in range(iz0, iz1 + 1):
                out_set.update(grid.get((ix, iz), ()))
        return out_set

    def _emit_items(items: list[tuple]) -> Mesh:
        mesh = Mesh()
        for kind, item in items:
            if kind == 'floors':
                item.build(mesh)
            elif kind == 'floor_piece':
                floors_obj, piece_obj = item
                floors_obj.build(mesh, pieces=[piece_obj])
            else:
                fn, (x, z), *rest = item
                fn(mesh, x, z, *rest)
        return mesh

    # Fast path: compact vertical band, under 65k vertex cap, and zero vertical XZ overlap.
    all_y_top = [bb[3] for _, bb, _ in fragments]
    all_y_bot = [bb[2] for _, bb, _ in fragments]
    total_verts = sum(vc for _, _, vc in fragments)
    if (
        total_verts <= MAX_MESH_VERTICES
        and (max(all_y_top) - min(all_y_top)) <= SHADOW_HEIGHT_BAND
        and (max(all_y_bot) - min(all_y_bot)) <= SHADOW_HEIGHT_BAND
    ):
        any_vertical_overlap = False
        for i, (_, bi, _) in enumerate(fragments):
            for j in _near_indices(bi):
                if j > i and _vertical_overlap(bi, fragments[j][1]):
                    any_vertical_overlap = True
                    break
            if any_vertical_overlap:
                break
        if not any_vertical_overlap:
            return [_emit_items([spec for spec, _, _ in fragments])]

    # Order-independent shadow-safe packing:
    # Each chunk caches (frag_indices, bb, top_lo, top_hi, bot_lo, bot_hi, est_verts).
    chunks: list[list] = []
    chunk_of: dict[int, int] = {}
    for fi, (_spec, fbb, fverts) in enumerate(fragments):
        placed = False
        for idx, ch in enumerate(chunks):
            c_indices, cbb, top_lo, top_hi, bot_lo, bot_hi, cverts = ch
            if cverts + fverts > MAX_MESH_VERTICES:
                continue
            ntop_lo, ntop_hi = min(top_lo, fbb[3]), max(top_hi, fbb[3])
            nbot_lo, nbot_hi = min(bot_lo, fbb[2]), max(bot_hi, fbb[2])
            if (ntop_hi - ntop_lo) > SHADOW_HEIGHT_BAND or (nbot_hi - nbot_lo) > SHADOW_HEIGHT_BAND:
                continue
            if any(_vertical_overlap(fbb, fragments[mi][1]) for mi in c_indices):
                continue
            cand_bb = _union_bbox(cbb, fbb)
            # Check against BOTH other formed chunks AND all remaining unplaced fragments
            # overlapping cand_bb in XZ so packing order cannot introduce upward shadow bleed.
            hazard = False
            checked_chunks: set[int] = {idx}
            for oidx, och in enumerate(chunks):
                if oidx == idx:
                    continue
                obb = och[1]
                if (
                    _aabb_shadow_hazard(cand_bb, obb)
                    and not _aabb_shadow_hazard(cbb, obb)
                    and not _aabb_shadow_hazard(fbb, obb)
                ):
                    hazard = True
                    break
                checked_chunks.add(oidx)
            if not hazard:
                for ofi in _near_indices(cand_bb):
                    if ofi == fi or chunk_of.get(ofi) in checked_chunks:
                        continue
                    obb = fragments[ofi][1]
                    if (
                        _aabb_shadow_hazard(cand_bb, obb)
                        and not _aabb_shadow_hazard(cbb, obb)
                        and not _aabb_shadow_hazard(fbb, obb)
                    ):
                        hazard = True
                        break
            if hazard:
                continue
            c_indices.append(fi)
            ch[1] = cand_bb
            ch[2], ch[3], ch[4], ch[5] = ntop_lo, ntop_hi, nbot_lo, nbot_hi
            ch[6] = cverts + fverts
            chunk_of[fi] = idx
            placed = True
            break
        if not placed:
            chunk_of[fi] = len(chunks)
            chunks.append([[fi], fbb, fbb[3], fbb[3], fbb[2], fbb[2], fverts])

    return [_emit_items([fragments[i][0] for i in ch[0]]) for ch in chunks]


def _write_chunked(
    meshes: list[Mesh], stem: str, index: int, out: Path, max_vertices: int = MAX_MESH_VERTICES
) -> list[str]:
    """Write meshes guaranteed <= max_vertices as <stem><N>.obj, <stem><N>_02.obj, ..."""
    split_all: list[Mesh] = []
    for mesh in meshes:
        split_all.extend(mesh.split(max_vertices))
    files: list[str] = []
    for chunk_idx, chunk in enumerate(split_all, start=1):
        fname = f'{stem}{index}.obj' if chunk_idx == 1 else f'{stem}{index}_{chunk_idx:02d}.obj'
        chunk.write(out / fname)
        files.append(fname)
    return files


def write_sector(sector: Sector, index: int, out: Path) -> None:
    """The sector's floors, rails, ribs, and railings, chunked to avoid vertical
    shadow overlap and respect CKMesh's 16-bit (65,535) vertex limit."""
    sector.floor_files = _write_chunked(split_sector_floors(sector), 'sector', index, out)
    sector.rail_files = []
    sector.rib_files = []
    sector.railing_files = []
    if sector.rails.runs:
        sector.rail_files = _write_chunked([sector.rails.build_mesh()], 'rails', index, out)
    if sector.decoration.count:
        sector.rib_files = _write_chunked([sector.decoration], 'ribs', index, out)
    if sector.railings:
        mesh = Mesh()
        for path in sector.railings:
            railing(mesh, path)
        sector.railing_files = _write_chunked([mesh], 'railings', index, out)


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

    if len(layout.sectors) < 2:
        layout.warn(
            'level has 0 checkpoints (only 1 sector); original Ballance needs at least '
            'one checkpoint for the ESC pause menu to work'
        )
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
