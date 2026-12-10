"""The fall zones under a level: hidden boxes that make a ball touching one
fall off ("Ball Off"), each its own object, as the originals have a few
under their sections."""

from __future__ import annotations

import math
import json
import re
from pathlib import Path

from ..core.nmo import object_matrix as _object_matrix, place
from ..core.obj import Box, read_obj, subtract_box as subtract, write_box
from ..core.geometry import number
from ..core.project import mesh_owners, object_mesh
from ..game.measures import FALL_BOTTOM, FALL_MARGIN, FALL_STEP, FALL_TILE, FALL_TOP
from .departure import ball_keepout_boxes

Point3 = tuple[float, float, float]


def floor_points(objects: list[dict], out: Path) -> list[Point3]:
    """The corners of the manifest's floors and rails, placed in the world."""
    owners = mesh_owners(objects)
    points = []
    for obj in objects:
        if not any(group.startswith('Phys_') for group in obj['groups']):
            continue
        mesh = object_mesh(obj, owners)
        if not mesh:
            continue
        mat = _object_matrix(obj)
        for line in (out / mesh).read_text(encoding='utf-8').splitlines():
            if line.startswith('v '):
                x, y, z = (float(v) for v in line.split()[1:4])
                points.append(place(mat, (x, y, z)))
    return points


def _merge_tiles(
    tops: dict[tuple[int, int], float], tile_size: float, depth: float, swap_axes: bool
) -> list[Box]:
    runs: dict[tuple[int, int, float], list[int]] = {}
    ordered = {(j, i) if swap_axes else (i, j): top for (i, j), top in tops.items()}
    for b in sorted({b for _, b in ordered}):
        row = sorted(a for a, bb in ordered if bb == b)
        start = None
        for k, a in enumerate(row):
            if start is None:
                start = a
            ends = (
                k + 1 == len(row)
                or row[k + 1] != a + 1
                or ordered[(row[k + 1], b)] != ordered[(a, b)]
            )
            if ends:
                runs.setdefault((start, a, ordered[(a, b)]), []).append(b)
                start = None
    boxes = []
    for (a0, a1, top), rows in sorted(runs.items()):
        rows.sort()
        first = rows[0]
        for k, b in enumerate(rows):
            if k + 1 == len(rows) or rows[k + 1] != b + 1:
                if swap_axes:
                    boxes.append(
                        (
                            first * tile_size,
                            (b + 1) * tile_size,
                            top - depth,
                            top,
                            a0 * tile_size,
                            (a1 + 1) * tile_size,
                        )
                    )
                else:
                    boxes.append(
                        (
                            a0 * tile_size,
                            (a1 + 1) * tile_size,
                            top - depth,
                            top,
                            first * tile_size,
                            (b + 1) * tile_size,
                        )
                    )
                if k + 1 < len(rows):
                    first = rows[k + 1]
    return boxes


def fall_boxes(
    points: list[Point3],
    tile_size=FALL_TILE,
    clearance=FALL_TOP,
    depth=FALL_BOTTOM - FALL_TOP,
    quantum=FALL_STEP,
    margin=FALL_MARGIN,
) -> list[Box]:
    """Boxes FALL_TOP to FALL_BOTTOM below the lowest floor of each FALL_TILE
    square that has floors, and of the squares round those (as deep as the
    deepest of their neighbours), the squares at one depth joined; and one
    under all of them, FALL_MARGIN beyond, for a ball thrown further."""
    if not points:
        raise ValueError('no physical floor surfaces found for death zones')
    lows: dict[tuple[int, int], float] = {}
    for x, y, z in points:
        tile = (math.floor(x / tile_size), math.floor(z / tile_size))
        lows[tile] = min(lows.get(tile, math.inf), y)
    tops = {tile: math.floor((low - clearance) / quantum) * quantum for tile, low in lows.items()}
    for (i, j), top in list(tops.items()):
        for di in (-1, 0, 1):
            for dj in (-1, 0, 1):
                near = (i + di, j + dj)
                if near not in lows:
                    tops[near] = min(tops.get(near, math.inf), top)
    # Pick whichever axis-aligned sweep (X-then-Z vs Z-then-X) yields fewer boxes.
    boxes_x = _merge_tiles(tops, tile_size, depth, swap_axes=False)
    boxes_z = _merge_tiles(tops, tile_size, depth, swap_axes=True)
    boxes = boxes_z if len(boxes_z) < len(boxes_x) else boxes_x
    x0 = min(b[0] for b in boxes) - margin
    x1 = max(b[1] for b in boxes) + margin
    z0 = min(b[4] for b in boxes) - margin
    z1 = max(b[5] for b in boxes) + margin
    low = min(b[2] for b in boxes)
    boxes.append((x0, x1, low - depth, low, z0, z1))
    return boxes


def surface_cells(objects, out, tile):
    """Conservatively cover entire triangle footprints, not only vertices.
    This catches the middle of long rails and excludes decorative towers.
    Depth testing uses boxes, including the rotating ball's box. Four units
    of horizontal padding cover a radius-two ball's worst rotated AABB.
    """
    owners = mesh_owners(objects)
    lows = {}
    for obj in objects:
        if not any(
            g in obj['groups'] for g in ('Phys_Floors', 'Phys_FloorRails', 'Phys_FloorStopper')
        ):
            continue
        if re.search(r'(?:^|_)(?:Tower|Floor_Columns_Top)(?:_?\d+)?$', obj['name']):
            continue
        mesh = object_mesh(obj, owners)
        if not mesh:
            continue
        mat = _object_matrix(obj)
        for tri in read_obj(out / mesh):
            pts = [place(mat, p) for p in tri.points]
            x0, x1 = min(p[0] for p in pts) - 4, max(p[0] for p in pts) + 4
            z0, z1 = min(p[2] for p in pts) - 4, max(p[2] for p in pts) + 4
            low = min(p[1] for p in pts)
            ix0, ix1 = math.floor(x0 / tile), math.floor(x1 / tile)
            iz0, iz1 = math.floor(z0 / tile), math.floor(z1 / tile)
            if (ix1 - ix0 + 1) * (iz1 - iz0 + 1) > 200000:
                raise ValueError('death-zone footprint exceeds 200000 cells')
            for i in range(ix0, ix1 + 1):
                for j in range(iz0, iz1 + 1):
                    key = (i, j)
                    if key not in lows:
                        if len(lows) >= 200000:
                            raise ValueError('death-zone footprint exceeds 200000 cells')
                        lows[key] = low
                    elif low < lows[key]:
                        lows[key] = low
    return [((i + 0.5) * tile, y, (j + 0.5) * tile) for (i, j), y in lows.items()]


def _subtract_boxes(boxes: list[Box], keepouts: list[Box]) -> list[Box]:
    out = list(boxes)
    for keep in keepouts:
        out = [part for box in out for part in subtract(box, keep)]
    return out


def _apply_keepouts(boxes: list[Box], keepouts: list[dict]) -> list[Box]:
    """Validate authored recovery keepout volumes and subtract them from fall boxes."""
    out = list(boxes)
    for entry in keepouts:
        if (
            not isinstance(entry, dict)
            or not entry.get('reason')
            or set(entry) - {'box', 'reason'}
        ):
            raise ValueError('a death-zone keepout needs box and reason')
        if not isinstance(entry.get('box'), list) or len(entry['box']) != 6:
            raise ValueError('keepout box needs x0,x1,y0,y1,z0,z1')
        keep = tuple(number(v, 'keepout') for v in entry['box'])
        if any(keep[k] >= keep[k + 1] for k in (0, 2, 4)):
            raise ValueError('keepout bounds must increase')
        out = [part for box in out for part in subtract(box, keep)]
    return out


def write_fall_zones(
    objects: list[dict],
    out: Path,
    policy=None,
    *,
    layout=None,
    extra_boxes: list[Box] | None = None,
) -> list[str]:
    """Default legacy zones, surface-following zones with recovery volumes, or
    Phase 2B layered support + timing-budgeted inter-layer anti-skip zones.
    The audit lists exact invisible boxes in [x0,x1,y0,y1,z0,z1] order.
    """
    balloon_keepouts = ball_keepout_boxes(getattr(layout, 'balloon', None))
    use_layered = (
        isinstance(policy, dict)
        and (policy.get('mode') == 'layered' or bool(policy.get('layered')))
    ) or (policy is None and bool(getattr(layout, 'has_phase2b_vertical', False)))

    if use_layered:
        from .layered_falls import extract_support_layers, plan_layered_death_zones

        cfg = dict(policy or {})
        allowed_layered = {
            'mode',
            'layered',
            'tile',
            'clearance',
            'depth',
            'quantum',
            'margin',
            'keepouts',
            'min_layer_gap',
            'upper_ball_clearance',
            'lower_ball_clearance',
            'max_horiz_speed',
            'gravity_per_frame2',
            'safety_frames',
            'iterator_overhead_frames',
            'extra_box_count',
            'slab_order',
            'strict_budget',
        }
        extra_keys = set(cfg) - allowed_layered
        if extra_keys:
            raise ValueError(f'unknown layered death_zones policy options: {sorted(extra_keys)}')

        # Build compact under-level fall boxes from actual rollable support layers
        # (strictly excluding Phys_FloorStopper!).
        layers, _ = extract_support_layers(objects, out)
        tile = number(cfg.get('tile', FALL_TILE), 'death zone tile')
        clearance = number(cfg.get('clearance', FALL_TOP), 'death zone clearance')
        depth = number(cfg.get('depth', FALL_BOTTOM - FALL_TOP), 'death zone depth')
        quantum = number(cfg.get('quantum', FALL_STEP), 'death zone quantum')
        margin = number(cfg.get('margin', FALL_MARGIN), 'death zone margin')
        support_pts: list[Point3] = []
        for lyr in layers:
            for px in (lyr.x0, lyr.x1):
                for pz in (lyr.z0, lyr.z1):
                    support_pts.append((px, lyr.y_min, pz))
        under_boxes = fall_boxes(
            support_pts if support_pts else floor_points(objects, out),
            tile,
            clearance,
            depth,
            quantum,
            margin,
        )
        under_boxes = _apply_keepouts(under_boxes, cfg.get('keepouts', []))
        under_boxes = _subtract_boxes(under_boxes, balloon_keepouts)

        report = plan_layered_death_zones(
            objects,
            out,
            layout=layout,
            policy=cfg,
            under_boxes=under_boxes,
        )
        boxes = list(report['boxes'])
        if extra_boxes:
            boxes.extend(extra_boxes)
        meshes = []
        for index, box in enumerate(boxes, start=1):
            meshes.append(f'depth{index}.obj')
            write_box(out / meshes[-1], box)
        (out / 'death_zones.json').write_text(
            json.dumps({'policy': cfg or {'mode': 'layered'}, **report, 'boxes': boxes}, indent=2) + '\n',
            encoding='utf-8',
        )
        return meshes

    if policy is None:
        cells = surface_cells(objects, out, FALL_TILE)
        boxes = fall_boxes(cells if cells else floor_points(objects, out))
        boxes = _subtract_boxes(boxes, balloon_keepouts)
    else:
        if not isinstance(policy, dict) or set(policy) - {
            'tile',
            'clearance',
            'depth',
            'quantum',
            'margin',
            'keepouts',
        }:
            raise ValueError('unknown death_zones policy options')
        defaults = {'tile': 25, 'clearance': 18, 'depth': 35, 'quantum': 5, 'margin': 60}
        opts = {k: number(policy.get(k, v), f'death zone {k}') for k, v in defaults.items()}
        if (
            not 10 <= opts['tile'] <= 200
            or not 8 <= opts['clearance'] <= 100
            or not 5 <= opts['depth'] <= 100
            or not 1 <= opts['quantum'] <= 30
            or not 10 <= opts['margin'] <= 200
        ):
            raise ValueError('death-zone dimensions outside supported bounds')
        boxes = fall_boxes(
            surface_cells(objects, out, opts['tile']),
            opts['tile'],
            opts['clearance'],
            opts['depth'],
            opts['quantum'],
            opts['margin'],
        )
        boxes = _apply_keepouts(boxes, policy.get('keepouts', []))
        boxes = _subtract_boxes(boxes, balloon_keepouts)
    if extra_boxes:
        boxes = list(boxes) + list(extra_boxes)
    meshes = []
    for index, box in enumerate(boxes, start=1):
        meshes.append(f'depth{index}.obj')
        write_box(out / meshes[-1], box)
    (out / 'death_zones.json').write_text(
        json.dumps({'policy': 'legacy' if policy is None else policy, 'boxes': boxes}, indent=2)
        + '\n'
    , encoding='utf-8')
    return meshes
