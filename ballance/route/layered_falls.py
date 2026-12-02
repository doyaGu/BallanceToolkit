"""Phase 2B layered support surface analysis and timing-budgeted inter-layer
`DepthTestCubes` synthesis.

Unlike legacy `surface_cells()` (which collapses every XZ cell to a single
lowest Y and includes non-support `Phys_FloorStopper` geometry), this module:
  1. Extracts owner-tagged rollable support layers from upward-facing
     `Phys_Floors` triangles and `Phys_FloorRails` (strictly excluding
     `Phys_FloorStopper`, vertical walls, undersides, and decorative towers).
  2. Extracts guard barriers (solid walls/blocks/railings) and unifies all
     legal transition corridors (`passages`, `vertical_corridors`, sloped
     transitions, and authored keepouts).
  3. Evaluates EVERY adjacent playable layer pair `(upper, lower)` across ALL
     vertical separations (no `[12, 16)` blind gap) and emits an explicit
     compiler decision: `enclosed_by_walls`, `legal_transition_only`,
     `intercepted_by_death_slab`, or `rejected`.
  4. Pads inter-layer death slabs horizontally by ballistic horizontal launch
     reach (`max_horiz_speed * t_fall + BALL_ROTATED_PAD`), subtracts ONLY
     intersecting legal corridors, and enforces `evaluate_death_slab_timing`
     against the FINAL packed `DepthTestCubes` count `M` (`delay: 1` retail
     `Group Iterator` polling budget).
"""

from __future__ import annotations

import math
import re
from dataclasses import dataclass
from pathlib import Path
from typing import Any

from ..core.nmo import compose_matrix, place
from ..core.obj import Box, read_obj
from ..core.project import mesh_owners, object_mesh
from ..game.measures import BALL_RADIUS
from ..verify.death_zone_timing import (
    DEFAULT_GRAVITY_PER_FRAME2,
    DEFAULT_ITERATOR_OVERHEAD_FRAMES,
    DEFAULT_MAX_HORIZ_SPEED_PER_FRAME,
    DEFAULT_SAFETY_FRAMES,
    evaluate_death_slab_timing,
)

# Worst-case rotated radius-2 ball half-AABB: 2 * sqrt(3) = 3.464u -> 4.0u conservative pad.
BALL_ROTATED_HALF = BALL_RADIUS * math.sqrt(3.0)
BALL_ROTATED_PAD = 4.0
DEFAULT_MIN_LAYER_GAP = 6.0
DEFAULT_UPPER_BALL_CLEARANCE = 2.5
DEFAULT_LOWER_BALL_CLEARANCE = 6.5
DEFAULT_LAYER_MERGE_BAND = 2.5

_DECORATIVE_RE = re.compile(r'(?:^|_)(?:Tower|Floor_Columns_Top)(?:_?\d+)?$')
_SECTOR_GROUP_RE = re.compile(r'^Sector_(\d+)$')
_SECTOR_NAME_RE = re.compile(r'^A(\d+)_')


@dataclass(frozen=True)
class SupportLayer:
    layer_id: str
    owner: str
    sector: int | None
    y_min: float
    y_max: float
    y_surface: float
    x0: float
    x1: float
    z0: float
    z1: float
    is_rail: bool
    triangle_count: int

    def to_dict(self) -> dict[str, Any]:
        return {
            'layer_id': self.layer_id,
            'owner': self.owner,
            'sector': self.sector,
            'y_min': round(self.y_min, 4),
            'y_max': round(self.y_max, 4),
            'y_surface': round(self.y_surface, 4),
            'bounds_xz': [round(self.x0, 4), round(self.x1, 4), round(self.z0, 4), round(self.z1, 4)],
            'is_rail': self.is_rail,
            'triangle_count': self.triangle_count,
        }


def _object_matrix(obj: dict) -> list[float]:
    transform = obj.get('transform', {})
    return compose_matrix(
        transform.get('position', [0.0, 0.0, 0.0]),
        transform.get('rotation_euler_deg', [0.0, 0.0, 0.0]),
        transform.get('scale', [1.0, 1.0, 1.0]),
    )


def _object_sector(obj: dict) -> int | None:
    for g in obj.get('groups', ()):
        m = _SECTOR_GROUP_RE.match(g)
        if m:
            return int(m.group(1))
    m = _SECTOR_NAME_RE.match(obj.get('name', ''))
    return int(m.group(1)) if m else None


def _tri_normal_y(pts: list[tuple[float, float, float]]) -> float:
    a, b, c = pts[0], pts[1], pts[2]
    ux, uy, uz = b[0] - a[0], b[1] - a[1], b[2] - a[2]
    vx, vy, vz = c[0] - a[0], c[1] - a[1], c[2] - a[2]
    nx = uy * vz - uz * vy
    ny = uz * vx - ux * vz
    nz = ux * vy - uy * vx
    mag = math.sqrt(nx * nx + ny * ny + nz * nz)
    return (ny / mag) if mag > 1e-12 else 0.0


def _is_barrier_object(obj: dict) -> bool:
    name = obj.get('name', '')
    mesh_name = ''
    m = obj.get('mesh')
    if isinstance(m, dict):
        mesh_name = str(m.get('obj', ''))
    return (
        'blocks' in mesh_name.lower()
        or 'railings' in mesh_name.lower()
        or 'block' in name.lower()
        or 'railing' in name.lower()
        or 'wall' in name.lower()
    )


def extract_support_layers(
    objects: list[dict],
    out: Path,
    *,
    merge_band: float = DEFAULT_LAYER_MERGE_BAND,
) -> tuple[list[SupportLayer], list[Box]]:
    """Extract distinct owner-tagged rollable support layers and solid guard
    barriers from manifest objects.

    Strictly excludes `Phys_FloorStopper`, decorative towers, vertical walls,
    and undersides from rollable support layers.
    """
    owners = mesh_owners(objects)
    layers: list[SupportLayer] = []
    barriers: list[Box] = []

    for obj in objects:
        groups = set(obj.get('groups', ()))
        name = obj.get('name', '')
        # Explicitly exclude Phys_FloorStopper (box stoppers are NOT playable ball supports).
        has_floor = 'Phys_Floors' in groups
        has_rail = 'Phys_FloorRails' in groups
        if not (has_floor or has_rail):
            continue
        if _DECORATIVE_RE.search(name):
            continue
        mesh = object_mesh(obj, owners)
        if not mesh:
            continue
        mesh_path = out / mesh
        if not mesh_path.is_file():
            continue
        mat = _object_matrix(obj)
        sector = _object_sector(obj)
        barrier_obj = _is_barrier_object(obj)

        up_tris: list[tuple[float, float, float, float, float, float, float]] = []
        for tri in read_obj(mesh_path):
            pts = [place(mat, p) for p in tri.points]
            x0 = min(p[0] for p in pts)
            x1 = max(p[0] for p in pts)
            y0 = min(p[1] for p in pts)
            y1 = max(p[1] for p in pts)
            z0 = min(p[2] for p in pts)
            z1 = max(p[2] for p in pts)
            ny = _tri_normal_y(pts)

            if barrier_obj:
                barriers.append((x0, x1, y0, y1, z0, z1))
                continue

            if has_rail and not has_floor:
                up_tris.append((x0, x1, y0, y1, z0, z1, (y0 + y1) / 2.0))
            elif ny > 0.25:
                # Upward-facing rollable surface triangle.
                up_tris.append((x0, x1, y0, y1, z0, z1, sum(p[1] for p in pts) / 3.0))
            elif abs(ny) <= 0.25 and (y1 - y0) >= 1.5:
                # Vertical wall face on a Phys_Floors object (could be a room wall or tall parapet).
                barriers.append((x0, x1, y0, y1, z0, z1))

        if not up_tris:
            continue

        # Cluster upward triangles within this object by elevation bands so even a
        # multi-elevation mesh keeps distinct layers separated instead of collapsing to min(y).
        up_tris.sort(key=lambda t: t[6])
        clusters: list[list[tuple[float, float, float, float, float, float, float]]] = []
        for item in up_tris:
            if not clusters or (item[6] - clusters[-1][-1][6]) > merge_band:
                clusters.append([item])
            else:
                clusters[-1].append(item)

        for cidx, cluster in enumerate(clusters):
            y_min = min(t[2] for t in cluster)
            y_max = max(t[3] for t in cluster)
            ys_sorted = sorted(t[6] for t in cluster)
            y_surf = ys_sorted[len(ys_sorted) // 2]
            x0 = min(t[0] for t in cluster)
            x1 = max(t[1] for t in cluster)
            z0 = min(t[4] for t in cluster)
            z1 = max(t[5] for t in cluster)
            lid = f'{name}@y={y_surf:.1f}' if len(clusters) == 1 else f'{name}#{cidx}@y={y_surf:.1f}'
            layers.append(
                SupportLayer(
                    layer_id=lid,
                    owner=name,
                    sector=sector,
                    y_min=y_min,
                    y_max=y_max,
                    y_surface=y_surf,
                    x0=x0,
                    x1=x1,
                    z0=z0,
                    z1=z1,
                    is_rail=(has_rail and not has_floor),
                    triangle_count=len(cluster),
                )
            )

    # Merge adjacent objects on the exact same elevation band if desired? No — keeping
    # owner-tagged SupportLayers preserves exact entity attribution in diagnostics!
    return layers, barriers


def collect_legal_corridors(
    layout: Any | None,
    policy: dict[str, Any] | None = None,
) -> list[dict[str, Any]]:
    """Unify all legal transition corridors (authored/auto passages, vertical
    primitives, continuous sloped transitions, and authored keepouts) into
    exact 3D keepout boxes."""
    corridors: list[dict[str, Any]] = []
    if layout is not None:
        # Track owners that already registered an authoritative vertical_corridor so
        # we never subtract 3 slightly-different concentric boxes for the same piece
        # (which would fragment inter-layer slabs into thin picture-frame slivers!).
        vc_owners: set[str] = set()
        # 1. Vertical primitives (fan_shaft, drop_shaft, helix, switchback) — authoritative
        for vc in getattr(layout, 'vertical_corridors', ()):
            bx = tuple(float(v) for v in vc['box'])
            owner = vc.get('owner')
            if owner:
                vc_owners.add(str(owner))
            corridors.append(
                {
                    'id': str(vc['id']),
                    'kind': str(vc['kind']),
                    'owner': owner,
                    'box': bx,
                }
            )
        # 2. Explicit author passages (skip auto-passages already represented by vertical_corridors)
        for p in getattr(layout, 'passages', ()):
            owner = p.get('owner')
            if owner and str(owner) in vc_owners:
                continue
            pts = p.get('points', ())
            if not pts:
                continue
            hw = float(p.get('half_width', 0.0))
            rad = float(p.get('landing_radius', 0.0))
            pad = max(hw, rad) + BALL_ROTATED_PAD
            xs = [float(pt[0]) for pt in pts]
            ys = [float(pt[1]) for pt in pts]
            zs = [float(pt[2]) for pt in pts]
            corridors.append(
                {
                    'id': f'passage:{p["id"]}',
                    'kind': p.get('kind', 'passage'),
                    'owner': owner,
                    'box': (
                        min(xs) - pad,
                        max(xs) + pad,
                        min(ys) - BALL_ROTATED_HALF - 1.0,
                        max(ys) + BALL_ROTATED_HALF + 1.0,
                        min(zs) - pad,
                        max(zs) + pad,
                    ),
                }
            )
        # 3. Continuous sloped/vertical pieces along main & branches not already in vertical_corridors
        for seg in getattr(layout, 'main_segments', ()):
            if seg['entity_id'] in vc_owners:
                continue
            sp, ep = seg['start_pos'], seg['end_pos']
            if abs(float(sp[1]) - float(ep[1])) > 0.5 or seg['what'] in (
                'fall',
                'jump',
                'spiral',
                'P_Modul_03',
                'fan',
                'tower',
                'log',
                'trough',
            ):
                pad = max(float(seg.get('width', 5.0)) / 2.0, BALL_RADIUS) + BALL_ROTATED_PAD
                corridors.append(
                    {
                        'id': f'seg:{seg["entity_id"]}',
                        'kind': f'sloped:{seg["what"]}',
                        'owner': seg['entity_id'],
                        'box': (
                            min(sp[0], ep[0]) - pad,
                            max(sp[0], ep[0]) + pad,
                            min(sp[1], ep[1]) - 1.5,
                            max(sp[1], ep[1]) + 2.0 * BALL_RADIUS + 2.0,
                            min(sp[2], ep[2]) - pad,
                            max(sp[2], ep[2]) + pad,
                        ),
                    }
                )
        for br in getattr(layout, 'branch_records', ()):
            for seg in br.get('pieces', ()):
                if seg['entity_id'] in vc_owners:
                    continue
                sp, ep = seg['start_pos'], seg['end_pos']
                if abs(float(sp[1]) - float(ep[1])) > 0.5 or seg['what'] in (
                    'fall',
                    'jump',
                    'spiral',
                    'P_Modul_03',
                    'fan',
                    'tower',
                ):
                    pad = max(float(seg.get('width', 5.0)) / 2.0, BALL_RADIUS) + BALL_ROTATED_PAD
                    corridors.append(
                        {
                            'id': f'branch:{br["branch_id"]}:{seg["entity_id"]}',
                            'kind': f'sloped:{seg["what"]}',
                            'owner': seg['entity_id'],
                            'box': (
                                min(sp[0], ep[0]) - pad,
                                max(sp[0], ep[0]) + pad,
                                min(sp[1], ep[1]) - 1.5,
                                max(sp[1], ep[1]) + 2.0 * BALL_RADIUS + 2.0,
                                min(sp[2], ep[2]) - pad,
                                max(sp[2], ep[2]) + pad,
                            ),
                        }
                    )

    if isinstance(policy, dict):
        for idx, entry in enumerate(policy.get('keepouts', ())):
            bx = tuple(float(v) for v in entry['box'])
            corridors.append(
                {
                    'id': f'keepout:{idx}',
                    'kind': 'authored_keepout',
                    'owner': entry.get('reason', 'keepout'),
                    'box': bx,
                }
            )
    return corridors


def _xz_overlap_box(a: tuple[float, float, float, float], b: tuple[float, float, float, float]) -> bool:
    return min(a[1], b[1]) > max(a[0], b[0]) + 1e-4 and min(a[3], b[3]) > max(a[2], b[2]) + 1e-4


def _box_intersects(a: Box, b: Box) -> bool:
    return (
        min(a[1], b[1]) > max(a[0], b[0]) + 1e-4
        and min(a[3], b[3]) > max(a[2], b[2]) + 1e-4
        and min(a[5], b[5]) > max(a[4], b[4]) + 1e-4
    )


def _point_blocked_by_barrier(
    px: float,
    pz: float,
    floor_y: float,
    barriers: list[Box],
    *,
    tol_xz: float = 2.6,
    min_guard_height: float = BALL_RADIUS + 0.5,
) -> bool:
    """True if a solid wall/block/railing stands at `(px, pz)` rising at least
    `min_guard_height` above `floor_y` (preventing a ball from rolling over the edge)."""
    for bx0, bx1, by0, by1, bz0, bz1 in barriers:
        if (
            bx0 - tol_xz <= px <= bx1 + tol_xz
            and bz0 - tol_xz <= pz <= bz1 + tol_xz
            and by0 <= floor_y + 1.5
            and by1 >= floor_y + min_guard_height
        ):
            return True
    return False


def _upper_enclosed_against_lower(
    upper: SupportLayer,
    lower: SupportLayer,
    barriers: list[Box],
    reach_xz: float,
    same_deck_neighbors: list[SupportLayer],
) -> bool:
    """Check whether EVERY perimeter sample of `upper` that could ballistically
    launch onto `lower` is either joined to an adjacent same-elevation floor OR
    blocked by a guard barrier taller than BALL_RADIUS."""
    if not barriers and not same_deck_neighbors:
        return False
    # Sample perimeter edges of upper's XZ rectangle every 2.0u.
    step = 2.0
    samples: list[tuple[float, float, float, float]] = []
    # (px, pz, out_dx, out_dz)
    nx = max(2, math.ceil((upper.x1 - upper.x0) / step))
    nz = max(2, math.ceil((upper.z1 - upper.z0) / step))
    for i in range(nx + 1):
        x = upper.x0 + (upper.x1 - upper.x0) * i / nx
        samples.append((x, upper.z0, 0.0, -1.0))
        samples.append((x, upper.z1, 0.0, 1.0))
    for j in range(nz + 1):
        z = upper.z0 + (upper.z1 - upper.z0) * j / nz
        samples.append((upper.x0, z, -1.0, 0.0))
        samples.append((upper.x1, z, 1.0, 0.0))

    exposed_checked = 0
    for px, pz, odx, odz in samples:
        # Check whether launching outward from (px, pz) can reach lower's XZ footprint.
        can_reach_lower = (
            lower.x0 - reach_xz <= px <= lower.x1 + reach_xz
            and lower.z0 - reach_xz <= pz <= lower.z1 + reach_xz
        )
        if not can_reach_lower:
            continue
        # If another same-elevation support floor continues directly outside this edge, it's not an open cliff.
        out_x, out_z = px + odx * 1.5, pz + odz * 1.5
        continued = any(
            nb.x0 - 0.5 <= out_x <= nb.x1 + 0.5 and nb.z0 - 0.5 <= out_z <= nb.z1 + 0.5
            for nb in same_deck_neighbors
        )
        if continued:
            continue
        exposed_checked += 1
        if not _point_blocked_by_barrier(px, pz, upper.y_surface, barriers):
            return False
    return exposed_checked > 0


def _merge_boxes_coplanar(boxes: list[Box], tol: float = 0.25) -> list[Box]:
    """Losslessly coalesce coplanar slabs without ever expanding into carved keepouts:
    merges only when two boxes share exact Z span (adjacent/overlapping X),
    exact X span (adjacent/overlapping Z), or one is completely contained in the other."""
    if len(boxes) <= 1:
        return list(boxes)
    merged = list(boxes)
    changed = True
    while changed:
        changed = False
        nxt: list[Box] = []
        used = [False] * len(merged)
        for i in range(len(merged)):
            if used[i]:
                continue
            cur = merged[i]
            used[i] = True
            for j in range(i + 1, len(merged)):
                if used[j]:
                    continue
                other = merged[j]
                same_y = abs(cur[2] - other[2]) <= tol and abs(cur[3] - other[3]) <= tol
                if not same_y:
                    continue
                a_contains_b = (
                    cur[0] <= other[0] + tol
                    and cur[1] >= other[1] - tol
                    and cur[4] <= other[4] + tol
                    and cur[5] >= other[5] - tol
                )
                b_contains_a = (
                    other[0] <= cur[0] + tol
                    and other[1] >= cur[1] - tol
                    and other[4] <= cur[4] + tol
                    and other[5] >= cur[5] - tol
                )
                same_z_adj_x = (
                    abs(cur[4] - other[4]) <= tol
                    and abs(cur[5] - other[5]) <= tol
                    and min(cur[1], other[1]) >= max(cur[0], other[0]) - tol
                )
                same_x_adj_z = (
                    abs(cur[0] - other[0]) <= tol
                    and abs(cur[1] - other[1]) <= tol
                    and min(cur[5], other[5]) >= max(cur[4], other[4]) - tol
                )
                if a_contains_b or b_contains_a or same_z_adj_x or same_x_adj_z:
                    cur = (
                        min(cur[0], other[0]),
                        max(cur[1], other[1]),
                        min(cur[2], other[2]),
                        max(cur[3], other[3]),
                        min(cur[4], other[4]),
                        max(cur[5], other[5]),
                    )
                    used[j] = True
                    changed = True
            nxt.append(cur)
        merged = nxt
    return merged


def plan_layered_death_zones(
    objects: list[dict],
    out: Path,
    *,
    layout: Any | None = None,
    policy: dict[str, Any] | None = None,
    under_boxes: list[Box] | None = None,
) -> dict[str, Any]:
    """Compute layered support intervals, per-pair inter-layer anti-skip
    decisions, ballistic horizontal reach pads, legal corridor subtractions,
    and retail `Group Iterator` (`delay: 1`) timing-budget verification against
    the FINAL packed `DepthTestCubes` count `M`."""
    from .falls import subtract

    cfg = dict(policy or {})
    min_layer_gap = float(cfg.get('min_layer_gap', DEFAULT_MIN_LAYER_GAP))
    upper_clearance = float(cfg.get('upper_ball_clearance', DEFAULT_UPPER_BALL_CLEARANCE))
    lower_clearance = float(cfg.get('lower_ball_clearance', DEFAULT_LOWER_BALL_CLEARANCE))
    max_horiz_speed = float(cfg.get('max_horiz_speed', DEFAULT_MAX_HORIZ_SPEED_PER_FRAME))
    g = float(cfg.get('gravity_per_frame2', DEFAULT_GRAVITY_PER_FRAME2))
    safety_frames = int(cfg.get('safety_frames', DEFAULT_SAFETY_FRAMES))
    iter_overhead = int(cfg.get('iterator_overhead_frames', DEFAULT_ITERATOR_OVERHEAD_FRAMES))
    extra_box_count = int(cfg.get('extra_box_count', 0))
    slab_order = str(cfg.get('slab_order', 'first'))
    if slab_order not in ('first', 'last'):
        raise ValueError(f'layered death_zones slab_order must be "first" or "last", got {slab_order!r}')
    strict_budget = bool(cfg.get('strict_budget', True))

    layers, barriers = extract_support_layers(objects, out)
    corridors = collect_legal_corridors(layout, cfg)

    # Sort layers top-down for deterministic pairwise analysis, and group layers into
    # elevation decks (within DEFAULT_LAYER_MERGE_BAND) so shadow-chunked fragments of
    # the same deck do not explode DepthTestCubes box count M with duplicate slabs.
    # Layers whose entire 3D envelope lies inside a registered continuous ramp/helix/
    # switchback corridor are kept separate so descending ramp chunks do not pollute
    # flat upper/lower deck elevations.
    continuous_corridors = [
        c
        for c in corridors
        if c['kind'] in ('helix', 'switchback') or str(c['kind']).startswith('sloped:')
    ]

    def _inside_continuous_corridor(lyr: SupportLayer) -> bool:
        if not continuous_corridors:
            return False
        lbox: Box = (lyr.x0, lyr.x1, lyr.y_min, lyr.y_max, lyr.z0, lyr.z1)
        rem = [lbox]
        for cc in continuous_corridors:
            rem = [part for b in rem for part in subtract(b, cc['box'])]
        return not rem

    layers_sorted = sorted(layers, key=lambda lyr: (-lyr.y_surface, lyr.owner, lyr.layer_id))
    decks: list[list[SupportLayer]] = []
    for lyr in layers_sorted:
        if _inside_continuous_corridor(lyr):
            continue
        if not decks or abs(lyr.y_surface - decks[-1][0].y_surface) > DEFAULT_LAYER_MERGE_BAND:
            decks.append([lyr])
        else:
            decks[-1].append(lyr)

    pair_decisions: list[dict[str, Any]] = []
    inter_slabs: list[Box] = []
    # Track upper decks that already have a complete ballistic-cone inter-layer curtain
    # directly beneath them: any ball leaving deck `ui` outside a registered corridor
    # MUST traverse that curtain before reaching any deeper deck `li > ui + 1`.
    full_cone_shielded: set[int] = set()

    for ui, upper_deck in enumerate(decks):
        u_y_surf = sum(l.y_surface for l in upper_deck) / len(upper_deck)
        # Clamp deck vertical envelope within +/- 0.8u of its representative surface when
        # a shadow chunk also contains a few corridor-boundary ramp triangles (which are
        # carved out by corridor keepouts below).
        u_y_min = max(min(l.y_min for l in upper_deck), min(l.y_surface for l in upper_deck) - 0.8)
        u_x0 = min(l.x0 for l in upper_deck)
        u_x1 = max(l.x1 for l in upper_deck)
        u_z0 = min(l.z0 for l in upper_deck)
        u_z1 = max(l.z1 for l in upper_deck)
        u_owners = sorted({l.owner for l in upper_deck})

        for li in range(ui + 1, len(decks)):
            lower_deck = decks[li]
            l_y_surf = sum(l.y_surface for l in lower_deck) / len(lower_deck)
            l_y_max = min(max(l.y_max for l in lower_deck), max(l.y_surface for l in lower_deck) + 0.8)
            gap = u_y_surf - l_y_surf
            if gap < min_layer_gap - 1e-6:
                continue

            l_x0 = min(l.x0 for l in lower_deck)
            l_x1 = max(l.x1 for l in lower_deck)
            l_z0 = min(l.z0 for l in lower_deck)
            l_z1 = max(l.z1 for l in lower_deck)
            l_owners = sorted({l.owner for l in lower_deck})

            # Ballistic reach from upper deck down to lower deck's surface.
            t_fall_lower = math.sqrt(2.0 * max(0.5, gap) / g)
            reach_lower = max_horiz_speed * t_fall_lower + BALL_ROTATED_PAD
            upper_reach_xz = (
                u_x0 - reach_lower,
                u_x1 + reach_lower,
                u_z0 - reach_lower,
                u_z1 + reach_lower,
            )
            lower_xz = (l_x0, l_x1, l_z0, l_z1)
            if not _xz_overlap_box(upper_reach_xz, lower_xz):
                continue

            ox0, ox1 = max(upper_reach_xz[0], lower_xz[0]), min(upper_reach_xz[1], lower_xz[1])
            oz0, oz1 = max(upper_reach_xz[2], lower_xz[2]), min(upper_reach_xz[3], lower_xz[3])

            # If a complete ballistic-cone curtain already exists immediately below deck `ui`,
            # every illegal trajectory leaving `ui` is already intercepted before reaching `li`.
            if ui in full_cone_shielded:
                continue

            # Synthetic deck-level envelopes for perimeter wall & slab checks, retaining
            # exact owner lists for diagnostics.
            upper_env = SupportLayer(
                layer_id=f'deck_{ui}@y={u_y_surf:.1f}',
                owner=','.join(u_owners),
                sector=upper_deck[0].sector,
                y_min=u_y_min,
                y_max=max(l.y_max for l in upper_deck),
                y_surface=u_y_surf,
                x0=u_x0,
                x1=u_x1,
                z0=u_z0,
                z1=u_z1,
                is_rail=all(l.is_rail for l in upper_deck),
                triangle_count=sum(l.triangle_count for l in upper_deck),
            )
            lower_env = SupportLayer(
                layer_id=f'deck_{li}@y={l_y_surf:.1f}',
                owner=','.join(l_owners),
                sector=lower_deck[0].sector,
                y_min=min(l.y_min for l in lower_deck),
                y_max=l_y_max,
                y_surface=l_y_surf,
                x0=l_x0,
                x1=l_x1,
                z0=l_z0,
                z1=l_z1,
                is_rail=all(l.is_rail for l in lower_deck),
                triangle_count=sum(l.triangle_count for l in lower_deck),
            )

            # 1. Check whether solid walls/railings enclose every edge of upper facing lower.
            if all(
                _upper_enclosed_against_lower(
                    u_piece,
                    lower_env,
                    barriers,
                    reach_lower,
                    [other for other in upper_deck if other is not u_piece],
                )
                for u_piece in upper_deck
                if _xz_overlap_box(
                    (u_piece.x0 - reach_lower, u_piece.x1 + reach_lower, u_piece.z0 - reach_lower, u_piece.z1 + reach_lower),
                    lower_xz,
                )
            ):
                pair_decisions.append(
                    {
                        'upper_layer': upper_env.layer_id,
                        'upper_owner': upper_env.owner,
                        'lower_layer': lower_env.layer_id,
                        'lower_owner': lower_env.owner,
                        'vertical_gap': round(gap, 3),
                        'decision': 'enclosed_by_walls',
                        'reason': 'solid walls or railings enclose upper open edges facing lower deck',
                    }
                )
                continue

            # 2. Compute non-clipping vertical window for inter-layer death slab.
            y_top = u_y_min - upper_clearance
            y_bot = l_y_max + lower_clearance
            thickness = y_top - y_bot
            drop_to_slab = max(0.5, u_y_surf - y_top)

            if thickness <= 0.25:
                # Check if upper deck itself is a continuous ramp/helix/shaft segment
                # already enclosed in registered vertical corridors (e.g. lower half of a
                # helix descending cleanly onto lower_deck) rather than an illegal cliff.
                upper_box: Box = (u_x0, u_x1, u_y_min, upper_env.y_max, u_z0, u_z1)
                rem_upper = [upper_box]
                for corr in corridors:
                    rem_upper = [part for b in rem_upper for part in subtract(b, corr['box'])]
                probe_box: Box = (ox0, ox1, l_y_max, u_y_min, oz0, oz1)
                remaining = [probe_box]
                for corr in corridors:
                    remaining = [part for b in remaining for part in subtract(b, corr['box'])]
                if not remaining or not rem_upper:
                    pair_decisions.append(
                        {
                            'upper_layer': upper_env.layer_id,
                            'upper_owner': upper_env.owner,
                            'lower_layer': lower_env.layer_id,
                            'lower_owner': lower_env.owner,
                            'vertical_gap': round(gap, 3),
                            'decision': 'legal_transition_only',
                            'reason': 'vertical overlap lies exclusively inside registered legal transition corridor',
                        }
                    )
                else:
                    pair_decisions.append(
                        {
                            'upper_layer': upper_env.layer_id,
                            'upper_owner': upper_env.owner,
                            'lower_layer': lower_env.layer_id,
                            'lower_owner': lower_env.owner,
                            'vertical_gap': round(gap, 3),
                            'decision': 'rejected',
                            'reason': (
                                f'vertical gap {gap:.2f}u leaves insufficient non-clipping clearance '
                                f'(y_top={y_top:.2f} <= y_bot={y_bot:.2f}) between {upper_env.owner} and '
                                f'{lower_env.owner}; add solid guard walls or increase layer spacing'
                            ),
                        }
                    )
                continue

            # 3. Ballistic horizontal pad covering max horizontal launch off upper deck down to y_bot.
            #    When deeper decks exist below `li`, cover the FULL ballistic cone of `ui` at `y_bot`
            #    so ONE compact inter-layer curtain intercepts every fall off `ui` toward any lower deck.
            t_fall_bot = math.sqrt(2.0 * max(0.5, u_y_surf - y_bot) / g)
            horiz_pad = max_horiz_speed * t_fall_bot + BALL_ROTATED_PAD
            has_deeper = li + 1 < len(decks)
            if has_deeper:
                sx0, sx1 = u_x0 - horiz_pad, u_x1 + horiz_pad
                sz0, sz1 = u_z0 - horiz_pad, u_z1 + horiz_pad
            else:
                sx0 = max(u_x0 - horiz_pad, l_x0 - BALL_ROTATED_PAD)
                sx1 = min(u_x1 + horiz_pad, l_x1 + BALL_ROTATED_PAD)
                sz0 = max(u_z0 - horiz_pad, l_z0 - BALL_ROTATED_PAD)
                sz1 = min(u_z1 + horiz_pad, l_z1 + BALL_ROTATED_PAD)
            if sx1 <= sx0 + 0.5 or sz1 <= sz0 + 0.5:
                continue
            cand_slab: Box = (sx0, sx1, y_bot, y_top, sz0, sz1)

            # Never clip any intermediate deck's rolling ball envelope (for li > ui + 1).
            carved: list[Box] = [cand_slab]
            for mi in range(ui + 1, li):
                for mid_layer in decks[mi]:
                    mid_env: Box = (
                        mid_layer.x0 - BALL_ROTATED_PAD,
                        mid_layer.x1 + BALL_ROTATED_PAD,
                        mid_layer.y_min - upper_clearance,
                        mid_layer.y_max + lower_clearance,
                        mid_layer.z0 - BALL_ROTATED_PAD,
                        mid_layer.z1 + BALL_ROTATED_PAD,
                    )
                    if any(_box_intersects(b, mid_env) for b in carved):
                        carved = [
                            part
                            for b in carved
                            for part in subtract(b, mid_env)
                            if (part[1] - part[0]) > 1.0
                            and (part[3] - part[2]) > 0.25
                            and (part[5] - part[4]) > 1.0
                        ]

            # Subtract ONLY legal transition corridors that intersect this band's vertical range.
            applied_corridors: list[str] = []
            for corr in corridors:
                cbox = corr['box']
                if any(_box_intersects(b, cbox) for b in carved):
                    applied_corridors.append(corr['id'])
                    carved = [
                        part
                        for b in carved
                        for part in subtract(b, cbox)
                        if (part[1] - part[0]) > 1.0
                        and (part[3] - part[2]) > 0.25
                        and (part[5] - part[4]) > 1.0
                    ]

            carved = _merge_boxes_coplanar(carved)
            if not carved:
                pair_decisions.append(
                    {
                        'upper_layer': upper_env.layer_id,
                        'upper_owner': upper_env.owner,
                        'lower_layer': lower_env.layer_id,
                        'lower_owner': lower_env.owner,
                        'vertical_gap': round(gap, 3),
                        'decision': 'legal_transition_only',
                        'corridors': applied_corridors,
                        'reason': 'inter-layer zone fully accounted for by registered legal corridors',
                    }
                )
                continue

            if has_deeper:
                full_cone_shielded.add(ui)
            pair_decisions.append(
                {
                    'upper_layer': upper_env.layer_id,
                    'upper_owner': upper_env.owner,
                    'lower_layer': lower_env.layer_id,
                    'lower_owner': lower_env.owner,
                    'vertical_gap': round(gap, 3),
                    'decision': 'intercepted_by_death_slab',
                    'slab_y_range': [round(y_bot, 4), round(y_top, 4)],
                    'slab_thickness': round(thickness, 4),
                    'drop_to_slab': round(drop_to_slab, 4),
                    'horizontal_escape_pad': round(horiz_pad, 3),
                    'corridors_carved': applied_corridors,
                    'fragment_count': len(carved),
                }
            )
            inter_slabs.extend(carved)

    inter_slabs = _merge_boxes_coplanar(inter_slabs)

    # Combine with under-level fall boxes according to requested slab_order.
    base_under = list(under_boxes or ())
    if slab_order == 'last':
        final_boxes = base_under + inter_slabs
    else:
        final_boxes = inter_slabs + base_under

    total_m = max(1, len(final_boxes) + extra_box_count)

    # Evaluate retail Group Iterator (delay: 1) timing budget against FINAL packed box count M!
    rejected: list[dict[str, Any]] = []
    for dec in pair_decisions:
        if dec['decision'] == 'rejected':
            rejected.append(dec)
            continue
        if dec['decision'] != 'intercepted_by_death_slab':
            continue
        budget = evaluate_death_slab_timing(
            box_count=total_m,
            slab_thickness=float(dec['slab_thickness']),
            drop_height=float(dec['drop_to_slab']),
            gravity_per_frame2=g,
            max_horiz_speed=max_horiz_speed,
            iterator_overhead_frames=iter_overhead,
            safety_frames=safety_frames,
        )
        dec['timing_budget'] = budget.to_dict()
        if not budget.passes:
            dec['decision'] = 'rejected'
            dec['reason'] = (
                f'inter-layer death slab between {dec["upper_owner"]} and {dec["lower_owner"]} '
                f'fails retail Group Iterator (delay: 1) timing budget: '
                f'dwell={budget.dwell_frames:.2f}f <= revisit+safety={budget.revisit_frames + budget.safety_frames}f '
                f'(M={total_m}, T={dec["slab_thickness"]:.2f}u, gap={dec["vertical_gap"]:.2f}u); '
                f'{budget.recommendation}'
            )
            rejected.append(dec)

    report = {
        'mode': 'layered',
        'slab_order': slab_order,
        'total_boxes': len(final_boxes),
        'effective_box_count': total_m,
        'under_box_count': len(base_under),
        'inter_layer_box_count': len(inter_slabs),
        'layers': [lyr.to_dict() for lyr in layers_sorted],
        'corridors': [
            {'id': c['id'], 'kind': c['kind'], 'owner': c['owner'], 'box': [round(v, 4) for v in c['box']]}
            for c in corridors
        ],
        'layer_decisions': pair_decisions,
        'rejected_count': len(rejected),
        'boxes': final_boxes,
    }

    if rejected and strict_budget:
        summary = '; '.join(r['reason'] for r in rejected[:3])
        raise ValueError(f'layered death-zone timing/clearance check rejected layout: {summary}')

    return report
