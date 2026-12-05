"""Where the ball can be: the level's shape as a ball meets it.

One rule stands for floors, rails, walls and headroom alike.  Every triangle
the ball collides with shuts its middle out of a span of heights in each
column near it: from where the ball touches the triangle from below to where
it rests on it from above.  A column's spans, joined where they overlap (by
more than a little: the game lets a ball squeeze under a rail it just
touches), are solid to the ball; the top of each is a height its middle can rest at.  So a
floor holds it a radius up; between a rail's two tubes it rests in the
trough they make; within a radius of a wall the floor's height is shut out;
under a low plank there is no room; and none of it is told apart by kind.

Not every rest holds.  Past a floor's edge, or on one tube alone, the ball
rests only on its way down.  A rest holds if it is on a face flat enough to
stand on, or cradled (across it one side stands higher, the other no lower:
a trough), or runs down into one, or runs down a long way (a slope): the
skirts that run down a few cells to nothing are left out.

The ground is given as a Terrain: each cell's heights are those of a floor
the ball would stand on to be there (its middle, less its radius).
"""

from __future__ import annotations

import math

import numpy as np

from ..game.catalog import MARKERS, element_kind
from ..extract.scene import SceneObject
from .terrain import CELL, Terrain

RADIUS = 1.98  # the ball's (it rests 1.976 over a floor in the game)
SQUEEZE = 0.35  # spans that overlap by less than this leave the ball room: it gets through
FLAT = 0.77  # a face's upward part: flatter than this (40 degrees) the ball stands on it
NEAR = (-1.5, 1.2)  # a rest beside is the same ground within this of the height
SLIDE = 0.2  # lower than this beside it, and a ball not on a flat face rolls there
FLOW = 10  # cells a ball is followed downhill
SIDE = 0.15  # higher than this beside it, a side stands over a rest
CRADLE = 0.3  # and the other side is no lower than this under it, for it to be cradled
CHUNK = 2_000_000  # triangle and column pairs worked at once
APART = 1e5  # more than any two heights differ
SAME = 0.4  # rests this near in height, with and without a part, are the same rest
STEPS = [(-1, -1), (-1, 0), (-1, 1), (0, -1), (0, 1), (1, -1), (1, 0), (1, 1)]
# for each of the first four steps (each the other way from its opposite, the last four
# backwards), the one across it: (-1,-1) and (-1,1), (-1,0) and (0,-1), and so on
ACROSS = [STEPS.index((-dj, di)) for di, dj in STEPS[:4]]
ALONG = 1.0  # a rest beside this near in height goes on along a ridge
RAILS = 'Phys_FloorRails'
WALL = 4.0  # a rest beside this much higher, or less, stands as a wall by one


def _rest_span(tri: np.ndarray, x: np.ndarray, z: np.ndarray, r: float):
    """Heights a ball of radius `r` over `(x, z)` rests at on each triangle:
    `(top, under, facing)`, where `top`/`under` are `-inf`/`+inf` on miss and
    `facing` is the upward normal component on a face contact (0 on edge/vertex).

    IEEE-754 equivalent to evaluating upper rest on `tri` and negated upper rest
    on `tri * [1, -1, 1]`, sharing triangle and edge geometry across both passes."""
    a, b, c = tri[:, 0], tri[:, 1], tri[:, 2]
    top = np.full(len(tri), -np.inf)
    under = np.full(len(tri), np.inf)
    facing = np.zeros(len(tri))
    with np.errstate(divide='ignore', invalid='ignore'):
        ab = b - a
        ac = c - a
        n = np.cross(ab, ac)
        length = np.linalg.norm(n, axis=1)
        n = n / length[:, None]
        n = np.where((n[:, 1] < 0)[:, None], -n, n)
        valid_face = (length > 1e-9) & (n[:, 1] > 1e-3)
        abx, abz = ab[:, 0], ab[:, 2]
        acx, acz = ac[:, 0], ac[:, 2]
        aby, acy = ab[:, 1], ac[:, 1]
        d = abx * acz - acx * abz
        rnx, rny, rnz = r * n[:, 0], r * n[:, 1], r * n[:, 2]

        # Upper face contact (n = (+nx, +ny, +nz))
        qx, qz = x - rnx, z - rnz
        u = ((qx - a[:, 0]) * acz - acx * (qz - a[:, 2])) / d
        v = (abx * (qz - a[:, 2]) - (qx - a[:, 0]) * abz) / d
        on = valid_face & (u >= -1e-6) & (v >= -1e-6) & (u + v <= 1 + 1e-6)
        y = a[:, 1] + u * aby + v * acy + rny
        top = np.where(on, y, top)
        facing = np.where(on, n[:, 1], facing)

        # Lower face contact (mirrored normal (-nx, +ny, -nz))
        qx_u, qz_u = x + rnx, z + rnz
        u_u = ((qx_u - a[:, 0]) * acz - acx * (qz_u - a[:, 2])) / d
        v_u = (abx * (qz_u - a[:, 2]) - (qx_u - a[:, 0]) * abz) / d
        on_u = valid_face & (u_u >= -1e-6) & (v_u >= -1e-6) & (u_u + v_u <= 1 + 1e-6)
        y_u = a[:, 1] + u_u * aby + v_u * acy - rny
        under = np.where(on_u, y_u, under)

        # Edges (shared l2, along, k2, k1, k0, root, sqrt_root)
        r2 = r * r
        for p, q in ((a, b), (b, c), (c, a)):
            e = q - p
            l2 = (e * e).sum(axis=1)
            wx, wz = x - p[:, 0], z - p[:, 2]
            along = wx * e[:, 0] + wz * e[:, 2]
            ey = e[:, 1]
            k2 = 1.0 - ey * ey / l2
            k1 = -2.0 * along * ey / l2
            k0 = wx * wx + wz * wz - along * along / l2 - r2
            root = k1 * k1 - 4.0 * k2 * k0
            sq = np.sqrt(root)
            inv2k2 = 2.0 * k2
            valid_e = (l2 > 1e-12) & (k2 > 1e-9) & (root >= 0)

            up = (-k1 + sq) / inv2k2
            t = (along + up * ey) / l2
            on_t = valid_e & (t >= 0) & (t <= 1)
            y_t = p[:, 1] + up
            higher = on_t & (y_t > top)
            top = np.where(higher, y_t, top)
            facing = np.where(higher, 0.0, facing)

            up_m = (k1 + sq) / inv2k2
            t_u = (along - up_m * ey) / l2
            on_u_e = valid_e & (t_u >= 0) & (t_u <= 1)
            y_u_e = p[:, 1] - up_m
            lower = on_u_e & (y_u_e < under)
            under = np.where(lower, y_u_e, under)

        # Vertices (shared d2 and sqrt(r^2 - d2))
        for p in (a, b, c):
            d2 = (x - p[:, 0]) ** 2 + (z - p[:, 2]) ** 2
            s = np.sqrt(r2 - d2)
            inside = d2 <= r2
            y_t = p[:, 1] + s
            higher = inside & (y_t > top)
            top = np.where(higher, y_t, top)
            facing = np.where(higher, 0.0, facing)

            y_u_v = p[:, 1] - s
            lower = inside & (y_u_v < under)
            under = np.where(lower, y_u_v, under)
    return top, under, facing


def rests(
    triangles: np.ndarray, radius: float = RADIUS, cell: float = CELL,
    rail: np.ndarray | None = None, *, with_spans: bool = False,
):
    """Every height the ball's middle can rest at, over the middles of the
    cells: arrays of cell i, cell j, height, and the upward part of the face
    rested on (0: an edge or a corner; -1, with rail saying which triangles
    are a rail's, the top of a rail alone)."""
    # Always promote to float64 before geometric normals & FLAT=0.77 comparisons
    # so packed float32 geometry matches legacy Python float64 cell classification.
    triangles = np.asarray(triangles, dtype=np.float64)
    if len(triangles) == 0:
        empty = (np.zeros(0, np.int64),) * 2 + (np.zeros(0),) * 2
        return (*empty, np.zeros(0)) if with_spans else empty
    lo, hi = triangles.min(axis=1), triangles.max(axis=1)
    i0 = np.ceil((lo[:, 0] - radius) / cell - 0.5).astype(np.int64)
    i1 = np.floor((hi[:, 0] + radius) / cell - 0.5).astype(np.int64)
    j0 = np.ceil((lo[:, 2] - radius) / cell - 0.5).astype(np.int64)
    j1 = np.floor((hi[:, 2] + radius) / cell - 0.5).astype(np.int64)
    ni, nj = np.maximum(i1 - i0 + 1, 0), np.maximum(j1 - j0 + 1, 0)
    counts = ni * nj
    ends = np.cumsum(counts)
    found = []
    first = 0
    while first < len(triangles):
        last = int(np.searchsorted(ends, (ends[first - 1] if first else 0) + CHUNK, 'right'))
        last = max(last, first + 1)
        count = counts[first:last]
        which = np.repeat(np.arange(first, last), count)
        within = np.arange(count.sum()) - np.repeat(np.cumsum(count) - count, count)
        i = i0[which] + within // nj[which]
        j = j0[which] + within % nj[which]
        x, z = (i + 0.5) * cell, (j + 0.5) * cell
        tri = triangles[which]
        top, under, facing = _rest_span(tri, x, z, radius)
        touched = np.isfinite(top) & np.isfinite(under)
        railed = rail[which] if rail is not None else np.zeros(len(which), bool)
        found.append(
            (i[touched], j[touched], under[touched], top[touched], facing[touched],
             railed[touched])
        )
        first = last
    if not found:
        empty = (np.zeros(0, np.int64),) * 2 + (np.zeros(0),) * 2
        return (*empty, np.zeros(0)) if with_spans else empty
    if len(found) == 1:
        i, j, under, top, facing, railed = found[0]
    else:
        i, j, under, top, facing, railed = (np.concatenate(part) for part in zip(*found))
    if len(i) == 0:
        empty = (np.zeros(0, np.int64),) * 2 + (np.zeros(0),) * 2
        return (*empty, np.zeros(0)) if with_spans else empty
    # Group spans by (i, j) column and sort by `under` in a single pass.
    i_min, i_max = int(i.min()), int(i.max())
    j_min, j_max = int(j.min()), int(j.max())
    if (i_max - i_min) < (1 << 31) and (j_max - j_min) < (1 << 31):
        col_key = ((i - i_min) << 32) | (j - j_min)
        order = np.lexsort((under, col_key))
        i, j, under, top, facing, railed, sorted_key = (
            v[order] for v in (i, j, under, top, facing, railed, col_key)
        )
        new_col = np.empty(len(sorted_key), dtype=bool)
        new_col[0] = True
        new_col[1:] = sorted_key[1:] != sorted_key[:-1]
        column = np.cumsum(new_col) - 1
    else:
        _, column = np.unique(np.stack([i, j]), axis=1, return_inverse=True)
        column = column.reshape(-1)
        order = np.lexsort((under, column))
        i, j, under, top, facing, railed, column = (
            v[order] for v in (i, j, under, top, facing, railed, column)
        )
    lift = column * APART
    reach = np.maximum.accumulate(top + lift)
    begins = np.ones(len(top), bool)
    begins[1:] = under[1:] + lift[1:] > reach[:-1] - SQUEEZE
    run = np.cumsum(begins) - 1
    ends_run = np.ones(len(top), bool)
    ends_run[:-1] = begins[1:]
    height = (reach - lift)[ends_run]
    on = np.zeros(len(height))
    highest = top >= height[run] - 1e-3
    np.maximum.at(on, run[highest], facing[highest])
    alone = np.ones(len(height), bool)  # all that is highest there is a rail's
    np.logical_and.at(alone, run[highest], railed[highest])
    on = np.where(alone & (rail is not None), -1.0, on)
    if with_spans:
        return i[ends_run], j[ends_run], height, on, under[begins]
    return i[ends_run], j[ends_run], height, on


def _object_triangles_f64(obj: SceneObject) -> np.ndarray | None:
    """Gather an object's triangles as contiguous float64 `(N, 3, 3)` without materializing packed data."""
    packed = obj.packed
    if packed is not None:
        if packed.triangle_count == 0:
            return None
        return np.asarray(packed.positions, dtype=np.float64)
    tris = obj.triangles
    if not tris:
        return None
    return np.asarray([t.points for t in tris], dtype=np.float64)


def _object_bbox_f64(obj: SceneObject) -> tuple[list[float], list[float]] | None:
    """Return `(low, high)` 3D bounds without materializing `PackedGeometry` triangles."""
    packed = obj.packed
    if packed is not None:
        if packed.triangle_count == 0:
            return None
        pts = np.asarray(packed.positions, dtype=np.float64)
        return pts.min(axis=(0, 1)).tolist(), pts.max(axis=(0, 1)).tolist()
    points = [p for t in obj.triangles for p in t.points]
    if not points:
        return None
    return (
        [min(p[k] for p in points) for k in range(3)],
        [max(p[k] for p in points) for k in range(3)],
    )


def ground(
    scene: list[SceneObject], parts: list[SceneObject] = (), radius: float = RADIUS
) -> Terrain:
    """The ground of a level: what the ball collides with in scene (its Phys
    groups) and the mechanisms' parts, as the heights that hold a ball."""
    marks: dict[str, tuple[float, float, float]] = {}
    tri_chunks: list[np.ndarray] = []
    rail_chunks: list[np.ndarray] = []
    for obj in scene:
        if obj.name.startswith(tuple(MARKERS)) or element_kind(obj.name):
            marks[obj.name] = obj.at
        if any(g.startswith('Phys_') for g in obj.groups):
            arr = _object_triangles_f64(obj)
            if arr is not None:
                tri_chunks.append(arr)
                rail_chunks.append(np.full(len(arr), RAILS in obj.groups, dtype=bool))
    for obj in parts:
        arr = _object_triangles_f64(obj)
        if arr is not None:
            tri_chunks.append(arr)
            rail_chunks.append(np.zeros(len(arr), dtype=bool))
    if not tri_chunks:
        return Terrain({}, set(), {}, set(), marks)
    triangles = tri_chunks[0] if len(tri_chunks) == 1 else np.concatenate(tri_chunks, axis=0)
    rail = rail_chunks[0] if len(rail_chunks) == 1 else np.concatenate(rail_chunks, axis=0)
    i, j, height, on, low = rests(triangles, radius, rail=rail, with_spans=True)
    layers: dict[tuple[int, int], list[float]] = {}
    faces: dict[tuple[int, int], list[float]] = {}
    spans: dict[tuple[int, int], list[tuple[float, float]]] = {}
    prev_cell: tuple[int, int] | None = None
    cur_layers: list[float] | None = None
    cur_faces: list[float] | None = None
    cur_spans: list[tuple[float, float]] | None = None
    for ci, cj, ch, co, cl in zip(
        i.tolist(), j.tolist(), height.tolist(), on.tolist(), low.tolist()
    ):
        cell = (ci, cj)
        top_h = ch - radius
        low_h = cl - radius
        if cell != prev_cell:
            prev_cell = cell
            cur_layers = layers.get(cell)
            if cur_layers is None:
                cur_layers = []
                cur_faces = []
                cur_spans = []
                layers[cell] = cur_layers
                faces[cell] = cur_faces
                spans[cell] = cur_spans
            else:
                cur_faces = faces[cell]
                cur_spans = spans[cell]
        assert cur_layers is not None and cur_faces is not None and cur_spans is not None
        cur_layers.append(top_h)
        cur_faces.append(co)
        cur_spans.append((low_h, top_h))
    beams: set = set()
    return Terrain(_holding(layers, faces, beams, spans), beams, {}, set(), marks, spans)


def ground_with(
    scene: list[SceneObject], fixed: list[SceneObject], loose: list[SceneObject],
    radius: float = RADIUS, *, full: Terrain | None = None,
) -> tuple[Terrain, dict[tuple, str], dict[tuple, str]]:
    """The ground of a level whose mechanisms have parts that move (loose:
    what the game says can), told apart from what stays (fixed).  The ground
    is what is there with the loose parts away, and their tops as they
    stand.  Returns it, the nodes a loose part stands in the way of (node:
    the part's name) and the nodes that are on one."""
    bare = ground(scene, fixed, radius)
    full = full if full is not None else ground(scene, list(fixed) + list(loose), radius)
    boxes = []
    for obj in loose:
        bounds = _object_bbox_f64(obj)
        if bounds is not None:
            boxes.append((bounds[0], bounds[1], obj.name))

    def part(cell, h) -> str | None:
        x, z, best = (cell[0] + 0.5) * CELL, (cell[1] + 0.5) * CELL, None
        for low, high, name in boxes:
            off = max(low[0] - x, x - high[0], low[2] - z, z - high[2], 0.0)
            if off <= radius + 1.0 and low[1] - 2 * radius - 1.0 <= h <= high[1] + 1.0:
                if best is None or off < best[0]:
                    best = (off, name)
        return best[1] if best else None

    def missing(h, heights) -> bool:
        return not any(abs(h - other) < SAME for other in heights)

    layers = {cell: list(heights) for cell, heights in bare.layers.items()}
    on_top, in_way = [], []
    for cell, heights in full.layers.items():
        for h in heights:
            if missing(h, bare.layers.get(cell, [])):
                name = part(cell, h)
                if name is not None:
                    layers.setdefault(cell, []).append(h)
                    on_top.append((cell, h, name))
    for cell, heights in bare.layers.items():
        for h in heights:
            if missing(h, full.layers.get(cell, [])):
                name = part(cell, h)
                if name is not None:
                    in_way.append((cell, h, name))
    for heights in layers.values():
        heights.sort()
    merged = Terrain(layers, bare.rails | full.rails, {}, set(), bare.marks, bare.spans)
    return (
        merged,
        {(*cell, layers[cell].index(h)): name for cell, h, name in in_way},
        {(*cell, layers[cell].index(h)): name for cell, h, name in on_top},
    )


def tops(triangles: np.ndarray, radius: float = RADIUS) -> list[tuple[tuple[int, int], float]]:
    """Where a part by itself holds the ball on a face of its own, as it
    lies now: each cell, and the height of the face under the ball."""
    i, j, height, on = rests(triangles, radius)
    return [
        ((int(a), int(b)), float(h) - radius)
        for a, b, h, flat in zip(i, j, height, on) if flat >= FLAT
    ]


def room(
    triangles: np.ndarray, radius: float = RADIUS,
) -> dict[tuple[int, int], tuple[float, float]]:
    """What a part by itself takes up, by cell: the highest the ball's middle
    can be under it and the lowest it can rest on it (each less the radius,
    as heights of ground are)."""
    triangles = np.asarray(triangles, dtype=np.float64)
    if len(triangles) == 0:
        return {}
    lo, hi = triangles.min(axis=1), triangles.max(axis=1)
    taken: dict[tuple[int, int], tuple[float, float]] = {}
    i0 = np.ceil((lo[:, 0] - radius) / CELL - 0.5).astype(np.int64)
    i1 = np.floor((hi[:, 0] + radius) / CELL - 0.5).astype(np.int64)
    j0 = np.ceil((lo[:, 2] - radius) / CELL - 0.5).astype(np.int64)
    j1 = np.floor((hi[:, 2] + radius) / CELL - 0.5).astype(np.int64)
    for i in range(int(i0.min()), int(i1.max()) + 1):
        for j in range(int(j0.min()), int(j1.max()) + 1):
            near = (i0 <= i) & (i <= i1) & (j0 <= j) & (j <= j1)
            if not near.any():
                continue
            tri = triangles[near]
            x, z = np.full(len(tri), (i + 0.5) * CELL), np.full(len(tri), (j + 0.5) * CELL)
            top, under, _ = _rest_span(tri, x, z, radius)
            ok = np.isfinite(top) & np.isfinite(under)
            if ok.any():
                taken[(i, j)] = (float(under[ok].min()) - radius, float(top[ok].max()) - radius)
    return taken


def _holding(
    layers: dict, faces: dict, beams: set | None = None, spans: dict | None = None,
) -> dict:
    """The rests that hold a ball: on a flat face, cradled, or running down
    into one or further than FLOW cells; and the tops of ridges (a rail by
    itself, a wall's top), which hold a ball only as long as it keeps on the
    line: those are kept too, and put in beams as (i, j, height)."""
    spans = spans or {}
    layers_get = layers.get
    spans_get = spans.get
    near_lo, near_hi = NEAR
    wall_h = WALL
    steps_list = STEPS
    across_list = ACROSS
    flat_th = FLAT
    side_th = SIDE
    cradle_th = CRADLE
    along_th = ALONG
    slide_th = SLIDE

    def beside(cell: tuple[int, int], h: float) -> list:
        cx, cz = cell
        out: list = [None] * 8
        for idx, (di, dj) in enumerate(steps_list):
            other = (cx + di, cz + dj)
            heights = layers_get(other)
            if heights:
                best_d = 1e30
                best_k = -1
                best_hh = 0.0
                has_wall_h = False
                for k, hh in enumerate(heights):
                    dh = hh - h
                    if near_lo <= dh <= near_hi:
                        ad = -dh if dh < 0.0 else dh
                        if ad < best_d:
                            best_d = ad
                            best_k = k
                            best_hh = hh
                    elif near_hi < dh <= wall_h:
                        has_wall_h = True
                if best_k >= 0:
                    out[idx] = (other, best_k, best_hh)
                    continue
                tall_max = -1e30
                other_spans = spans_get(other)
                if other_spans:
                    for u, t in other_spans:
                        if u <= h and t > h + wall_h and t > tall_max:
                            tall_max = t
                if tall_max > -1e29:
                    out[idx] = (other, None, tall_max)
                elif has_wall_h:
                    out[idx] = (other, None, h + wall_h)
            else:
                other_spans = spans_get(other)
                if other_spans:
                    tall_max = -1e30
                    for u, t in other_spans:
                        if u <= h and t > h + wall_h and t > tall_max:
                            tall_max = t
                    if tall_max > -1e29:
                        out[idx] = (other, None, tall_max)
        return out

    holds: dict[tuple, bool] = {}

    def settle(node: tuple[int, int, int]) -> bool:
        trail: list[tuple[int, int, int]] = []
        for _ in range(FLOW):
            if node in holds:
                break
            cell = (node[0], node[1])
            k = node[2]
            face_val = faces[cell][k]
            if face_val >= flat_th:
                holds[node] = True
                break
            h = layers[cell][k]
            round_it = beside(cell, h)
            on_rail = face_val < 0.0
            # cradled: across some line through it, one side stands higher and the other no lower
            cradled = False
            h_plus_side = h + side_th
            h_minus_cradle = h - cradle_th
            for idx in range(8):
                a = round_it[idx]
                if a is not None and a[2] > h_plus_side:
                    b = round_it[7 - idx]
                    if b is not None and b[2] >= h_minus_cradle:
                        cradled = True
                        break
            if cradled:
                holds[node] = True
                break
            # a ridge: level along a line through it, and falling away on both sides across
            is_ridge = False
            h_minus_slide = h - slide_th
            h_plus_wall = h + wall_h
            for idx in range(4):
                a = round_it[idx]
                b = round_it[7 - idx]
                if (
                    a is not None
                    and b is not None
                    and abs(a[2] - h) <= along_th
                    and abs(b[2] - h) <= along_th
                ):
                    x = across_list[idx]
                    c1 = round_it[x]
                    c2 = round_it[7 - x]
                    if (c1 is None or c1[1] is None or c1[2] < h_minus_slide) and (
                        c2 is None or c2[1] is None or c2[2] < h_minus_slide
                    ):
                        if not (
                            (c1 is None and c2 is not None and c2[1] is None and c2[2] > h_plus_wall)
                            or (c2 is None and c1 is not None and c1[1] is None and c1[2] > h_plus_wall)
                        ):
                            is_ridge = True
                            break
            if is_ridge:
                holds[node] = True
                if beams is not None:
                    beams.add((node[0], node[1], h))
                break
            if on_rail:
                holds[node] = False
                break
            lowest = None
            has_none = False
            for b in round_it:
                if b is None:
                    has_none = True
                elif b[2] < h_minus_slide:
                    if lowest is None or b[2] < lowest[2]:
                        lowest = b
            if lowest is None:
                holds[node] = not has_none
                break
            trail.append(node)
            node = (lowest[0][0], lowest[0][1], lowest[1])
        held = holds.get(node, True)
        for passed in trail:
            holds[passed] = held
        return held

    kept = {}
    for cell, heights in layers.items():
        cell_faces = faces[cell]
        cx, cz = cell
        keep = []
        for k, h in enumerate(heights):
            if cell_faces[k] >= flat_th:
                holds[(cx, cz, k)] = True
                keep.append(h)
            elif settle((cx, cz, k)):
                keep.append(h)
        if keep:
            kept[cell] = keep
    return kept


def at_rest(ground_: Terrain, x: float, z: float, y: float) -> float | None:
    """The ground's height nearest y in the cell of (x, z)."""
    heights = ground_.layers.get((math.floor(x / CELL), math.floor(z / CELL)), [])
    return min(heights, key=lambda h: abs(h - y)) if heights else None
