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
from ..view.scene import SceneObject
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


def _rest(tri: np.ndarray, x: np.ndarray, z: np.ndarray, r: float):
    """The height a ball of radius r, its middle over (x, z), rests at on
    each triangle (-inf where it passes it by), and the upward part of the
    face it rests on (0 on an edge or a corner)."""
    a, b, c = tri[:, 0], tri[:, 1], tri[:, 2]
    best = np.full(len(tri), -np.inf)
    facing = np.zeros(len(tri))
    with np.errstate(divide='ignore', invalid='ignore'):
        n = np.cross(b - a, c - a)
        length = np.linalg.norm(n, axis=1)
        n = n / length[:, None]
        n = np.where((n[:, 1] < 0)[:, None], -n, n)
        qx, qz = x - r * n[:, 0], z - r * n[:, 2]
        d = (b[:, 0] - a[:, 0]) * (c[:, 2] - a[:, 2]) - (c[:, 0] - a[:, 0]) * (b[:, 2] - a[:, 2])
        u = ((qx - a[:, 0]) * (c[:, 2] - a[:, 2]) - (c[:, 0] - a[:, 0]) * (qz - a[:, 2])) / d
        v = ((b[:, 0] - a[:, 0]) * (qz - a[:, 2]) - (qx - a[:, 0]) * (b[:, 2] - a[:, 2])) / d
        on = (length > 1e-9) & (n[:, 1] > 1e-3) & (u >= -1e-6) & (v >= -1e-6) & (u + v <= 1 + 1e-6)
        y = a[:, 1] + u * (b[:, 1] - a[:, 1]) + v * (c[:, 1] - a[:, 1]) + r * n[:, 1]
        best = np.where(on, y, best)
        facing = np.where(on, n[:, 1], facing)
        for p, q in ((a, b), (b, c), (c, a)):
            e = q - p
            l2 = (e * e).sum(axis=1)
            wx, wz = x - p[:, 0], z - p[:, 2]
            along = wx * e[:, 0] + wz * e[:, 2]
            k2 = 1.0 - e[:, 1] ** 2 / l2
            k1 = -2.0 * along * e[:, 1] / l2
            k0 = wx * wx + wz * wz - along * along / l2 - r * r
            root = k1 * k1 - 4.0 * k2 * k0
            up = (-k1 + np.sqrt(root)) / (2.0 * k2)
            t = (along + up * e[:, 1]) / l2
            on = (l2 > 1e-12) & (k2 > 1e-9) & (root >= 0) & (t >= 0) & (t <= 1)
            y = p[:, 1] + up
            higher = on & (y > best)
            best = np.where(higher, y, best)
            facing = np.where(higher, 0.0, facing)
        for p in (a, b, c):
            d2 = (x - p[:, 0]) ** 2 + (z - p[:, 2]) ** 2
            y = p[:, 1] + np.sqrt(r * r - d2)
            higher = (d2 <= r * r) & (y > best)
            best = np.where(higher, y, best)
            facing = np.where(higher, 0.0, facing)
    return best, facing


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
    mirror = np.array([1.0, -1.0, 1.0])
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
        top, facing = _rest(tri, x, z, radius)
        under = -_rest(tri * mirror, x, z, radius)[0]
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
    i, j, under, top, facing, railed = (np.concatenate(part) for part in zip(*found))
    # the spans of each column joined where they overlap: the top of each run is a rest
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
    for n in np.lexsort((height, j, i)):
        cell = (int(i[n]), int(j[n]))
        top_h = float(height[n]) - radius
        layers.setdefault(cell, []).append(top_h)
        faces.setdefault(cell, []).append(float(on[n]))
        spans.setdefault(cell, []).append((float(low[n]) - radius, top_h))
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
    lo, hi = triangles.min(axis=1), triangles.max(axis=1)
    taken: dict[tuple[int, int], tuple[float, float]] = {}
    i0 = np.ceil((lo[:, 0] - radius) / CELL - 0.5).astype(np.int64)
    i1 = np.floor((hi[:, 0] + radius) / CELL - 0.5).astype(np.int64)
    j0 = np.ceil((lo[:, 2] - radius) / CELL - 0.5).astype(np.int64)
    j1 = np.floor((hi[:, 2] + radius) / CELL - 0.5).astype(np.int64)
    mirror = np.array([1.0, -1.0, 1.0])
    for i in range(int(i0.min()), int(i1.max()) + 1):
        for j in range(int(j0.min()), int(j1.max()) + 1):
            near = (i0 <= i) & (i <= i1) & (j0 <= j) & (j <= j1)
            if not near.any():
                continue
            tri = triangles[near]
            x, z = np.full(len(tri), (i + 0.5) * CELL), np.full(len(tri), (j + 0.5) * CELL)
            top = _rest(tri, x, z, radius)[0]
            under = -_rest(tri * mirror, x, z, radius)[0]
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

    def beside(cell, h):
        """The rests round one, each direction's nearest in height; where
        there is none near, a wall if a solid span stands beside and rises
        above h (no rest, but no void either), else None."""
        for di, dj in STEPS:
            other = (cell[0] + di, cell[1] + dj)
            heights = layers.get(other, [])
            near = [
                (abs(hh - h), k, hh)
                for k, hh in enumerate(heights) if NEAR[0] <= hh - h <= NEAR[1]
            ]
            if near:
                yield (other, *min(near)[1:])
            else:
                tall = [t for u, t in spans.get(other, ()) if u <= h and t > h + WALL]
                if tall:
                    yield (other, None, max(tall))
                elif any(NEAR[1] < hh - h <= WALL for hh in heights):
                    yield (other, None, h + WALL)
                else:
                    yield None

    holds: dict[tuple, bool] = {}

    def settle(node) -> bool:
        trail = []
        for _ in range(FLOW):
            if node in holds:
                break
            cell, k = node[:2], node[2]
            h = layers[cell][k]
            if faces[cell][k] >= FLAT:
                holds[node] = True
                break
            round_it = list(beside(cell, h))
            on_rail = faces[cell][k] < 0  # a rail holds a ball between two, or along its top
            # cradled: across some line through it, one side stands higher and the other no
            # lower (a rail's trough, banked or climbing as it may be; not a floor's skirt,
            # which is level along the edge and falls away across it)
            if any(
                a is not None and b is not None and a[2] > h + SIDE and b[2] >= h - CRADLE
                for a, b in zip(round_it, round_it[::-1])
            ):
                holds[node] = True
                break
            # a ridge: level along a line through it, and falling away on both sides across;
            # reject the outer flank of a tall solid wall (> WALL higher) facing empty abyss
            if any(
                a is not None and b is not None and abs(a[2] - h) <= ALONG
                and abs(b[2] - h) <= ALONG
                and all(
                    c is None or c[1] is None or c[2] < h - SLIDE
                    for c in (round_it[x], round_it[7 - x])
                )
                and not (
                    (round_it[x] is None and round_it[7 - x] is not None
                     and round_it[7 - x][1] is None and round_it[7 - x][2] > h + WALL)
                    or (round_it[7 - x] is None and round_it[x] is not None
                        and round_it[x][1] is None and round_it[x][2] > h + WALL)
                )
                for a, b, x in zip(round_it[:4], round_it[::-1][:4], ACROSS)
            ):
                holds[node] = True
                if beams is not None:
                    beams.add((*cell, h))
                break
            if on_rail:
                holds[node] = False  # on a rail's flank, not between two: it rolls off
                break
            lower = [b for b in round_it if b is not None and b[2] < h - SLIDE]
            if not lower:
                # nowhere lower to roll to: with ground all round it stays (a slot between two
                # plates, a seam); with none on a side it is the end of a floor's skirt
                holds[node] = None not in round_it
                break
            trail.append(node)
            other, k2, _ = min(lower, key=lambda b: b[2])
            node = (*other, k2)
        held = holds.get(node, True)  # still running down after FLOW cells: a slope
        for passed in trail:
            holds[passed] = held
        return held

    kept = {}
    for cell, heights in layers.items():
        keep = [h for k, h in enumerate(heights) if settle((*cell, k))]
        if keep:
            kept[cell] = keep
    return kept


def at_rest(ground_: Terrain, x: float, z: float, y: float) -> float | None:
    """The ground's height nearest y in the cell of (x, z)."""
    heights = ground_.layers.get((math.floor(x / CELL), math.floor(z / CELL)), [])
    return min(heights, key=lambda h: abs(h - y)) if heights else None
