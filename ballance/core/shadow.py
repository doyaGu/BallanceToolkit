"""Exact 2D XZ shadow-projection geometry checks shared by route builder and level checker.

Virtools TT Simple Shadow / TT RealShadowMapping test each Shadow receiver's
world AABB and project planar XZ UVs onto every vertex of its mesh. Both the
builder (splitting overlapping decks) and the verifier (checking packed levels)
use these exact triangle-intersection and linear-half-plane primitives so their
decisions stay in lockstep without O(N^2) memory blowup on dense planar meshes.
"""

from __future__ import annotations

from bisect import bisect_right
from collections import defaultdict
import hashlib
import math
import struct

Point3 = tuple[float, float, float]
Tri3 = tuple[Point3, Point3, Point3]
BBox6 = tuple[float, float, float, float, float, float]
TriEntry = tuple[Tri3, BBox6]

DEFAULT_CELL_SIZE = 8.0
DEFAULT_VERTICAL_GAP = 2.5
DEFAULT_BALL_HEIGHT = 4.0
OVERSIZED_CELL_LIMIT = 4096


def xz_poly_area(poly: list[tuple[float, float]]) -> float:
    n = len(poly)
    if n < 3:
        return 0.0
    s = 0.0
    for i in range(n):
        x0, z0 = poly[i]
        x1, z1 = poly[(i + 1) % n]
        s += x0 * z1 - x1 * z0
    return 0.5 * abs(s)


def xz_tri_intersection(ta: Tri3, tb: Tri3) -> list[tuple[float, float]]:
    """Exact 2D XZ intersection polygon of two triangles via Sutherland-Hodgman."""
    poly = [(ta[0][0], ta[0][2]), (ta[1][0], ta[1][2]), (ta[2][0], ta[2][2])]
    clip = [(tb[0][0], tb[0][2]), (tb[1][0], tb[1][2]), (tb[2][0], tb[2][2])]
    area2 = (
        (clip[1][0] - clip[0][0]) * (clip[2][1] - clip[0][1])
        - (clip[1][1] - clip[0][1]) * (clip[2][0] - clip[0][0])
    )
    if abs(area2) <= 1e-10:
        return []
    if area2 < 0:
        clip = [clip[0], clip[2], clip[1]]
    for i in range(3):
        ax, az = clip[i]
        bx, bz = clip[(i + 1) % 3]
        ex, ez = bx - ax, bz - az
        if not poly:
            return []
        out: list[tuple[float, float]] = []
        prev = poly[-1]
        prev_d = ex * (prev[1] - az) - ez * (prev[0] - ax)
        for cur in poly:
            cur_d = ex * (cur[1] - az) - ez * (cur[0] - ax)
            if cur_d >= -1e-9:
                if prev_d < -1e-9:
                    denom = prev_d - cur_d
                    if abs(denom) > 1e-12:
                        t = prev_d / denom
                        out.append(
                            (prev[0] + t * (cur[0] - prev[0]), prev[1] + t * (cur[1] - prev[1]))
                        )
                out.append(cur)
            elif prev_d >= -1e-9:
                denom = prev_d - cur_d
                if abs(denom) > 1e-12:
                    t = prev_d / denom
                    out.append(
                        (prev[0] + t * (cur[0] - prev[0]), prev[1] + t * (cur[1] - prev[1]))
                    )
            prev, prev_d = cur, cur_d
        poly = out
    return poly if xz_poly_area(poly) > 1e-4 else []


def tri_y_at(tri: Tri3, x: float, z: float) -> float:
    a, b, c = tri
    denom = (b[2] - c[2]) * (a[0] - c[0]) + (c[0] - b[0]) * (a[2] - c[2])
    if abs(denom) <= 1e-12:
        return (a[1] + b[1] + c[1]) / 3.0
    u = ((b[2] - c[2]) * (x - c[0]) + (c[0] - b[0]) * (z - c[2])) / denom
    v = ((c[2] - a[2]) * (x - c[0]) + (a[0] - c[0]) * (z - c[2])) / denom
    w = 1.0 - u - v
    return u * a[1] + v * b[1] + w * c[1]


def clip_poly_linear_ge(
    poly: list[tuple[float, float]],
    tri: Tri3,
    threshold: float,
    *,
    eps: float = 1e-7,
) -> list[tuple[float, float]]:
    """Clip a convex 2D XZ polygon to {p in poly : tri_y_at(tri, p) >= threshold}."""
    if not poly:
        return []
    vals = [tri_y_at(tri, x, z) - threshold for x, z in poly]
    out: list[tuple[float, float]] = []
    prev = poly[-1]
    prev_v = vals[-1]
    for cur, cur_v in zip(poly, vals):
        if cur_v >= -eps:
            if prev_v < -eps:
                denom = prev_v - cur_v
                if abs(denom) > 1e-12:
                    t = prev_v / denom
                    out.append(
                        (prev[0] + t * (cur[0] - prev[0]), prev[1] + t * (cur[1] - prev[1]))
                    )
            out.append(cur)
        elif prev_v >= -eps:
            denom = prev_v - cur_v
            if abs(denom) > 1e-12:
                t = prev_v / denom
                out.append(
                    (prev[0] + t * (cur[0] - prev[0]), prev[1] + t * (cur[1] - prev[1]))
                )
        prev, prev_v = cur, cur_v
    return out


def tris_vertical_overlap(
    ta: Tri3,
    tb: Tri3,
    *,
    gap: float = DEFAULT_VERTICAL_GAP,
) -> bool:
    """True iff two upward triangles overlap in XZ with |y_a - y_b| > gap somewhere in their overlap."""
    poly = xz_tri_intersection(ta, tb)
    if not poly:
        return False
    # y_a - y_b is affine over convex poly, so its extremum is attained at a vertex.
    return any(abs(tri_y_at(ta, px, pz) - tri_y_at(tb, px, pz)) > gap for px, pz in poly)


def tris_bleed_upward(
    poly: list[tuple[float, float]],
    upper_tri: Tri3,
    lower_tri: Tri3,
    upper_ymin: float,
    *,
    gap: float = DEFAULT_VERTICAL_GAP,
    ball_height: float = DEFAULT_BALL_HEIGHT,
) -> bool:
    """True iff there exists (x, z) in convex poly where BOTH:
      1. lower_y(x, z) >= upper_ymin - ball_height  (Virtools fmin.y <= wmax.y)
      2. upper_y(x, z) - lower_y(x, z) > gap        (distinct higher surface)

    Clips poly against linear half-plane (1), then evaluates the affine
    height difference (2) at the vertices of the clipped feasible polygon.
    """
    feasible = clip_poly_linear_ge(poly, lower_tri, upper_ymin - ball_height)
    if not feasible:
        return False
    return any(
        tri_y_at(upper_tri, px, pz) - tri_y_at(lower_tri, px, pz) > gap
        for px, pz in feasible
    )


def index_upward_triangles(
    tris: list[Tri3],
    *,
    cell_size: float = DEFAULT_CELL_SIZE,
) -> tuple[list[TriEntry], dict[tuple[int, int], list[int]], list[int]]:
    """Filter upward-facing triangles (ny > 0.5) and build a 2D XZ broad-phase grid."""
    up_tris: list[TriEntry] = []
    tri_grid: dict[tuple[int, int], list[int]] = defaultdict(list)
    oversized: list[int] = []
    for pa, pb, pc in tris:
        ux, uy, uz = pb[0] - pa[0], pb[1] - pa[1], pb[2] - pa[2]
        vx, vy, vz = pc[0] - pa[0], pc[1] - pa[1], pc[2] - pa[2]
        nx, ny, nz = uy * vz - uz * vy, uz * vx - ux * vz, ux * vy - uy * vx
        ln = math.sqrt(nx * nx + ny * ny + nz * nz)
        if ln > 1e-6 and ny / ln > 0.5:
            tbb: BBox6 = (
                min(pa[0], pb[0], pc[0]),
                max(pa[0], pb[0], pc[0]),
                min(pa[1], pb[1], pc[1]),
                max(pa[1], pb[1], pc[1]),
                min(pa[2], pb[2], pc[2]),
                max(pa[2], pb[2], pc[2]),
            )
            ti = len(up_tris)
            up_tris.append(((pa, pb, pc), tbb))
            ix0, ix1 = math.floor(tbb[0] / cell_size), math.floor(tbb[1] / cell_size)
            iz0, iz1 = math.floor(tbb[4] / cell_size), math.floor(tbb[5] / cell_size)
            if (ix1 - ix0 + 1) * (iz1 - iz0 + 1) > OVERSIZED_CELL_LIMIT:
                oversized.append(ti)
            else:
                for ix in range(ix0, ix1 + 1):
                    for iz in range(iz0, iz1 + 1):
                        tri_grid[(ix, iz)].append(ti)
    return up_tris, tri_grid, oversized


def has_intra_vertical_overlap(
    up_tris: list[TriEntry],
    tri_grid: dict[tuple[int, int], list[int]],
    oversized: list[int],
    *,
    cell_size: float = DEFAULT_CELL_SIZE,
    gap: float = DEFAULT_VERTICAL_GAP,
) -> bool:
    """Detect intra-mesh vertical overlap in O(1) extra memory (no global pair set).

    Skips flat entities and flat buckets immediately, uses height-sorted
    bisection inside mixed-elevation buckets, and deduplicates multi-cell
    triangle pairs via the canonical first shared cell of their XZ overlap.
    """
    if len(up_tris) < 2:
        return False
    global_ymin = min(tbb[2] for _, tbb in up_tris)
    global_ymax = max(tbb[3] for _, tbb in up_tris)
    if global_ymax - global_ymin <= gap:
        return False

    for (ix, iz), bucket in tri_grid.items():
        if len(bucket) < 2:
            continue
        b_ymin = min(up_tris[ti][1][2] for ti in bucket)
        b_ymax = max(up_tris[ti][1][3] for ti in bucket)
        if b_ymax - b_ymin <= gap:
            continue
        by_ymax = sorted((up_tris[ti][1][3], ti) for ti in bucket)
        ymax_keys = [k for k, _ in by_ymax]
        for ti in bucket:
            ta, bba = up_tris[ti]
            start = bisect_right(ymax_keys, bba[2] + gap)
            for k in range(start, len(by_ymax)):
                tj = by_ymax[k][1]
                if tj == ti:
                    continue
                tb, bbb = up_tris[tj]
                # Avoid testing mutually-spanning pairs twice.
                if tj < ti and bba[3] > bbb[2] + gap:
                    continue
                if (
                    min(bba[1], bbb[1]) - max(bba[0], bbb[0]) <= 1e-4
                    or min(bba[5], bbb[5]) - max(bba[4], bbb[4]) <= 1e-4
                ):
                    continue
                if (
                    math.floor(max(bba[0], bbb[0]) / cell_size) != ix
                    or math.floor(max(bba[4], bbb[4]) / cell_size) != iz
                ):
                    continue
                if tris_vertical_overlap(ta, tb, gap=gap):
                    return True

    if oversized:
        for ti in oversized:
            ta, bba = up_tris[ti]
            for tj in range(len(up_tris)):
                if ti == tj:
                    continue
                tb, bbb = up_tris[tj]
                if (
                    min(bba[1], bbb[1]) - max(bba[0], bbb[0]) <= 1e-4
                    or min(bba[5], bbb[5]) - max(bba[4], bbb[4]) <= 1e-4
                    or max(bba[3] - bbb[2], bbb[3] - bba[2]) <= gap
                ):
                    continue
                if tris_vertical_overlap(ta, tb, gap=gap):
                    return True
    return False


def geometry_digest(points: list[Point3], indices: list[int]) -> str:
    """Lossless canonical SHA-256 fingerprint of a mesh's vertices and triangle indices."""
    h = hashlib.sha256()
    h.update(struct.pack('<QQ', len(points), len(indices)))
    for x, y, z in points:
        fx = 0.0 if x == 0.0 else float(x)
        fy = 0.0 if y == 0.0 else float(y)
        fz = 0.0 if z == 0.0 else float(z)
        h.update(struct.pack('<ddd', fx, fy, fz))
    for idx in indices:
        h.update(struct.pack('<I', int(idx)))
    return h.hexdigest()
