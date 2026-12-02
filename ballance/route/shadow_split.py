"""Shadow-safe mesh partitioning, plane clipping, and CKMesh 65k vertex chunking.

Virtools TT Simple Shadow / TT RealShadowMapping test each Shadow entity's
world AABB and project planar XZ UVs onto every vertex of its mesh. Keeping
vertically overlapping or elevation-separated fragments in distinct meshes
(subdividing single long/stacked hazardous pieces and checking AABB bleed
order-independently against both same-sector and cross-sector/module receivers)
prevents ball shadows from bleeding onto upper/lower decks while respecting
the 65,535-vertex 16-bit CKMesh limit.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path
from typing import TYPE_CHECKING

from ..core import shadow as shadow_geom
from ..core.obj import (
    MAX_MESH_VERTICES,
    Box,
    FaceRecord,
    Mesh,
    append_faces,
    decimal,
    extract_faces,
    mesh_bbox,
    pack_tagged_meshes,
    unit,
)
from ..game.catalog import SHADOW_RULES
from ..kit.pieces import block as _block_extra
from .assets import Assets
from .clashes import placed_box
from .modules import MODULE_FLOORS

if TYPE_CHECKING:
    from .layout import Layout, Sector

SHADOW_PAD = SHADOW_RULES['pad']
SHADOW_VERTICAL_GAP = SHADOW_RULES['vertical_gap']
SHADOW_HEIGHT_BAND = SHADOW_RULES['height_band']
SHADOW_BALL_HEIGHT = SHADOW_RULES['ball_height']


def _xz_overlap(a: Box, b: Box, pad: float = SHADOW_PAD) -> bool:
    return (min(a[1], b[1]) - max(a[0], b[0]) > -pad) and (
        min(a[5], b[5]) - max(a[4], b[4]) > -pad
    )


def _vertical_overlap(a: Box, b: Box) -> bool:
    return _xz_overlap(a, b) and (
        abs(a[3] - b[3]) > SHADOW_VERTICAL_GAP or abs(a[2] - b[2]) > SHADOW_VERTICAL_GAP
    )


def aabb_shadow_hazard(a: Box, b: Box) -> bool:
    """True if overlapping chunks let a ball on the lower bleed shadow upward onto the higher."""
    if not _xz_overlap(a, b):
        return False
    if a[3] > b[3] + SHADOW_VERTICAL_GAP and a[2] <= b[3] + SHADOW_BALL_HEIGHT:
        return True
    if b[3] > a[3] + SHADOW_VERTICAL_GAP and b[2] <= a[3] + SHADOW_BALL_HEIGHT:
        return True
    return False


def _union_bbox(a: Box, b: Box) -> Box:
    return (
        min(a[0], b[0]),
        max(a[1], b[1]),
        min(a[2], b[2]),
        max(a[3], b[3]),
        min(a[4], b[4]),
        max(a[5], b[5]),
    )


def _face_tris(pts: list[tuple[float, float, float]]) -> list[shadow_geom.Tri3]:
    if len(pts) < 3:
        return []
    return [(pts[0], pts[k], pts[k + 1]) for k in range(1, len(pts) - 1)]


def face_upward_tris(pts: list[tuple[float, float, float]]) -> list[shadow_geom.Tri3]:
    up: list[shadow_geom.Tri3] = []
    for pa, pb, pc in _face_tris(pts):
        ux, uy, uz = pb[0] - pa[0], pb[1] - pa[1], pb[2] - pa[2]
        vx, vy, vz = pc[0] - pa[0], pc[1] - pa[1], pc[2] - pa[2]
        nx, ny, nz = uy * vz - uz * vy, uz * vx - ux * vz, ux * vy - uy * vx
        ln = math.sqrt(nx * nx + ny * ny + nz * nz)
        if ln > 1e-6 and ny / ln > 0.5:
            up.append((pa, pb, pc))
    return up


_face_upward_tris = face_upward_tris


def mesh_has_vertical_overlap(mesh: Mesh) -> bool:
    """Exact upward-face XZ vertical overlap check shared with extract.check."""
    tris: list[shadow_geom.Tri3] = []
    for _mat, _keys, pts in extract_faces(mesh):
        tris.extend(_face_tris(pts))
    if len(tris) < 2:
        return False
    up_tris, tri_grid, oversized = shadow_geom.index_upward_triangles(tris)
    return shadow_geom.has_intra_vertical_overlap(
        up_tris, tri_grid, oversized, gap=SHADOW_VERTICAL_GAP
    )


def split_overlapping_faces(faces: list[FaceRecord]) -> list[Mesh]:
    """Split faces known to have intra-mesh vertical overlap into verified overlap-free sub-meshes."""
    by_y: dict[int, list[FaceRecord]] = {}
    for face in faces:
        pts = face[2]
        y_mean = sum(p[1] for p in pts) / len(pts)
        by_y.setdefault(math.floor(y_mean / SHADOW_VERTICAL_GAP), []).append(face)

    out: list[Mesh] = []
    for y_key in sorted(by_y):
        group = by_y[y_key]
        ym = Mesh()
        append_faces(ym, group)
        if not ym.face_count:
            continue
        if not mesh_has_vertical_overlap(ym):
            out.append(ym)
            continue
        layers_faces: list[list[FaceRecord]] = []
        layers_up_tris: list[list[shadow_geom.Tri3]] = []
        for face in group:
            f_up = _face_upward_tris(face[2])
            placed = False
            for lf, lu in zip(layers_faces, layers_up_tris):
                if not f_up or not any(
                    shadow_geom.tris_vertical_overlap(ta, tb, gap=SHADOW_VERTICAL_GAP)
                    for ta in f_up
                    for tb in lu
                ):
                    lf.append(face)
                    lu.extend(f_up)
                    placed = True
                    break
            if not placed:
                layers_faces.append([face])
                layers_up_tris.append(list(f_up))
        for lf in layers_faces:
            lm = Mesh()
            append_faces(lm, lf)
            if lm.face_count:
                out.append(lm)
    return out


def _parse_corner(
    key: tuple[str, str, str],
) -> tuple[tuple[float, float, float], tuple[float, float], tuple[float, float, float], tuple[str, str, str]]:
    px, py, pz = (float(v) for v in key[0].split()[1:4])
    u, v = (float(val) for val in key[1].split()[1:3])
    nx, ny, nz = (float(val) for val in key[2].split()[1:4])
    return ((px, py, pz), (u, v), (nx, ny, nz), key)


def _format_corner_key(
    pos: tuple[float, float, float],
    uv: tuple[float, float],
    norm: tuple[float, float, float],
) -> tuple[str, str, str]:
    un = tuple(round(v, 6) for v in unit(norm))
    return (
        'v ' + ' '.join(map(decimal, pos)),
        'vt ' + ' '.join(map(decimal, uv)),
        'vn ' + ' '.join(map(decimal, un)),
    )


def _clip_face_by_plane(
    face: FaceRecord,
    axis: int,
    cut: float,
) -> tuple[list[FaceRecord], list[FaceRecord]]:
    """Geometrically split one face along pos[axis] == cut, preserving winding, UVs, and normals."""
    mat, keys, pts = face
    ds = [p[axis] - cut for p in pts]
    if all(d <= 1e-6 for d in ds):
        return ([face], [])
    if all(d >= -1e-6 for d in ds):
        return ([], [face])

    corners = [_parse_corner(k) for k in keys]
    low_poly: list[tuple] = []
    high_poly: list[tuple] = []
    n = len(corners)

    def _interp(a: tuple, b: tuple, t: float) -> tuple:
        pa, uva, na, _ = a
        pb, uvb, nb, _ = b
        ip = [
            pa[0] + t * (pb[0] - pa[0]),
            pa[1] + t * (pb[1] - pa[1]),
            pa[2] + t * (pb[2] - pa[2]),
        ]
        ip[axis] = cut
        ip_t = (ip[0], ip[1], ip[2])
        iuv = (uva[0] + t * (uvb[0] - uva[0]), uva[1] + t * (uvb[1] - uva[1]))
        inorm = unit(
            (
                na[0] + t * (nb[0] - na[0]),
                na[1] + t * (nb[1] - na[1]),
                na[2] + t * (nb[2] - na[2]),
            ),
            fallback=na,
        )
        return (ip_t, iuv, inorm, _format_corner_key(ip_t, iuv, inorm))

    for i in range(n):
        cur = corners[i]
        nxt = corners[(i + 1) % n]
        dc = ds[i]
        dn = ds[(i + 1) % n]
        if dc <= 1e-6:
            low_poly.append(cur)
        if dc >= -1e-6:
            high_poly.append(cur)
        if (dc < -1e-6 and dn > 1e-6) or (dc > 1e-6 and dn < -1e-6):
            t = dc / (dc - dn)
            mid = _interp(cur, nxt, t)
            low_poly.append(mid)
            high_poly.append(mid)

    def _fan(poly: list[tuple]) -> list[FaceRecord]:
        dedup: list[tuple] = []
        for c in poly:
            if not dedup or any(abs(c[0][a] - dedup[-1][0][a]) > 1e-7 for a in range(3)):
                dedup.append(c)
        if len(dedup) > 1 and all(abs(dedup[0][0][a] - dedup[-1][0][a]) <= 1e-7 for a in range(3)):
            dedup.pop()
        if len(dedup) < 3:
            return []
        tris_out: list[FaceRecord] = []
        c0 = dedup[0]
        for k in range(1, len(dedup) - 1):
            c1, c2 = dedup[k], dedup[k + 1]
            p0, p1, p2 = c0[0], c1[0], c2[0]
            ux, uy, uz = p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]
            vx, vy, vz = p2[0] - p0[0], p2[1] - p0[1], p2[2] - p0[2]
            cx, cy, cz = uy * vz - uz * vy, uz * vx - ux * vz, ux * vy - uy * vx
            if cx * cx + cy * cy + cz * cz <= 1e-12:
                continue
            tris_out.append((mat, [c0[3], c1[3], c2[3]], [p0, p1, p2]))
        return tris_out

    return (_fan(low_poly), _fan(high_poly))


def clip_mesh_by_plane(mesh: Mesh, axis: int, cut: float) -> list[Mesh]:
    """Split a Mesh geometrically into <= cut and >= cut sub-meshes if cut divides it."""
    faces = extract_faces(mesh)
    low_faces: list[FaceRecord] = []
    high_faces: list[FaceRecord] = []
    for face in faces:
        lf, hf = _clip_face_by_plane(face, axis, cut)
        low_faces.extend(lf)
        high_faces.extend(hf)
    if not low_faces or not high_faces:
        return [mesh]
    out: list[Mesh] = []
    for group in (low_faces, high_faces):
        sub = Mesh()
        append_faces(sub, group)
        if sub.face_count:
            out.append(sub)
    return out


def _upward_y_range(mesh: Mesh) -> tuple[float, float] | None:
    ys: list[float] = []
    for _mat, _keys, pts in extract_faces(mesh):
        for tri in _face_upward_tris(pts):
            for p in tri:
                ys.append(p[1])
    return (min(ys), max(ys)) if ys else None


def _clip_sloped_hazards(meshes: list[Mesh], opposing_bbs: list[Box]) -> list[Mesh]:
    """Split long/sloped faces that straddle an opposing receiver's shadow bleed ceiling."""
    if not opposing_bbs:
        return meshes
    current = list(meshes)
    for obb in opposing_bbs:
        y_cut = obb[3] + SHADOW_BALL_HEIGHT + 0.05
        nxt: list[Mesh] = []
        for sm in current:
            sbb = mesh_bbox(sm)
            if sbb is None or not aabb_shadow_hazard(sbb, obb):
                nxt.append(sm)
                continue
            if not (sbb[3] > obb[3] + SHADOW_VERTICAL_GAP and sbb[2] <= obb[3] + SHADOW_BALL_HEIGHT):
                nxt.append(sm)
                continue
            up_range = _upward_y_range(sm)
            if up_range is not None and (up_range[1] - up_range[0] > 1.0) and (
                up_range[0] < y_cut - 0.05 and up_range[1] > y_cut + 0.05
            ):
                nxt.extend(clip_mesh_by_plane(sm, 1, y_cut))
            elif (sbb[3] - sbb[2] > 6.5) and (sbb[2] < y_cut - 0.05 and sbb[3] > y_cut + 0.05):
                pieces = [sm]
                for axis, edge in ((0, obb[0]), (0, obb[1]), (2, obb[4]), (2, obb[5])):
                    step: list[Mesh] = []
                    for piece in pieces:
                        pbb = mesh_bbox(piece)
                        if pbb is not None and aabb_shadow_hazard(pbb, obb):
                            step.extend(clip_mesh_by_plane(piece, axis, edge))
                        else:
                            step.append(piece)
                    pieces = step
                for piece in pieces:
                    pbb = mesh_bbox(piece)
                    if pbb is not None and aabb_shadow_hazard(pbb, obb) and (
                        pbb[2] < y_cut - 0.05 and pbb[3] > y_cut + 0.05
                    ):
                        nxt.extend(clip_mesh_by_plane(piece, 1, y_cut))
                    else:
                        nxt.append(piece)
            else:
                nxt.append(sm)
        current = nxt
    return current


def subdivide_fragment_mesh(mesh: Mesh, xz_cell: float = 5.0) -> list[Mesh]:
    """Subdivide a hazardous fragment into compact, verified overlap-free XZ/elevation sub-meshes."""
    faces = extract_faces(mesh)
    if len(faces) <= 1:
        return [mesh]
    by_xz: dict[tuple[int, int], list[FaceRecord]] = {}
    for face in faces:
        pts = face[2]
        cx = sum(p[0] for p in pts) / len(pts)
        cz = sum(p[2] for p in pts) / len(pts)
        by_xz.setdefault((math.floor(cx / xz_cell), math.floor(cz / xz_cell)), []).append(face)
    out: list[Mesh] = []
    for cell_key in sorted(by_xz):
        cell_faces = by_xz[cell_key]
        sub = Mesh()
        append_faces(sub, cell_faces)
        if mesh_has_vertical_overlap(sub):
            out.extend(split_overlapping_faces(cell_faces))
        elif sub.face_count:
            out.append(sub)
    return out if len(out) > 1 else [mesh]


def sector_raw_fragments(sector: Sector) -> list[tuple[tuple, Mesh, Box, int]]:
    fragments: list[tuple[tuple, Mesh, Box, int]] = []
    for floors in sector.floors:
        pieces = getattr(floors, 'pieces', None)
        if pieces and len(pieces) > 1:
            for piece in pieces:
                probe = Mesh()
                floors.build(probe, pieces=[piece])
                bb = mesh_bbox(probe)
                if bb is not None:
                    fragments.append((('floor_piece', (floors, piece)), probe, bb, probe.count))
        else:
            probe = Mesh()
            floors.build(probe)
            bb = mesh_bbox(probe)
            if bb is not None:
                fragments.append((('floors', floors), probe, bb, probe.count))
    for extra in sector.extras:
        function, (x, z), *rest = extra
        if function is _block_extra:
            continue
        probe = Mesh()
        function(probe, x, z, *rest)
        bb = mesh_bbox(probe)
        if bb is not None:
            fragments.append((('extra', extra), probe, bb, probe.count))
    return fragments


_sector_raw_fragments = sector_raw_fragments


def _canon_float_hex(v: float) -> str:
    fv = float(v)
    return (0.0 if fv == 0.0 else fv).hex()


def level_shadow_receivers(
    layout: Layout, assets: Assets | None
) -> tuple[list[list[Box]], list[list[list[str]]]]:
    """Compute per-sector external Shadow receiver boxes (other sectors + Shadow
    module floors/markers) and lossless canonical cache-key context."""
    sector_bbs: list[list[Box]] = [
        [bb for _, _, bb, _ in _sector_raw_fragments(sec)] for sec in layout.sectors
    ]
    module_bbs: list[Box] = []
    if assets is not None and assets.game:
        for part in layout.parts:
            for kind, _sec, position, turn in part.module_floors:
                for mf in MODULE_FLOORS.get(kind, ()):
                    if mf.visible and 'Shadow' in mf.groups:
                        mesh_file = assets.out / assets.mesh(mf.name)
                        if mesh_file.is_file():
                            box = placed_box(mesh_file, position, turn)
                            if box is not None:
                                module_bbs.append(box)
            for kind, position, turn in part.marks:
                if kind in ('Floor_Start', 'Floor_Checkpoint'):
                    mesh_file = assets.out / assets.mesh(kind)
                    if mesh_file.is_file():
                        box = placed_box(mesh_file, position, turn)
                        if box is not None:
                            module_bbs.append(box)

    external_per_sector: list[list[Box]] = []
    contexts: list[list[list[str]]] = []
    for idx, own_bbs in enumerate(sector_bbs):
        others = [
            bb for oidx, bbs in enumerate(sector_bbs) if oidx != idx for bb in bbs
        ] + module_bbs
        if not own_bbs or not others:
            external_per_sector.append([])
            contexts.append([])
            continue
        sec_bb = own_bbs[0]
        for bb in own_bbs[1:]:
            sec_bb = _union_bbox(sec_bb, bb)
        relevant = [bb for bb in others if _xz_overlap(sec_bb, bb)]
        external_per_sector.append(relevant)
        contexts.append(sorted([_canon_float_hex(v) for v in bb] for bb in relevant))
    return external_per_sector, contexts


@dataclass
class _FloorChunk:
    indices: list[int]
    box: Box
    top_lo: float
    top_hi: float
    bot_lo: float
    bot_hi: float
    vertex_count: int


def _grid_cells(box: Box, cell_size: float) -> list[tuple[int, int]]:
    ix0 = int((box[0] - SHADOW_PAD) // cell_size)
    ix1 = int((box[1] + SHADOW_PAD) // cell_size)
    iz0 = int((box[4] - SHADOW_PAD) // cell_size)
    iz1 = int((box[5] + SHADOW_PAD) // cell_size)
    return [(ix, iz) for ix in range(ix0, ix1 + 1) for iz in range(iz0, iz1 + 1)]


def _index_boxes(boxes: list[Box], cell_size: float) -> dict[tuple[int, int], list[int]]:
    grid: dict[tuple[int, int], list[int]] = {}
    for index, box in enumerate(boxes):
        for cell in _grid_cells(box, cell_size):
            grid.setdefault(cell, []).append(index)
    return grid


def _query_grid(grid: dict[tuple[int, int], list[int]], box: Box, cell_size: float) -> set[int]:
    if not grid:
        return set()
    nearby: set[int] = set()
    for cell in _grid_cells(box, cell_size):
        nearby.update(grid.get(cell, ()))
    return nearby


def _introduces_hazard(cand_box: Box, chunk_box: Box, frag_box: Box, other_box: Box) -> bool:
    return aabb_shadow_hazard(cand_box, other_box) and not (
        aabb_shadow_hazard(chunk_box, other_box) and aabb_shadow_hazard(frag_box, other_box)
    )


def _subdivide_hazardous_fragments(
    raw_fragments: list[tuple[tuple, Mesh, Box, int]],
    external_boxes: list[Box],
) -> list[tuple[tuple, Box, int]]:
    raw_boxes = [box for _, _, box, _ in raw_fragments]
    fragments: list[tuple[tuple, Box, int]] = []
    for frag_idx, (spec, probe, frag_box, frag_verts) in enumerate(raw_fragments):
        needs_subdivide = (
            mesh_has_vertical_overlap(probe)
            or any(
                other_idx != frag_idx and aabb_shadow_hazard(frag_box, other_box)
                for other_idx, other_box in enumerate(raw_boxes)
            )
            or any(aabb_shadow_hazard(frag_box, ext_box) for ext_box in external_boxes)
        )
        if not needs_subdivide:
            fragments.append((spec, frag_box, frag_verts))
            continue

        sub_meshes = subdivide_fragment_mesh(probe, xz_cell=5.0)
        opposing = [box for idx, box in enumerate(raw_boxes) if idx != frag_idx] + external_boxes
        refined: list[Mesh] = []
        for sub_mesh in sub_meshes:
            sub_box = mesh_bbox(sub_mesh)
            if sub_box is None:
                continue
            if (sub_box[3] - sub_box[2] > 6.5) and any(
                aabb_shadow_hazard(sub_box, opp_box) for opp_box in opposing
            ):
                refined.extend(subdivide_fragment_mesh(sub_mesh, xz_cell=2.5))
            else:
                refined.append(sub_mesh)
        for sub_mesh in _clip_sloped_hazards(refined, opposing):
            sub_box = mesh_bbox(sub_mesh)
            if sub_box is not None:
                fragments.append((('mesh', sub_mesh), sub_box, sub_mesh.count))
    return fragments


def _emit_fragment_items(items: list[tuple]) -> Mesh:
    mesh = Mesh()
    for kind, item in items:
        if kind == 'floors':
            item.build(mesh)
        elif kind == 'floor_piece':
            floors_obj, piece_obj = item
            floors_obj.build(mesh, pieces=[piece_obj])
        elif kind == 'mesh':
            append_faces(mesh, extract_faces(item))
        else:
            fn, (x, z), *rest = item
            fn(mesh, x, z, *rest)
    return mesh


def _pack_shadow_chunks(
    fragments: list[tuple[tuple, Box, int]],
    frag_grid: dict[tuple[int, int], list[int]],
    ext_boxes: list[Box],
    ext_grid: dict[tuple[int, int], list[int]],
    cell_size: float,
    max_vertices: int,
) -> list[_FloorChunk]:
    chunks: list[_FloorChunk] = []
    chunk_of: dict[int, int] = {}
    for frag_idx, (_spec, frag_box, frag_verts) in enumerate(fragments):
        placed = False
        for chunk_idx, chunk in enumerate(chunks):
            if chunk.vertex_count + frag_verts > max_vertices:
                continue
            next_top_lo = min(chunk.top_lo, frag_box[3])
            next_top_hi = max(chunk.top_hi, frag_box[3])
            next_bot_lo = min(chunk.bot_lo, frag_box[2])
            next_bot_hi = max(chunk.bot_hi, frag_box[2])
            if (
                (next_top_hi - next_top_lo) > SHADOW_HEIGHT_BAND
                or (next_bot_hi - next_bot_lo) > SHADOW_HEIGHT_BAND
            ):
                continue
            if any(_vertical_overlap(frag_box, fragments[idx][1]) for idx in chunk.indices):
                continue
            cand_box = _union_bbox(chunk.box, frag_box)
            checked_chunks = {chunk_idx}
            hazard = False
            for other_idx, other_chunk in enumerate(chunks):
                if other_idx == chunk_idx:
                    continue
                if _introduces_hazard(cand_box, chunk.box, frag_box, other_chunk.box):
                    hazard = True
                    break
                checked_chunks.add(other_idx)
            if not hazard:
                for other_frag in _query_grid(frag_grid, cand_box, cell_size):
                    if other_frag == frag_idx or chunk_of.get(other_frag) in checked_chunks:
                        continue
                    if _introduces_hazard(cand_box, chunk.box, frag_box, fragments[other_frag][1]):
                        hazard = True
                        break
            if not hazard:
                for ext_idx in _query_grid(ext_grid, cand_box, cell_size):
                    if _introduces_hazard(cand_box, chunk.box, frag_box, ext_boxes[ext_idx]):
                        hazard = True
                        break
            if hazard:
                continue
            chunk.indices.append(frag_idx)
            chunk.box = cand_box
            chunk.top_lo, chunk.top_hi = next_top_lo, next_top_hi
            chunk.bot_lo, chunk.bot_hi = next_bot_lo, next_bot_hi
            chunk.vertex_count += frag_verts
            chunk_of[frag_idx] = chunk_idx
            placed = True
            break
        if not placed:
            chunk_of[frag_idx] = len(chunks)
            chunks.append(
                _FloorChunk(
                    indices=[frag_idx],
                    box=frag_box,
                    top_lo=frag_box[3],
                    top_hi=frag_box[3],
                    bot_lo=frag_box[2],
                    bot_hi=frag_box[2],
                    vertex_count=frag_verts,
                )
            )
    return chunks


def split_sector_floors(
    sector: Sector,
    external_receivers: list[Box] | None = None,
    *,
    max_vertices: int = MAX_MESH_VERTICES,
) -> list[Mesh]:
    """Partition a sector's floors into shadow-safe, vertex-bounded chunks."""
    ext_boxes = list(external_receivers) if external_receivers else []
    raw_fragments = _sector_raw_fragments(sector)
    if not raw_fragments:
        return [Mesh()]

    fragments = _subdivide_hazardous_fragments(raw_fragments, ext_boxes)
    if not fragments:
        return [Mesh()]

    cell_size = 20.0
    frag_grid = _index_boxes([box for _, box, _ in fragments], cell_size)
    ext_grid = _index_boxes(ext_boxes, cell_size)

    all_y_top = [box[3] for _, box, _ in fragments]
    all_y_bot = [box[2] for _, box, _ in fragments]
    total_verts = sum(verts for _, _, verts in fragments)
    if (
        total_verts <= max_vertices
        and (max(all_y_top) - min(all_y_top)) <= SHADOW_HEIGHT_BAND
        and (max(all_y_bot) - min(all_y_bot)) <= SHADOW_HEIGHT_BAND
    ):
        whole_box = fragments[0][1]
        for _, frag_box, _ in fragments[1:]:
            whole_box = _union_bbox(whole_box, frag_box)
        any_hazard = any(
            aabb_shadow_hazard(whole_box, ext_boxes[ext_idx])
            for ext_idx in _query_grid(ext_grid, whole_box, cell_size)
        )
        if not any_hazard:
            for i, (_, box_i, _) in enumerate(fragments):
                if any(
                    j > i and _vertical_overlap(box_i, fragments[j][1])
                    for j in _query_grid(frag_grid, box_i, cell_size)
                ):
                    any_hazard = True
                    break
        if not any_hazard:
            whole = _emit_fragment_items([spec for spec, _, _ in fragments])
            if not mesh_has_vertical_overlap(whole):
                return [whole]

    chunks = _pack_shadow_chunks(fragments, frag_grid, ext_boxes, ext_grid, cell_size, max_vertices)
    emitted: list[Mesh] = []
    for chunk in chunks:
        mesh = _emit_fragment_items([fragments[i][0] for i in chunk.indices])
        if mesh_has_vertical_overlap(mesh):
            emitted.extend(split_overlapping_faces(extract_faces(mesh)))
        else:
            emitted.append(mesh)
    return emitted


def split_shadow_mesh(
    mesh: Mesh,
    external_receivers: list[Box] | None = None,
    *,
    max_vertices: int = MAX_MESH_VERTICES,
) -> list[Mesh]:
    """Partition an arbitrary world-space Shadow mesh into overlap-free, vertex-bounded chunks."""
    if mesh.face_count == 0:
        return []
    bb = mesh_bbox(mesh)
    if bb is None:
        return []
    ext_boxes = list(external_receivers) if external_receivers else []
    raw_fragments = [(('mesh', mesh), mesh, bb, mesh.count)]
    fragments = _subdivide_hazardous_fragments(raw_fragments, ext_boxes)
    if not fragments:
        return []

    cell_size = 20.0
    frag_grid = _index_boxes([box for _, box, _ in fragments], cell_size)
    ext_grid = _index_boxes(ext_boxes, cell_size)
    chunks = _pack_shadow_chunks(fragments, frag_grid, ext_boxes, ext_grid, cell_size, max_vertices)

    emitted: list[Mesh] = []
    for chunk in chunks:
        combined = _emit_fragment_items([fragments[i][0] for i in chunk.indices])
        parts = (
            split_overlapping_faces(extract_faces(combined))
            if mesh_has_vertical_overlap(combined)
            else [combined]
        )
        for part in parts:
            if part.face_count:
                emitted.extend(part.split(max_vertices))
    return emitted


def write_chunked(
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


def write_tagged_chunked(
    items: list[tuple[list[str], Mesh]],
    stem: str,
    index: int,
    out: Path,
    max_vertices: int = MAX_MESH_VERTICES,
) -> tuple[list[str], dict[str, list[str]]]:
    """Pack tagged sub-meshes into <= max_vertices chunks and record exact per-chunk owner IDs."""
    files: list[str] = []
    owners_map: dict[str, list[str]] = {}
    for chunk_idx, (chunk, owners) in enumerate(pack_tagged_meshes(items, max_vertices), start=1):
        fname = f'{stem}{index}.obj' if chunk_idx == 1 else f'{stem}{index}_{chunk_idx:02d}.obj'
        chunk.write(out / fname)
        files.append(fname)
        owners_map[fname] = owners
    return files, owners_map
