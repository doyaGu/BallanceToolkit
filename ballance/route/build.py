"""Writing a laid-out route as a level: the folder `nmo patch apply
--project <out>/manifest.json` turns into a level file."""

from __future__ import annotations

import json
import math
import sys
from pathlib import Path

from ..core.obj import MAX_MESH_VERTICES, Mesh, _unit, decimal
from ..core import project, shadow as shadow_geom
from ..game.materials import load_presets
from ..kit.pieces import block as _block_extra
from ..kit.railings import railing
from . import scenery
from . import attachments, motions
from .props import prepare as prepare_props
from .motion_stops import prepare as prepare_motion_stops
from .spaces import route_space, SCENERY_MARGIN
from .falls import write_fall_zones
from .assets import Assets, MissingMesh
from .clashes import clashes, _placed
from .layout import Layout, Sector
from .manifest import build_manifest, level_object
from .modules import MODULE_FLOORS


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


def _extract_mesh_faces(
    mesh: Mesh,
) -> list[tuple[str | None, list[tuple[str, str, str]], list[tuple[float, float, float]]]]:
    """Return [(material, corner_keys, xyz_points)] for every face in a Mesh."""
    by_idx: list[tuple[str, str, str] | None] = [None] * (mesh.count + 1)
    for key, idx in mesh.corners.items():
        by_idx[idx] = key
    faces: list[tuple[str | None, list[tuple[str, str, str]], list[tuple[float, float, float]]]] = []
    cur_mat: str | None = None
    for line in mesh.lines:
        if line.startswith('usemtl '):
            cur_mat = line[7:]
        elif line.startswith('f '):
            refs = [int(tok.split('/')[0]) for tok in line[2:].split()]
            keys = [by_idx[r] for r in refs if by_idx[r] is not None]
            if len(keys) < 3:
                continue
            pts = [
                tuple(float(v) for v in k[0].split()[1:4])
                for k in keys
            ]
            faces.append((cur_mat, keys, pts))
    return faces


def _append_mesh_faces(
    dst: Mesh,
    faces: list[tuple[str | None, list[tuple[str, str, str]], list[tuple[float, float, float]]]],
) -> None:
    for mat, keys, _pts in faces:
        if mat is not None and mat != dst.material:
            dst.lines.append(f'usemtl {mat}')
            dst.material = mat
        out_refs: list[int] = []
        for key in keys:
            if key not in dst.corners:
                dst.lines.append(key[0])
                dst.lines.append(key[1])
                dst.lines.append(key[2])
                dst.count += 1
                dst.corners[key] = dst.count
            out_refs.append(dst.corners[key])
        dst.lines.append('f ' + ' '.join(f'{r}/{r}/{r}' for r in out_refs))
        dst.face_count += 1


def _face_tris(pts: list[tuple[float, float, float]]) -> list[shadow_geom.Tri3]:
    if len(pts) < 3:
        return []
    return [(pts[0], pts[k], pts[k + 1]) for k in range(1, len(pts) - 1)]


def _face_upward_tris(pts: list[tuple[float, float, float]]) -> list[shadow_geom.Tri3]:
    up: list[shadow_geom.Tri3] = []
    for pa, pb, pc in _face_tris(pts):
        ux, uy, uz = pb[0] - pa[0], pb[1] - pa[1], pb[2] - pa[2]
        vx, vy, vz = pc[0] - pa[0], pc[1] - pa[1], pc[2] - pa[2]
        nx, ny, nz = uy * vz - uz * vy, uz * vx - ux * vz, ux * vy - uy * vx
        ln = math.sqrt(nx * nx + ny * ny + nz * nz)
        if ln > 1e-6 and ny / ln > 0.5:
            up.append((pa, pb, pc))
    return up


def _mesh_has_vertical_overlap(mesh: Mesh) -> bool:
    """Exact upward-face XZ vertical overlap check shared with extract.check."""
    tris: list[shadow_geom.Tri3] = []
    for _mat, _keys, pts in _extract_mesh_faces(mesh):
        tris.extend(_face_tris(pts))
    if len(tris) < 2:
        return False
    up_tris, tri_grid, oversized = shadow_geom.index_upward_triangles(tris)
    return shadow_geom.has_intra_vertical_overlap(
        up_tris, tri_grid, oversized, gap=SHADOW_VERTICAL_GAP
    )


def _split_overlapping_faces(
    faces: list[tuple[str | None, list[tuple[str, str, str]], list[tuple[float, float, float]]]],
) -> list[Mesh]:
    """Split a set of faces known to have intra-mesh vertical overlap into
    verified overlap-free sub-meshes."""
    # First pass: group by mean elevation band.
    by_y: dict[int, list] = {}
    for face in faces:
        pts = face[2]
        y_mean = sum(p[1] for p in pts) / len(pts)
        by_y.setdefault(math.floor(y_mean / SHADOW_VERTICAL_GAP), []).append(face)

    out: list[Mesh] = []
    for y_key in sorted(by_y):
        group = by_y[y_key]
        ym = Mesh()
        _append_mesh_faces(ym, group)
        if not ym.face_count:
            continue
        if not _mesh_has_vertical_overlap(ym):
            out.append(ym)
            continue
        # Fallback: greedy conflict-free layering using exact XZ triangle overlap.
        layers_faces: list[list] = []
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
            _append_mesh_faces(lm, lf)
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
    un = tuple(round(v, 6) for v in _unit(norm))
    return (
        'v ' + ' '.join(map(decimal, pos)),
        'vt ' + ' '.join(map(decimal, uv)),
        'vn ' + ' '.join(map(decimal, un)),
    )


def _clip_face_by_plane(
    face: tuple[str | None, list[tuple[str, str, str]], list[tuple[float, float, float]]],
    axis: int,
    cut: float,
) -> tuple[
    list[tuple[str | None, list[tuple[str, str, str]], list[tuple[float, float, float]]]],
    list[tuple[str | None, list[tuple[str, str, str]], list[tuple[float, float, float]]]],
]:
    """Geometrically split one face along coordinate plane pos[axis] == cut,
    preserving winding order and linearly interpolating positions, UVs, and normals."""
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
        inorm = _unit(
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

    def _fan(poly: list[tuple]) -> list:
        # Remove consecutive duplicate positions before fan-triangulation.
        dedup: list[tuple] = []
        for c in poly:
            if not dedup or any(abs(c[0][a] - dedup[-1][0][a]) > 1e-7 for a in range(3)):
                dedup.append(c)
        if len(dedup) > 1 and all(abs(dedup[0][0][a] - dedup[-1][0][a]) <= 1e-7 for a in range(3)):
            dedup.pop()
        if len(dedup) < 3:
            return []
        tris_out = []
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


def _clip_mesh_by_plane(mesh: Mesh, axis: int, cut: float) -> list[Mesh]:
    """Split a Mesh geometrically into <= cut and >= cut sub-meshes if cut divides it."""
    faces = _extract_mesh_faces(mesh)
    low_faces: list = []
    high_faces: list = []
    for face in faces:
        lf, hf = _clip_face_by_plane(face, axis, cut)
        low_faces.extend(lf)
        high_faces.extend(hf)
    if not low_faces or not high_faces:
        return [mesh]
    out: list[Mesh] = []
    for group in (low_faces, high_faces):
        sub = Mesh()
        _append_mesh_faces(sub, group)
        if sub.face_count:
            out.append(sub)
    return out


def _upward_y_range(mesh: Mesh) -> tuple[float, float] | None:
    ys: list[float] = []
    for _mat, _keys, pts in _extract_mesh_faces(mesh):
        for tri in _face_upward_tris(pts):
            for p in tri:
                ys.append(p[1])
    return (min(ys), max(ys)) if ys else None


def _clip_sloped_hazards(
    meshes: list[Mesh],
    opposing_bbs: list[tuple[float, float, float, float, float, float]],
) -> list[Mesh]:
    """Geometrically split long/sloped faces that straddle an opposing receiver's
    shadow bleed ceiling (y = obb.ymax + SHADOW_BALL_HEIGHT) or XZ boundary so
    upper clear regions get fmin.y strictly above the lower ball shadow ceiling."""
    if not opposing_bbs:
        return meshes
    current = list(meshes)
    for obb in opposing_bbs:
        y_cut = obb[3] + SHADOW_BALL_HEIGHT + 0.05
        nxt: list[Mesh] = []
        for sm in current:
            sbb = _mesh_bbox(sm)
            if sbb is None or not _aabb_shadow_hazard(sbb, obb):
                nxt.append(sm)
                continue
            if not (sbb[3] > obb[3] + SHADOW_VERTICAL_GAP and sbb[2] <= obb[3] + SHADOW_BALL_HEIGHT):
                nxt.append(sm)
                continue
            up_range = _upward_y_range(sm)
            if up_range is not None and (up_range[1] - up_range[0] > 1.0) and (
                up_range[0] < y_cut - 0.05 and up_range[1] > y_cut + 0.05
            ):
                nxt.extend(_clip_mesh_by_plane(sm, 1, y_cut))
            elif (sbb[3] - sbb[2] > 6.5) and (sbb[2] < y_cut - 0.05 and sbb[3] > y_cut + 0.05):
                # Tall non-flat fragment (e.g. vertical skirt or deep ramp) straddling y_cut:
                # isolate faces over obb's XZ edges first, then y_cut if still spanning.
                pieces = [sm]
                for axis, edge in ((0, obb[0]), (0, obb[1]), (2, obb[4]), (2, obb[5])):
                    step: list[Mesh] = []
                    for piece in pieces:
                        pbb = _mesh_bbox(piece)
                        if pbb is not None and _aabb_shadow_hazard(pbb, obb):
                            step.extend(_clip_mesh_by_plane(piece, axis, edge))
                        else:
                            step.append(piece)
                    pieces = step
                for piece in pieces:
                    pbb = _mesh_bbox(piece)
                    if pbb is not None and _aabb_shadow_hazard(pbb, obb) and (
                        pbb[2] < y_cut - 0.05 and pbb[3] > y_cut + 0.05
                    ):
                        nxt.extend(_clip_mesh_by_plane(piece, 1, y_cut))
                    else:
                        nxt.append(piece)
            else:
                nxt.append(sm)
        current = nxt
    return current


def _subdivide_fragment_mesh(mesh: Mesh, xz_cell: float = 5.0) -> list[Mesh]:
    """Subdivide a hazardous fragment (e.g. long sloping ramp or stacked extra)
    into compact, verified overlap-free XZ/elevation sub-meshes."""
    faces = _extract_mesh_faces(mesh)
    if len(faces) <= 1:
        return [mesh]
    by_xz: dict[tuple[int, int], list] = {}
    for face in faces:
        pts = face[2]
        cx = sum(p[0] for p in pts) / len(pts)
        cz = sum(p[2] for p in pts) / len(pts)
        by_xz.setdefault((math.floor(cx / xz_cell), math.floor(cz / xz_cell)), []).append(face)
    out: list[Mesh] = []
    for cell_key in sorted(by_xz):
        cell_faces = by_xz[cell_key]
        sub = Mesh()
        _append_mesh_faces(sub, cell_faces)
        if _mesh_has_vertical_overlap(sub):
            out.extend(_split_overlapping_faces(cell_faces))
        elif sub.face_count:
            out.append(sub)
    return out if len(out) > 1 else [mesh]


def _sector_raw_fragments(
    sector: Sector,
) -> list[tuple[tuple, Mesh, tuple[float, float, float, float, float, float], int]]:
    fragments: list[tuple[tuple, Mesh, tuple[float, float, float, float, float, float], int]] = []
    for floors in sector.floors:
        pieces = getattr(floors, 'pieces', None)
        if pieces and len(pieces) > 1:
            for piece in pieces:
                probe = Mesh()
                floors.build(probe, pieces=[piece])
                bb = _mesh_bbox(probe)
                if bb is not None:
                    fragments.append((('floor_piece', (floors, piece)), probe, bb, probe.count))
        else:
            probe = Mesh()
            floors.build(probe)
            bb = _mesh_bbox(probe)
            if bb is not None:
                fragments.append((('floors', floors), probe, bb, probe.count))
    for extra in sector.extras:
        function, (x, z), *rest = extra
        if function is _block_extra:
            continue
        probe = Mesh()
        function(probe, x, z, *rest)
        bb = _mesh_bbox(probe)
        if bb is not None:
            fragments.append((('extra', extra), probe, bb, probe.count))
    return fragments


def _canon_float_hex(v: float) -> str:
    fv = float(v)
    return (0.0 if fv == 0.0 else fv).hex()


def _level_shadow_receivers(
    layout: Layout, assets: Assets | None
) -> tuple[list[list[tuple[float, float, float, float, float, float]]], list[list[list[str]]]]:
    """Compute per-sector external Shadow receiver boxes (other sectors + Shadow
    module floors/markers) and lossless canonical cache-key context."""
    sector_bbs: list[list[tuple[float, float, float, float, float, float]]] = [
        [bb for _, _, bb, _ in _sector_raw_fragments(sec)] for sec in layout.sectors
    ]
    module_bbs: list[tuple[float, float, float, float, float, float]] = []
    if assets is not None and assets.game:
        for part in layout.parts:
            for kind, _sec, position, turn in part.module_floors:
                for mf in MODULE_FLOORS.get(kind, ()):
                    if mf.visible and 'Shadow' in mf.groups:
                        mesh_file = assets.out / assets.mesh(mf.name)
                        if mesh_file.is_file():
                            box = _placed(mesh_file, position, turn)
                            if box is not None:
                                module_bbs.append(box)
            for kind, position, turn in part.marks:
                if kind in ('Floor_Start', 'Floor_Checkpoint'):
                    mesh_file = assets.out / assets.mesh(kind)
                    if mesh_file.is_file():
                        box = _placed(mesh_file, position, turn)
                        if box is not None:
                            module_bbs.append(box)

    external_per_sector: list[list[tuple[float, float, float, float, float, float]]] = []
    contexts: list[list[list[str]]] = []
    for idx, own_bbs in enumerate(sector_bbs):
        others = [
            bb
            for oidx, bbs in enumerate(sector_bbs)
            if oidx != idx
            for bb in bbs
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
        contexts.append(
            sorted([_canon_float_hex(v) for v in bb] for bb in relevant)
        )
    return external_per_sector, contexts


def split_sector_floors(
    sector: Sector,
    external_receivers: list[tuple[float, float, float, float, float, float]] | None = None,
) -> list[Mesh]:
    """Partition a sector's floors into shadow-safe, vertex-bounded chunks.

    Virtools TT Simple Shadow / TT RealShadowMapping test each Shadow entity's
    world AABB and project planar XZ UVs onto every vertex of its mesh. Keeping
    vertically overlapping or elevation-separated fragments in distinct meshes
    (subdividing single long/stacked hazardous pieces and checking AABB bleed
    order-independently against both same-sector and cross-sector/module
    receivers) prevents ball shadows from bleeding onto upper/lower decks while
    respecting the 65,535-vertex CKMesh cap.
    """
    ext = list(external_receivers) if external_receivers else []
    raw_fragments = _sector_raw_fragments(sector)
    if not raw_fragments:
        return [Mesh()]

    # Subdivide any single fragment that ALREADY has internal vertical overlap or
    # an AABB shadow hazard against any other fragment or external receiver (e.g.
    # a long sloping road spanning an elevated crossing over another sector).
    raw_bbs = [bb for _, _, bb, _ in raw_fragments]
    fragments: list[tuple[tuple, tuple[float, float, float, float, float, float], int]] = []
    for fi, (spec, probe, fbb, fverts) in enumerate(raw_fragments):
        needs_subdivide = _mesh_has_vertical_overlap(probe)
        if not needs_subdivide:
            for oj, obb in enumerate(raw_bbs):
                if oj != fi and _aabb_shadow_hazard(fbb, obb):
                    needs_subdivide = True
                    break
        if not needs_subdivide:
            for obb in ext:
                if _aabb_shadow_hazard(fbb, obb):
                    needs_subdivide = True
                    break
        if needs_subdivide:
            sub_meshes = _subdivide_fragment_mesh(probe, xz_cell=5.0)
            opposing = [obb for oj, obb in enumerate(raw_bbs) if oj != fi] + ext
            # If any 5u slice still spans a hazard due to steep slope, refine to 2.5u.
            refined: list[Mesh] = []
            for sm in sub_meshes:
                sbb = _mesh_bbox(sm)
                if sbb is None:
                    continue
                if (sbb[3] - sbb[2] > 6.5) and any(_aabb_shadow_hazard(sbb, obb) for obb in opposing):
                    refined.extend(_subdivide_fragment_mesh(sm, xz_cell=2.5))
                else:
                    refined.append(sm)
            # Geometrically split any remaining long/sloped triangles that straddle an
            # opposing receiver's shadow ceiling (preserving interpolated UVs & normals).
            refined = _clip_sloped_hazards(refined, opposing)
            for sm in refined:
                sbb = _mesh_bbox(sm)
                if sbb is not None:
                    fragments.append((('mesh', sm), sbb, sm.count))
        else:
            fragments.append((spec, fbb, fverts))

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

    ext_grid: dict[tuple[int, int], list[int]] = {}
    for ei, bb in enumerate(ext):
        ix0 = int((bb[0] - SHADOW_PAD) // cell_size)
        ix1 = int((bb[1] + SHADOW_PAD) // cell_size)
        iz0 = int((bb[4] - SHADOW_PAD) // cell_size)
        iz1 = int((bb[5] + SHADOW_PAD) // cell_size)
        for ix in range(ix0, ix1 + 1):
            for iz in range(iz0, iz1 + 1):
                ext_grid.setdefault((ix, iz), []).append(ei)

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

    def _near_ext(bb: tuple[float, float, float, float, float, float]) -> set[int]:
        if not ext:
            return set()
        ix0 = int((bb[0] - SHADOW_PAD) // cell_size)
        ix1 = int((bb[1] + SHADOW_PAD) // cell_size)
        iz0 = int((bb[4] - SHADOW_PAD) // cell_size)
        iz1 = int((bb[5] + SHADOW_PAD) // cell_size)
        out_set: set[int] = set()
        for ix in range(ix0, ix1 + 1):
            for iz in range(iz0, iz1 + 1):
                out_set.update(ext_grid.get((ix, iz), ()))
        return out_set

    def _emit_items(items: list[tuple]) -> Mesh:
        mesh = Mesh()
        for kind, item in items:
            if kind == 'floors':
                item.build(mesh)
            elif kind == 'floor_piece':
                floors_obj, piece_obj = item
                floors_obj.build(mesh, pieces=[piece_obj])
            elif kind == 'mesh':
                _append_mesh_faces(mesh, _extract_mesh_faces(item))
            else:
                fn, (x, z), *rest = item
                fn(mesh, x, z, *rest)
        return mesh

    # Fast path: compact vertical band, under 65k vertex cap, zero vertical XZ
    # overlap, and zero cross-sector/module shadow bleed introduced by merging.
    all_y_top = [bb[3] for _, bb, _ in fragments]
    all_y_bot = [bb[2] for _, bb, _ in fragments]
    total_verts = sum(vc for _, _, vc in fragments)
    if (
        total_verts <= MAX_MESH_VERTICES
        and (max(all_y_top) - min(all_y_top)) <= SHADOW_HEIGHT_BAND
        and (max(all_y_bot) - min(all_y_bot)) <= SHADOW_HEIGHT_BAND
    ):
        whole_bb = fragments[0][1]
        for _, fbb, _ in fragments[1:]:
            whole_bb = _union_bbox(whole_bb, fbb)
        any_hazard = any(
            _aabb_shadow_hazard(whole_bb, ext[ei]) for ei in _near_ext(whole_bb)
        )
        if not any_hazard:
            for i, (_, bi, _) in enumerate(fragments):
                for j in _near_indices(bi):
                    if j > i and _vertical_overlap(bi, fragments[j][1]):
                        any_hazard = True
                        break
                if any_hazard:
                    break
        if not any_hazard:
            whole = _emit_items([spec for spec, _, _ in fragments])
            if not _mesh_has_vertical_overlap(whole):
                return [whole]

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
            # Check against formed chunks, remaining unplaced fragments, AND
            # external cross-sector/module receivers so merging never introduces
            # upward shadow bleed for any fragment that was previously clean.
            hazard = False
            checked_chunks: set[int] = {idx}
            for oidx, och in enumerate(chunks):
                if oidx == idx:
                    continue
                obb = och[1]
                if _aabb_shadow_hazard(cand_bb, obb) and not (
                    _aabb_shadow_hazard(cbb, obb) and _aabb_shadow_hazard(fbb, obb)
                ):
                    hazard = True
                    break
                checked_chunks.add(oidx)
            if not hazard:
                for ofi in _near_indices(cand_bb):
                    if ofi == fi or chunk_of.get(ofi) in checked_chunks:
                        continue
                    obb = fragments[ofi][1]
                    if _aabb_shadow_hazard(cand_bb, obb) and not (
                        _aabb_shadow_hazard(cbb, obb) and _aabb_shadow_hazard(fbb, obb)
                    ):
                        hazard = True
                        break
            if not hazard:
                for ei in _near_ext(cand_bb):
                    obb = ext[ei]
                    if _aabb_shadow_hazard(cand_bb, obb) and not (
                        _aabb_shadow_hazard(cbb, obb) and _aabb_shadow_hazard(fbb, obb)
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

    emitted: list[Mesh] = []
    for ch in chunks:
        mesh = _emit_items([fragments[i][0] for i in ch[0]])
        if _mesh_has_vertical_overlap(mesh):
            emitted.extend(_split_overlapping_faces(_extract_mesh_faces(mesh)))
        else:
            emitted.append(mesh)
    return emitted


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


def _write_tagged_chunked(
    items: list[tuple[list[str], Mesh]],
    stem: str,
    index: int,
    out: Path,
    max_vertices: int | None = None,
) -> tuple[list[str], dict[str, list[str]]]:
    """Pack tagged sub-meshes into <= max_vertices chunks and record exact per-chunk owner IDs."""
    limit = MAX_MESH_VERTICES if max_vertices is None else max_vertices
    chunks: list[tuple[Mesh, set[str]]] = []
    cur_mesh = Mesh()
    cur_owners: set[str] = set()
    for owner_ids, sub in items:
        if not sub.count:
            continue
        if sub.count > limit:
            if cur_mesh.count:
                chunks.append((cur_mesh, cur_owners))
                cur_mesh = Mesh()
                cur_owners = set()
            for part_mesh in sub.split(limit):
                chunks.append((part_mesh, set(owner_ids)))
            continue
        if cur_mesh.count and cur_mesh.count + sub.count > limit:
            chunks.append((cur_mesh, cur_owners))
            cur_mesh = Mesh()
            cur_owners = set()
        _append_mesh_faces(cur_mesh, _extract_mesh_faces(sub))
        cur_owners.update(owner_ids)
    if cur_mesh.count:
        chunks.append((cur_mesh, cur_owners))

    files: list[str] = []
    owners_map: dict[str, list[str]] = {}
    for chunk_idx, (chunk, owners) in enumerate(chunks, start=1):
        fname = f'{stem}{index}.obj' if chunk_idx == 1 else f'{stem}{index}_{chunk_idx:02d}.obj'
        chunk.write(out / fname)
        files.append(fname)
        owners_map[fname] = sorted(owners)
    return files, owners_map


def write_sector(
    sector: Sector,
    index: int,
    out: Path,
    external_receivers: list[tuple[float, float, float, float, float, float]] | None = None,
) -> None:
    """The sector's floors, rails, ribs, and railings, chunked to avoid vertical
    shadow overlap and respect CKMesh's 16-bit (65,535) vertex limit."""
    ext = (
        external_receivers
        if external_receivers is not None
        else getattr(sector, '_external_shadow_receivers', None)
    )
    sector.floor_files = _write_chunked(
        split_sector_floors(sector, external_receivers=ext), 'sector', index, out
    )
    sector.block_files = []
    sector.stopper_files = []
    sector.stopper_chunk_owners = {}
    sector.rail_files = []
    sector.rib_files = []
    sector.railing_files = []
    block_extras = [e for e in sector.extras if e[0] is _block_extra] + list(sector.wall_extras)
    if block_extras:
        bmesh = Mesh()
        for fn, (x, z), *rest in block_extras:
            fn(bmesh, x, z, *rest)
        if bmesh.count:
            sector.block_files = _write_chunked([bmesh], 'blocks', index, out)
    if sector.stopper_extras:
        tagged_stoppers: list[tuple[list[str], Mesh]] = []
        for entry in sector.stopper_extras:
            owner_ids, extra = entry
            fn, (x, z), *rest = extra
            smesh = Mesh()
            fn(smesh, x, z, *rest)
            if smesh.count:
                tagged_stoppers.append((list(owner_ids), smesh))
        if tagged_stoppers:
            sector.stopper_files, sector.stopper_chunk_owners = _write_tagged_chunked(
                tagged_stoppers, 'stoppers', index, out
            )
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

    external_receivers, shadow_contexts = _level_shadow_receivers(layout, assets)
    for sec, ext_for_sector in zip(layout.sectors, external_receivers):
        sec._external_shadow_receivers = ext_for_sector

    write_sectors(
        layout,
        route,
        out,
        elements,
        previous,
        write_sector,
        shadow_contexts=shadow_contexts,
    )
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
    for index, mesh in enumerate(
        write_fall_zones(objects, out, route.get('death_zones'), layout=layout), start=1
    ):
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
    if layout.rooms:
        from ..rooms.slice import compile_gameplay_semantics

        project.write_json(
            out / 'gameplay_semantics.json',
            compile_gameplay_semantics(layout, manifest),
        )
    if getattr(layout, 'has_phase2a_routes', False) or route.get('routes_witness'):
        from .witness import compile_routes_witness

        project.write_json(
            out / 'routes_witness.json',
            compile_routes_witness(route, layout, fail_on_hazard=True),
        )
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
