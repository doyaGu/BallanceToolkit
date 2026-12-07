"""Checks of a Ballance level file against the rules of
docs/ballance-level-format.md.

The level is read with the nmo CLI and the findings reported by severity:

  error    the level does not play: no start or end, reset points and
           checkpoints that do not add up, no floors, no fall zone group
  warning  it plays but something is off: falls never detected, an element
           in no sector, a visible fall zone, a start or checkpoint without
           its geometry, no sky
  info     what the game reports and gets over, such as a missing element
           group (one load-time error, like the original levels)
"""

from __future__ import annotations

import math
import re
from collections import defaultdict
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Callable

from ..core.diagnostics import Diagnostic
from ..core.nmo import NativeMeshView, Nmo, matrix_of, parse_vec3 as _parse_vec3, place
from ..core.obj import MAX_MESH_VERTICES
from ..core.registry import Registry
from ..core.shadow import (
    DEFAULT_CELL_SIZE,
    TriEntry,
    geometry_digest,
    has_intra_vertical_overlap,
    index_upward_triangles,
    tris_bleed_upward,
    xz_tri_intersection as _xz_tri_intersection,
)
from ..core.types import normalize_ball_kind
from ..game.catalog import (
    CHECK_RULES,
    ELEMENT_KINDS,
    FINISH_BALLOON_ALLOWED_BALLS,
    FINISH_BALLOON_FORBIDDEN_BALLS,
    FINISH_BALLOON_OVERWEIGHT_REASON,
    LEVEL_CLASSES,
    NAMED_GROUPS,
    RETAIL_TEXTURES,
    SOUND_GROUPS,
    element_kind,
)
from ..game.scripts import validate_behavior_guids, validate_operation_guids

# A box: the 8 corners, or 24 vertices with a normal per face.
PLACEHOLDER_VERTICES = int(CHECK_RULES['placeholder_vertices'])
# PR_Resetpoint_{N+1} stands where PC_TwoFlames_N does.
CHECKPOINT_TOLERANCE = float(CHECK_RULES['checkpoint_tolerance'])
_FILE_VERSION_MIN, _FILE_VERSION_MAX = (
    int(CHECK_RULES['file_version_range'][0]),
    int(CHECK_RULES['file_version_range'][1]),
)
_IDENTITY_MATRIX = (
    1.0, 0.0, 0.0, 0.0,
    0.0, 1.0, 0.0, 0.0,
    0.0, 0.0, 1.0, 0.0,
    0.0, 0.0, 0.0, 1.0,
)


class Report:
    def __init__(self) -> None:
        self.items: list[dict] = []

    def add(self, severity: str, code: str, message: str, **extra) -> None:
        item = {'severity': severity, 'code': code, 'message': message}
        item.update(extra)
        self.items.append(item)

    def count(self, severity: str) -> int:
        return sum(1 for item in self.items if item['severity'] == severity)

    def diagnostics(self) -> list[Diagnostic]:
        return [
            Diagnostic(
                severity=item['severity'],
                code=item['code'],
                category='level_check',
                message=item['message'],
                details={k: v for k, v in item.items() if k not in ('severity', 'code', 'message')},
            )
            for item in self.items
        ]


def numbered(names: list[str], prefix: str) -> list[int] | None:
    """The numbers of names prefix_NN (two-digit zero-padded), or None."""
    numbers = []
    for name in names:
        match = re.fullmatch(re.escape(prefix) + r'_(\d{2})', name)
        if match is None:
            return None
        numbers.append(int(match.group(1)))
    return sorted(numbers)


def position(matrix: str) -> tuple[float, float, float] | None:
    vals = matrix_of(matrix)
    if len(vals) != 16:
        return None
    return vals[12], vals[13], vals[14]


def _is_identity_matrix(matrix_text: str) -> bool:
    values = matrix_of(matrix_text)
    return len(values) == 16 and all(
        abs(a - b) <= 1e-5 for a, b in zip(values, _IDENTITY_MATRIX)
    )


def _unpack_mesh_check_data(
    mesh: dict | NativeMeshView,
    visible_meshes: set[int],
    floor_meshes: set[int],
) -> tuple[
    int,
    str,
    list[tuple[float, float, float]],
    list[tuple[float, float, float]],
    bool,
    bool,
    bool,
    Any,
] | None:
    """Extract positions, normals, unit/zero flags, and optional indices from a mesh."""
    isfinite = math.isfinite
    sqrt = math.sqrt
    positions: list[tuple[float, float, float]] = []
    normals: list[tuple[float, float, float]] = []
    has_bad_unit = False
    has_zero_normal = False
    has_nonzero_normal = False

    if isinstance(mesh, NativeMeshView):
        mesh_id = mesh.id
        if mesh_id not in visible_meshes or mesh.prelit or mesh.vertex_count == 0:
            return None
        mesh_name = mesh.name
        for px, py, pz, nx, ny, nz, _u, _v in mesh.iter_vertices():
            positions.append((px, py, pz) if (isfinite(px) and isfinite(py) and isfinite(pz)) else (0.0, 0.0, 0.0))
            if not (isfinite(nx) and isfinite(ny) and isfinite(nz)):
                normals.append((0.0, 0.0, 0.0))
                has_bad_unit = True
                continue
            normals.append((nx, ny, nz))
            length = sqrt(nx * nx + ny * ny + nz * nz)
            if length <= 1e-6:
                has_zero_normal = True
            else:
                has_nonzero_normal = True
                if abs(length - 1.0) > 0.05:
                    has_bad_unit = True
        indices: Any = mesh.unpack_indices() if (has_zero_normal and mesh_id in floor_meshes) else ()
        return mesh_id, mesh_name, positions, normals, has_bad_unit, has_zero_normal, has_nonzero_normal, indices

    mesh_id = mesh['id']
    if mesh_id not in visible_meshes:
        return None
    fields = {f['name']: f for f in mesh['fields']}
    if 'VXMESH_PRELITMODE' in str(fields.get('flags', {}).get('value', '')):
        return None
    verts = fields.get('vertices', {}).get('items') or []
    if not verts:
        return None
    mesh_name = mesh['name']
    for v in verts:
        vfields = {vf['name']: vf.get('value', '') for vf in v.get('fields', [])}
        pos = _parse_vec3(vfields.get('position', ''))
        n = _parse_vec3(vfields.get('normal', ''))
        positions.append(pos if pos is not None else (0.0, 0.0, 0.0))
        if n is None:
            normals.append((0.0, 0.0, 0.0))
            has_bad_unit = True
            continue
        normals.append(n)
        length = sqrt(n[0] * n[0] + n[1] * n[1] + n[2] * n[2])
        if length <= 1e-6:
            has_zero_normal = True
        else:
            has_nonzero_normal = True
            if abs(length - 1.0) > 0.05:
                has_bad_unit = True
    indices = (
        (fields.get('face_vertex_indices', {}).get('items') or ())
        if (has_zero_normal and mesh_id in floor_meshes)
        else ()
    )
    return mesh_id, mesh_name, positions, normals, has_bad_unit, has_zero_normal, has_nonzero_normal, indices


def _check_meshes(
    meshes: list[dict] | list[NativeMeshView],
    visible_meshes: set[int],
    floor_meshes: set[int],
    report: Report,
) -> None:
    non_unit: list[str] = []
    welded_hard: list[str] = []
    sqrt = math.sqrt
    for mesh in meshes:
        unpacked = _unpack_mesh_check_data(mesh, visible_meshes, floor_meshes)
        if unpacked is None:
            continue
        (
            mesh_id,
            mesh_name,
            positions,
            normals,
            has_bad_unit,
            has_zero_normal,
            has_nonzero_normal,
            indices,
        ) = unpacked
        # Mixed stored normals with stray (0,0,0) vertices on floor/rail meshes won't
        # trigger BuildNormals() on load and render black in Virtools (retail flame
        # markers PS_FourFlames/PC_TwoFlames intentionally keep (0,0,0) on unlit quads).
        if has_zero_normal and has_nonzero_normal and mesh_id in floor_meshes:
            has_bad_unit = True
        if has_bad_unit:
            non_unit.append(mesh_name)
        if has_zero_normal and mesh_id in floor_meshes:
            vfaces: dict[int, list[tuple[float, float, float]]] = defaultdict(list)
            for k in range(0, len(indices) - 2, 3):
                a, b, c = indices[k], indices[k + 1], indices[k + 2]
                if a >= len(positions) or b >= len(positions) or c >= len(positions):
                    continue
                pa, pb, pc = positions[a], positions[b], positions[c]
                ux, uy, uz = pb[0] - pa[0], pb[1] - pa[1], pb[2] - pa[2]
                vx, vy, vz = pc[0] - pa[0], pc[1] - pa[1], pc[2] - pa[2]
                nx, ny, nz = uy * vz - uz * vy, uz * vx - ux * vz, ux * vy - uy * vx
                ln = sqrt(nx * nx + ny * ny + nz * nz)
                if ln > 1e-9:
                    fn = (nx / ln, ny / ln, nz / ln)
                    for vi in (a, b, c):
                        vfaces[vi].append(fn)
            for vi, fns in vfaces.items():
                n = normals[vi]
                if n[0] * n[0] + n[1] * n[1] + n[2] * n[2] <= 1e-12 and len(fns) > 1:
                    if any(
                        fa[0] * fb[0] + fa[1] * fb[1] + fa[2] * fb[2] < 0.2
                        for i, fa in enumerate(fns)
                        for fb in fns[i + 1 :]
                    ):
                        welded_hard.append(mesh_name)
                        break
    if non_unit:
        report.add(
            'warning',
            'mesh_non_unit_normals',
            f'{len(non_unit)} visible mesh(es) have non-unit or non-finite vertex normals: '
            f'{", ".join(sorted(non_unit)[:10])}',
        )
    if welded_hard:
        report.add(
            'warning',
            'mesh_welded_hard_edges',
            f'{len(welded_hard)} visible floor mesh(es) have zero-normal vertices shared across '
            'sharp edges, which Virtools BuildNormals() will over-smooth and darken: '
            f'{", ".join(sorted(welded_hard)[:10])}',
        )


def _unpack_shadow_mesh_points(
    mesh: dict | NativeMeshView,
    mat: list[float],
) -> tuple[list[tuple[float, float, float]], list[tuple[float, float, float]], Any, bool, bool] | None:
    """Return `(local_pts, world_pts, indices, is_native, invalid_vert)` or None if empty."""
    isfinite = math.isfinite
    m0, m1, m2, _, m4, m5, m6, _, m8, m9, m10, _, m12, m13, m14, _ = mat
    local_pts: list[tuple[float, float, float]] = []
    pts: list[tuple[float, float, float]] = []
    if isinstance(mesh, NativeMeshView):
        if mesh.vertex_count == 0 or mesh.face_count == 0:
            return None
        indices: Any = mesh.unpack_indices()
        for px, py, pz, _nx, _ny, _nz, _u, _v in mesh.iter_vertices():
            if not (isfinite(px) and isfinite(py) and isfinite(pz)):
                return local_pts, pts, indices, True, True
            local_pts.append((px, py, pz))
            pts.append(
                (
                    px * m0 + py * m4 + pz * m8 + m12,
                    px * m1 + py * m5 + pz * m9 + m13,
                    px * m2 + py * m6 + pz * m10 + m14,
                )
            )
        return local_pts, pts, indices, True, False

    mfields = {f['name']: f for f in mesh['fields']}
    verts = mfields.get('vertices', {}).get('items') or []
    indices = mfields.get('face_vertex_indices', {}).get('items') or []
    if not verts or not indices:
        return None
    for v in verts:
        vfields = {vf['name']: vf.get('value', '') for vf in v.get('fields', [])}
        p = _parse_vec3(vfields.get('position', ''))
        if p is None:
            return local_pts, pts, indices, False, True
        local_pts.append(p)
        pts.append(place(mat, p))
    return local_pts, pts, indices, False, False


def _check_shadow_geometry(
    shadow_entities: list[tuple[str, dict]],
    meshes_by_id: dict[int, dict] | dict[int, NativeMeshView],
    report: Report,
) -> None:
    """Detect intra-mesh vertical floor overlaps and inter-mesh AABB upward shadow
    bleed using broad-phase XZ cell indexing + exact 2D XZ triangle intersection
    and linear half-plane clipping, with O(1) pair deduplication memory."""
    cell_size = DEFAULT_CELL_SIZE
    intra_overlaps: list[tuple[str, str, str]] = []
    bad_matrices: list[str] = []
    bad_vertices: list[str] = []
    # (name, full_bb, tris, grid, oversized_indices, local_pts, pts, mat, indices, is_native)
    entity_data: list[
        tuple[
            str,
            tuple[float, float, float, float, float, float],
            list[TriEntry],
            dict[tuple[int, int], list[int]],
            list[int],
            list[tuple[float, float, float]],
            list[tuple[float, float, float]],
            list[float],
            Any,
            bool,
        ]
    ] = []

    digest_cache: dict[int, tuple[str, str]] = {}

    def _entity_digests(idx: int) -> tuple[str, str]:
        cached = digest_cache.get(idx)
        if cached is not None:
            return cached
        _name, _bb, _tris, _grid, _over, lpts, wpts, mat, idxs, is_native = entity_data[idx]
        if is_native:
            # Match `nmo object export` (%.6g float formatting) so stored shadow
            # exemption SHA-256 hashes stay bit-for-bit identical between CLI and native.
            q_local = [
                (float(f'{x:.6g}'), float(f'{y:.6g}'), float(f'{z:.6g}'))
                for x, y, z in lpts
            ]
            q_world = [place(mat, p) for p in q_local]
            pair = (geometry_digest(q_local, idxs), geometry_digest(q_world, idxs))
        else:
            pair = (geometry_digest(lpts, idxs), geometry_digest(wpts, idxs))
        digest_cache[idx] = pair
        return pair

    for name, fields in shadow_entities:
        mesh_id = fields.get('current_mesh')
        mesh = meshes_by_id.get(mesh_id) if mesh_id else None
        if mesh is None:
            continue
        mat = matrix_of(str(fields.get('world_matrix', '')))
        if len(mat) != 16:
            bad_matrices.append(name)
            continue
        unpacked = _unpack_shadow_mesh_points(mesh, mat)
        if unpacked is None:
            continue
        local_pts, pts, indices, is_native, invalid_vert = unpacked
        if invalid_vert:
            bad_vertices.append(f'{name} (mesh {mesh_id})')
            continue
        xs = [p[0] for p in pts]
        ys = [p[1] for p in pts]
        zs = [p[2] for p in pts]
        full_bb = (min(xs), max(xs), min(ys), max(ys), min(zs), max(zs))

        raw_tris = [
            (pts[indices[k]], pts[indices[k + 1]], pts[indices[k + 2]])
            for k in range(0, len(indices) - 2, 3)
            if indices[k] < len(pts) and indices[k + 1] < len(pts) and indices[k + 2] < len(pts)
        ]
        up_tris, tri_grid, oversized = index_upward_triangles(raw_tris, cell_size=cell_size)
        if not up_tris:
            continue
        ent_idx = len(entity_data)
        entity_data.append(
            (name, full_bb, up_tris, tri_grid, oversized, local_pts, pts, mat, indices, is_native)
        )
        if has_intra_vertical_overlap(up_tris, tri_grid, oversized, cell_size=cell_size, gap=2.5):
            mesh_sha, world_sha = _entity_digests(ent_idx)
            intra_overlaps.append((name, mesh_sha, world_sha))

    if bad_matrices:
        report.add(
            'warning',
            'invalid_entity_matrix',
            f'{len(bad_matrices)} Shadow entity(ies) have malformed or non-finite world_matrix: '
            f'{", ".join(sorted(bad_matrices)[:10])}',
            objects=sorted(bad_matrices),
        )
    if bad_vertices:
        report.add(
            'warning',
            'invalid_mesh_vertex',
            f'{len(bad_vertices)} Shadow mesh(es) have malformed or non-finite vertex positions: '
            f'{", ".join(sorted(bad_vertices)[:10])}',
            objects=sorted(bad_vertices),
        )
    if intra_overlaps:
        sorted_intra_entries = sorted(intra_overlaps)
        sorted_intra = [n for n, _, _ in sorted_intra_entries]
        report.add(
            'warning',
            'shadow_vertical_overlap',
            f'{len(sorted_intra)} Shadow object(s) merge vertically overlapping upward surfaces '
            f'into one mesh (ball shadow bleeds between decks): '
            f'{", ".join(sorted_intra[:10])}',
            objects=sorted_intra,
            object_details=[
                {'name': n, 'mesh_sha256': msha, 'world_sha256': wsha}
                for n, msha, wsha in sorted_intra_entries
            ],
        )

    bleed_pairs: list[tuple[str, str, str, str, str, str]] = []
    for i in range(len(entity_data)):
        na, bba, trisa, grida, overa, _, _, _, _, _ = entity_data[i]
        for j in range(i + 1, len(entity_data)):
            nb, bbb, trisb, gridb, overb, _, _, _, _, _ = entity_data[j]
            if (
                min(bba[1], bbb[1]) - max(bba[0], bbb[0]) <= 1e-4
                or min(bba[5], bbb[5]) - max(bba[4], bbb[4]) <= 1e-4
            ):
                continue
            # Quick entity-level AABB feasibility check before triangle tests.
            can_ab = bba[3] > bbb[2] + 2.5 and bba[2] <= bbb[3] + 4.0
            can_ba = bbb[3] > bba[2] + 2.5 and bbb[2] <= bba[3] + 4.0
            if not (can_ab or can_ba):
                continue
            bleed_ab = False
            bleed_ba = False

            def _test_pair(ti: int, tj: int, cell: tuple[int, int] | None = None) -> None:
                nonlocal bleed_ab, bleed_ba
                ta, tba = trisa[ti]
                tb, tbb = trisb[tj]
                if (
                    min(tba[1], tbb[1]) - max(tba[0], tbb[0]) <= 1e-4
                    or min(tba[5], tbb[5]) - max(tba[4], tbb[4]) <= 1e-4
                ):
                    return
                if cell is not None and (
                    math.floor(max(tba[0], tbb[0]) / cell_size) != cell[0]
                    or math.floor(max(tba[4], tbb[4]) / cell_size) != cell[1]
                ):
                    return
                need_ab = can_ab and not bleed_ab and tba[3] > tbb[2] + 2.5 and bba[2] <= tbb[3] + 4.0
                need_ba = can_ba and not bleed_ba and tbb[3] > tba[2] + 2.5 and bbb[2] <= tba[3] + 4.0
                if not (need_ab or need_ba):
                    return
                poly = _xz_tri_intersection(ta, tb)
                if not poly:
                    return
                if need_ab and tris_bleed_upward(poly, ta, tb, bba[2]):
                    bleed_ab = True
                if need_ba and tris_bleed_upward(poly, tb, ta, bbb[2]):
                    bleed_ba = True

            for key in grida.keys() & gridb.keys():
                ba = grida[key]
                bb = gridb[key]
                ay0 = min(trisa[ti][1][2] for ti in ba)
                ay1 = max(trisa[ti][1][3] for ti in ba)
                by0 = min(trisb[tj][1][2] for tj in bb)
                by1 = max(trisb[tj][1][3] for tj in bb)
                if not (
                    (can_ab and not bleed_ab and ay1 > by0 + 2.5 and bba[2] <= by1 + 4.0)
                    or (can_ba and not bleed_ba and by1 > ay0 + 2.5 and bbb[2] <= ay1 + 4.0)
                ):
                    continue
                for ti in ba:
                    for tj in bb:
                        _test_pair(ti, tj, key)
                        if (not can_ab or bleed_ab) and (not can_ba or bleed_ba):
                            break
                    if (not can_ab or bleed_ab) and (not can_ba or bleed_ba):
                        break
                if (not can_ab or bleed_ab) and (not can_ba or bleed_ba):
                    break
            if overa and not ((not can_ab or bleed_ab) and (not can_ba or bleed_ba)):
                for ti in overa:
                    for tj in range(len(trisb)):
                        _test_pair(ti, tj)
                        if (not can_ab or bleed_ab) and (not can_ba or bleed_ba):
                            break
            if overb and not ((not can_ab or bleed_ab) and (not can_ba or bleed_ba)):
                overa_set = set(overa) if overa else set()
                for tj in overb:
                    for ti in range(len(trisa)):
                        if ti in overa_set:
                            continue
                        _test_pair(ti, tj)
                        if (not can_ab or bleed_ab) and (not can_ba or bleed_ba):
                            break

            if bleed_ab or bleed_ba:
                msha_a, wsha_a = _entity_digests(i)
                msha_b, wsha_b = _entity_digests(j)
                if bleed_ab:
                    bleed_pairs.append((na, nb, msha_a, wsha_a, msha_b, wsha_b))
                if bleed_ba:
                    bleed_pairs.append((nb, na, msha_b, wsha_b, msha_a, wsha_a))

    if bleed_pairs:
        sorted_pairs = sorted(bleed_pairs)
        labels = [f'{u} over {lo}' for u, lo, _, _, _, _ in sorted_pairs]
        report.add(
            'warning',
            'shadow_aabb_bleed',
            f'{len(sorted_pairs)} Shadow pair(s) have an upper mesh whose fmin.y dips into a lower '
            f'overlapping surface (upward shadow bleed): {", ".join(labels[:8])}',
            pairs=[[u, lo] for u, lo, _, _, _, _ in sorted_pairs],
            pair_details=[
                {
                    'upper': u,
                    'lower': lo,
                    'upper_mesh_sha256': um,
                    'upper_world_sha256': uw,
                    'lower_mesh_sha256': lm,
                    'lower_world_sha256': lw,
                }
                for u, lo, um, uw, lm, lw in sorted_pairs
            ],
        )


@dataclass
class LevelCheckContext:
    """Shared parsed snapshot of an `.nmo` file consumed by registered `LEVEL_CHECK_RULES`."""

    level: Path
    nmo: Nmo
    report: Report
    file_version: int
    names_by_class: dict[str, list[str]]
    groups: dict[str, list[dict]]
    entities_by_id: dict[int, tuple[str, dict]]
    name_to_ids: dict[str, list[int]]
    mesh_list: list[dict]
    mesh_vertices: dict[int, int]
    sectors: int = 0
    shadow_ids: set[int] = None  # type: ignore[assignment]

    def members(self, name: str) -> list[str]:
        return [m['name'] for m in self.groups.get(name, [])]

    def resolve_member(self, member: dict) -> tuple[int, str, dict] | None:
        mid = member.get('id')
        if mid is not None:
            rec = self.entities_by_id.get(mid)
            return (mid, rec[0], rec[1]) if rec is not None else None
        ids = self.name_to_ids.get(member.get('name') or '', ())
        if len(ids) == 1:
            rec = self.entities_by_id[ids[0]]
            return (ids[0], rec[0], rec[1])
        return None

    def member_ids(self, group_name: str) -> set[int]:
        ids: set[int] = set()
        for member in self.groups.get(group_name, []):
            resolved = self.resolve_member(member)
            if resolved is not None:
                ids.add(resolved[0])
        return ids

    @staticmethod
    def fields_visible(fields: dict) -> bool:
        return 'CK_OBJECT_INTERFACEOBJ' in str(fields.get('visibility_flags', ''))

    def group_member_fields(self, group_name: str, target_name: str) -> dict | None:
        for member in self.groups.get(group_name, []):
            if member.get('name') == target_name:
                res = self.resolve_member(member)
                if res is not None:
                    return res[2]
        return None


LevelCheckRule = Callable[[LevelCheckContext], None]
LEVEL_CHECK_RULES: Registry[LevelCheckRule] = Registry('level_check_rule')


@LEVEL_CHECK_RULES.decorator('file_version')
def _rule_file_version(ctx: LevelCheckContext) -> None:
    if ctx.file_version < _FILE_VERSION_MIN or ctx.file_version > _FILE_VERSION_MAX:
        ctx.report.add(
            'error',
            'unsupported_file_version',
            f'file version is {ctx.file_version}, outside Virtools 2.1 range '
            f'({_FILE_VERSION_MIN}..{_FILE_VERSION_MAX}); original Ballance refuses to load it',
        )


@LEVEL_CHECK_RULES.decorator('mesh_vertex_limit')
def _rule_mesh_vertex_limit(ctx: LevelCheckContext) -> None:
    for m in ctx.mesh_list:
        if m['vertices'] > MAX_MESH_VERTICES:
            ctx.report.add(
                'error',
                'mesh_vertex_limit',
                f'mesh {m["name"]} has {m["vertices"]} vertices (CKMesh 16-bit limit is '
                f'{MAX_MESH_VERTICES})',
            )


@LEVEL_CHECK_RULES.decorator('object_classes')
def _rule_object_classes(ctx: LevelCheckContext) -> None:
    wrapper_classes = sorted(c for c in ctx.names_by_class if c in ('CKLevel', 'CKScene'))
    if wrapper_classes:
        ctx.report.add(
            'warning',
            'level_wrapper_classes',
            f'level file contains {", ".join(wrapper_classes)}; Virtools 2.1 Object Load '
            'merges levels instead of loading plain level objects',
        )
    others = sorted(
        {c for c in ctx.names_by_class if c not in LEVEL_CLASSES and c not in ('CKLevel', 'CKScene')}
    )
    if others:
        ctx.report.add(
            'info',
            'extra_classes',
            'the original levels hold only 3D objects, meshes, materials, textures '
            f'and groups; this one also has {", ".join(others)}',
        )


@LEVEL_CHECK_RULES.decorator('worldaligned_flags')
def _rule_worldaligned_flags(ctx: LevelCheckContext) -> None:
    worldaligned_moved = []
    worldaligned_identity = []
    for _oid, (name, fields) in ctx.entities_by_id.items():
        if 'VX_MOVEABLE_WORLDALIGNED' in str(fields.get('moveable_flags', '')):
            if _is_identity_matrix(str(fields.get('world_matrix', ''))):
                worldaligned_identity.append(name)
            else:
                worldaligned_moved.append(name)
    if worldaligned_moved:
        ctx.report.add(
            'error',
            'worldaligned_transformed',
            f'{len(worldaligned_moved)} transformed 3D object(s) keep VX_MOVEABLE_WORLDALIGNED, '
            'which breaks transforms and culling in Virtools 2.1: '
            f'{", ".join(sorted(worldaligned_moved)[:10])}',
        )
    if worldaligned_identity:
        ctx.report.add(
            'warning',
            'worldaligned_entity',
            f'{len(worldaligned_identity)} 3D object(s) keep VX_MOVEABLE_WORLDALIGNED '
            '(original levels clear it on every object): '
            f'{", ".join(sorted(worldaligned_identity)[:10])}',
        )


_DRIVE_PREFIX_RE = re.compile(r'^[A-Za-z]:')


def _unquote_ck_string(value: object) -> str:
    text = str(value or '').strip()
    if len(text) >= 2 and text[0] == '"' and text[-1] == '"':
        return text[1:-1]
    return text


def _has_author_path_leak(filename: str) -> bool:
    return '/' in filename or '\\' in filename or bool(_DRIVE_PREFIX_RE.match(filename))


@LEVEL_CHECK_RULES.decorator('texture_layout')
def _rule_texture_layout(ctx: LevelCheckContext) -> None:
    if not ctx.names_by_class.get('CKTexture'):
        return
    bad_textures: list[str] = []
    texonly_textures: list[str] = []
    missing_ext_filename: list[str] = []
    author_path_leaks: list[str] = []
    non_retail_external: list[str] = []
    empty_embedded: list[str] = []

    for tex in ctx.nmo.data('object', 'export', '--class', 'CKTexture', str(ctx.level))['objects']:
        tfields = {f['name']: f.get('value') for f in tex['fields']}
        tex_name = str(tex['name'])
        if tfields.get('has_desired_video_format') and not tfields.get('has_transparent_color'):
            bad_textures.append(tex_name)
        if tfields.get('uses_texonly_identifier'):
            texonly_textures.append(tex_name)

        raw_slots = next(
            (f.get('items') for f in tex['fields'] if f['name'] == 'slot_filenames'),
            None,
        )
        clean_slots = [_unquote_ck_string(s) for s in (raw_slots or [])]
        non_empty_slots = [s for s in clean_slots if s]

        leaked_this_tex = False
        for slot in non_empty_slots:
            if _has_author_path_leak(slot):
                author_path_leaks.append(f'{tex_name} ({slot})')
                leaked_this_tex = True
        if tfields.get('has_movie_filename'):
            movie = _unquote_ck_string(tfields.get('movie_filename'))
            if movie and _has_author_path_leak(movie):
                author_path_leaks.append(f'{tex_name} ({movie})')
                leaked_this_tex = True

        save_opts = str(tfields.get('save_options', '')).upper()
        bitmap_kind = int(tfields.get('bitmap_kind') or 0)
        is_embedded = any(tok in save_opts for tok in ('RAWDATA', 'IMAGEFORMAT', 'INCLUDEORIGINALFILE'))
        if is_embedded:
            reader_w = int(tfields.get('reader_width') or 0)
            reader_h = int(tfields.get('reader_height') or 0)
            if bitmap_kind == 0 or (bitmap_kind == 1 and (reader_w <= 0 or reader_h <= 0)):
                empty_embedded.append(tex_name)

        is_external = ('EXTERNAL' in save_opts) or (bitmap_kind == 0 and not is_embedded)
        if is_external:
            if 'EXTERNAL' in save_opts and raw_slots is not None and not non_empty_slots:
                missing_ext_filename.append(tex_name)
            if not leaked_this_tex:
                for slot in non_empty_slots:
                    if slot.lower() not in RETAIL_TEXTURES:
                        non_retail_external.append(f'{tex_name} ({slot})')

    if bad_textures:
        ctx.report.add(
            'error',
            'texture_missing_transparent_color',
            f'{len(bad_textures)} texture(s) omit transparent_color before '
            'desired_video_format in OLDTEXONLY, which Virtools 2.1 misreads: '
            f'{", ".join(sorted(bad_textures)[:10])}',
        )
    if texonly_textures:
        ctx.report.add(
            'error',
            'texture_uses_texonly',
            f'{len(texonly_textures)} texture(s) use CK_STATESAVE_TEXONLY instead of '
            f'OLDTEXONLY, which Virtools 2.1 ignores: {", ".join(sorted(texonly_textures)[:10])}',
        )
    if author_path_leaks:
        ctx.report.add(
            'error',
            'texture_author_path_leak',
            f'{len(author_path_leaks)} texture(s) embed author-machine directory paths instead of '
            f'bare retail filenames or embedded payloads: {", ".join(sorted(author_path_leaks)[:10])}',
            textures=sorted(author_path_leaks),
        )
    if non_retail_external:
        ctx.report.add(
            'error',
            'texture_non_retail_external',
            f'{len(non_retail_external)} external texture(s) are absent from retail Ballance '
            'Textures/; embed custom textures with texture_save="embedded" for single-file release: '
            f'{", ".join(sorted(non_retail_external)[:10])}',
            textures=sorted(non_retail_external),
        )
    if empty_embedded:
        ctx.report.add(
            'error',
            'texture_empty_embedded',
            f'{len(empty_embedded)} embedded texture(s) declare embedded save options without pixel '
            f'data: {", ".join(sorted(empty_embedded)[:10])}',
            textures=sorted(empty_embedded),
        )
    if missing_ext_filename:
        ctx.report.add(
            'warning',
            'texture_missing_filename',
            f'{len(missing_ext_filename)} external texture(s) have empty slot_filenames: '
            f'{", ".join(sorted(missing_ext_filename)[:10])}',
        )


@LEVEL_CHECK_RULES.decorator('markers_and_checkpoints')
def _rule_markers_and_checkpoints(ctx: LevelCheckContext) -> None:
    report = ctx.report
    for group, prefix in (('PS_Levelstart', 'PS_FourFlames'), ('PE_Levelende', 'PE_Balloon')):
        held = ctx.members(group)
        if group not in ctx.groups:
            report.add('error', 'missing_marker_group', f'no {group} group')
        elif len(held) != 1:
            report.add('error', 'marker_count', f'{group} must hold one object, holds {len(held)}')
        elif not held[0].startswith(prefix + '_'):
            report.add('warning', 'marker_name', f'{group} holds {held[0]}, expected {prefix}_01')

    resets = ctx.members('PR_Resetpoints')
    checkpoints = ctx.members('PC_Checkpoints')
    if not resets:
        report.add('error', 'no_resetpoints', 'PR_Resetpoints is missing or empty: no ball spawns')
    reset_numbers = numbered(resets, 'PR_Resetpoint')
    checkpoint_numbers = numbered(checkpoints, 'PC_TwoFlames')
    sectors = len(resets)
    ctx.sectors = sectors
    if resets and reset_numbers != list(range(1, sectors + 1)):
        report.add(
            'error',
            'resetpoint_numbers',
            f'reset points must be PR_Resetpoint_01..{sectors:02d}: {sorted(resets)}',
        )
    if len(checkpoints) != max(sectors - 1, 0):
        report.add(
            'error',
            'checkpoint_count',
            f'{sectors} reset points need {max(sectors - 1, 0)} checkpoints, '
            f'PC_Checkpoints holds {len(checkpoints)}',
        )
    elif checkpoints and checkpoint_numbers != list(range(1, len(checkpoints) + 1)):
        report.add(
            'error',
            'checkpoint_numbers',
            f'checkpoints must be PC_TwoFlames_01..{len(checkpoints):02d}: {sorted(checkpoints)}',
        )
    if not checkpoints:
        report.add(
            'warning',
            'no_checkpoints',
            'PC_Checkpoints is empty or missing; original Ballance requires at least '
            'one checkpoint for the ESC pause menu to work',
        )

    ps_members = ctx.groups.get('PS_Levelstart', [])
    ps_entry = ctx.resolve_member(ps_members[0]) if len(ps_members) == 1 else None
    ps_name = ps_entry[1] if ps_entry is not None else 'PS_FourFlames_01'
    ps_fields = ps_entry[2] if ps_entry is not None else ctx.group_member_fields('PS_Levelstart', ps_name)
    pr1_fields = ctx.group_member_fields('PR_Resetpoints', 'PR_Resetpoint_01')
    if ps_fields is not None and pr1_fields is not None:
        p_ps = position(str(ps_fields.get('world_matrix', '')))
        p_pr1 = position(str(pr1_fields.get('world_matrix', '')))
        if p_ps is not None and p_pr1 is not None:
            if abs(p_ps[0] - p_pr1[0]) > CHECKPOINT_TOLERANCE or abs(p_ps[2] - p_pr1[2]) > CHECKPOINT_TOLERANCE:
                report.add(
                    'warning',
                    'resetpoint_off_start',
                    f'PR_Resetpoint_01 is not at {ps_name}: sector 1 spawns away from start',
                )
            elif p_pr1[1] <= p_ps[1]:
                report.add(
                    'warning',
                    'resetpoint_below_start',
                    f'PR_Resetpoint_01 is not above {ps_name}',
                )
    for n in range(1, len(checkpoints) + 1):
        pc, pr = f'PC_TwoFlames_{n:02d}', f'PR_Resetpoint_{n + 1:02d}'
        pc_fields = ctx.group_member_fields('PC_Checkpoints', pc)
        pr_fields = ctx.group_member_fields('PR_Resetpoints', pr)
        if pc_fields is not None and pr_fields is not None:
            p_pc = position(str(pc_fields.get('world_matrix', '')))
            p_pr = position(str(pr_fields.get('world_matrix', '')))
            if p_pc is None or p_pr is None:
                continue
            (cx, cy, cz), (rx, ry, rz) = p_pc, p_pr
            if abs(cx - rx) > CHECKPOINT_TOLERANCE or abs(cz - rz) > CHECKPOINT_TOLERANCE:
                report.add(
                    'warning',
                    'resetpoint_off_checkpoint',
                    f'{pr} is not at {pc}: sector {n + 1} respawns away from its checkpoint',
                )
            elif ry <= cy:
                report.add(
                    'warning',
                    'resetpoint_below_checkpoint',
                    f'{pr} is not above {pc} (originals: 3.33 higher)',
                )

    for m in ctx.groups.get('PS_Levelstart', []) + ctx.groups.get('PC_Checkpoints', []):
        res = ctx.resolve_member(m)
        name = m['name']
        mesh = res[2].get('current_mesh') if res is not None else None
        if ctx.mesh_vertices.get(mesh, 0) <= PLACEHOLDER_VERTICES:
            report.add(
                'warning',
                'marker_without_geometry',
                f'{name} has a {ctx.mesh_vertices.get(mesh, 0)}-vertex mesh; the game draws '
                "the start platform and the checkpoints with the level's mesh, so it "
                'shows as that',
            )


@LEVEL_CHECK_RULES.decorator('sectors_and_elements')
def _rule_sectors_and_elements(ctx: LevelCheckContext) -> None:
    report = ctx.report
    sectors = ctx.sectors
    if sectors >= 1 and 'Sector_01' not in ctx.groups:
        report.add(
            'error',
            'missing_sector_01',
            'Sector_01 group is missing; without it Ballance never initializes the finish balloon',
        )
    sector_of = defaultdict(list)
    for group, held in ctx.groups.items():
        match = re.fullmatch(r'Sector_(\d+)', group)
        if match is None:
            continue
        raw_num = match.group(1)
        number = int(raw_num)
        if number < 1 or len(raw_num) != 2 or (sectors and number > sectors):
            report.add(
                'warning',
                'sector_out_of_range',
                f'{group} must be two-digit Sector_01..Sector_{max(sectors, 1):02d}',
            )
        for member in held:
            if element_kind(member['name']) is None:
                report.add(
                    'warning',
                    'sector_non_element',
                    f'{group} holds {member["name"]}; sector groups hold P_* elements only',
                )
            sector_of[member['name']].append(group)

    elements = [n for n in ctx.names_by_class['CK3dObject'] if n.startswith('P_')]
    variant_groups_by_kind: dict[str, list[str]] = defaultdict(list)
    for group in ctx.groups:
        for kind in ELEMENT_KINDS:
            if re.fullmatch(re.escape(kind) + r'_Edit_[0-9a-f]+', group):
                variant_groups_by_kind[kind].append(group)
                break
    for name in elements:
        kind = element_kind(name)
        if kind is None:
            report.add('warning', 'unknown_element', f'{name} is no element kind the game knows')
            continue
        if name not in ctx.members(kind):
            variants = [g for g in variant_groups_by_kind.get(kind, []) if name in ctx.members(g)]
            if variants:
                report.add(
                    'info',
                    'element_runtime_variant',
                    f'{name} is in runtime dynamics variant group {", ".join(variants)} '
                    f'instead of {kind}',
                )
            else:
                report.add(
                    'warning',
                    'element_not_in_kind',
                    f'{name} is not in {kind}, so the game does not make it',
                )
        if len(sector_of.get(name, [])) != 1:
            report.add(
                'warning',
                'element_sector',
                f'{name} must be in one Sector_NN group, is in '
                f'{", ".join(sector_of.get(name, [])) or "none"}',
            )
    for kind in sorted(ELEMENT_KINDS):
        for group in (kind, *sorted(variant_groups_by_kind.get(kind, []))):
            for member in ctx.members(group):
                if element_kind(member) != kind:
                    report.add('warning', 'element_group_member', f'{group} holds {member}')
    missing_kinds = sorted(set(ELEMENT_KINDS) - ctx.groups.keys())
    if missing_kinds:
        report.add(
            'info',
            'missing_element_groups',
            f'{len(missing_kinds)} element groups are missing (one load-time error each, '
            f'as in the original levels): {", ".join(missing_kinds)}',
        )


@LEVEL_CHECK_RULES.decorator('finish_balloon_ball')
def _rule_finish_balloon_ball(ctx: LevelCheckContext) -> None:
    if not ctx.groups.get('PE_Levelende') or ctx.sectors < 1:
        return
    trafo_by_sector: dict[int, set[str]] = defaultdict(set)
    for group, held in ctx.groups.items():
        match = re.fullmatch(r'Sector_(\d{2})', group)
        if match is None:
            continue
        sec_num = int(match.group(1))
        if not 1 <= sec_num <= ctx.sectors:
            continue
        for member in held:
            kind = element_kind(member['name'])
            if kind is not None and kind.startswith('P_Trafo_'):
                ball = normalize_ball_kind(kind.removeprefix('P_Trafo_'), allow_none=True)
                if ball is not None:
                    trafo_by_sector[sec_num].add(ball)
    forbidden_sectors = [
        sec
        for sec, balls in trafo_by_sector.items()
        if any(ball in FINISH_BALLOON_FORBIDDEN_BALLS for ball in balls)
    ]
    if not forbidden_sectors:
        return
    last_forbidden = max(forbidden_sectors)
    has_lighter_recovery = any(
        ball in FINISH_BALLOON_ALLOWED_BALLS
        for sec in range(last_forbidden, ctx.sectors + 1)
        for ball in trafo_by_sector.get(sec, ())
    )
    if not has_lighter_recovery:
        allowed_kinds = ' or '.join(f'P_Trafo_{ball}' for ball in FINISH_BALLOON_ALLOWED_BALLS)
        forbidden_kinds = '/'.join(f'P_Trafo_{ball}' for ball in FINISH_BALLOON_FORBIDDEN_BALLS)
        ctx.report.add(
            'warning',
            'finish_balloon_stone_risk',
            f'Sector_{last_forbidden:02d} has {forbidden_kinds} with no {allowed_kinds} in '
            f'Sector_{last_forbidden:02d}..Sector_{ctx.sectors:02d}; '
            f'{FINISH_BALLOON_OVERWEIGHT_REASON}',
            sector=last_forbidden,
            last_sector=ctx.sectors,
        )


@LEVEL_CHECK_RULES.decorator('floors_sounds_and_shadow')
def _rule_floors_sounds_and_shadow(ctx: LevelCheckContext) -> None:
    report = ctx.report
    if not ctx.members('Phys_Floors'):
        report.add('error', 'no_floors', 'Phys_Floors is missing or empty: the ball falls through')
    sounding_ids: set[int] = set()
    for group in SOUND_GROUPS:
        sounding_ids.update(ctx.member_ids(group))
    silent = []
    for group in ('Phys_Floors', 'Phys_FloorRails'):
        for m in ctx.groups.get(group, []):
            res = ctx.resolve_member(m)
            if res is not None and res[0] not in sounding_ids and ctx.fields_visible(res[2]):
                silent.append(res[1])
    if silent:
        report.add(
            'info',
            'silent_floors',
            f'{len(silent)} visible floors or rails are in no Sound_*ID group, so the '
            f'ball makes no sound on them: {", ".join(silent)}',
        )
    missing_named = [g for g in NAMED_GROUPS if g not in ctx.groups]
    if missing_named:
        report.add(
            'info', 'missing_groups', f'no {", ".join(missing_named)} (one load-time error each)'
        )

    shadow_ids = ctx.member_ids('Shadow')
    ctx.shadow_ids = shadow_ids
    if shadow_ids:
        entities_by_mesh: dict[int, list[tuple[int, str]]] = defaultdict(list)
        for oid, (name, fields) in ctx.entities_by_id.items():
            mesh_id = fields.get('current_mesh')
            if mesh_id:
                entities_by_mesh[mesh_id].append((oid, name))
        shared_shadow = [
            sorted(name for _, name in peers)
            for peers in entities_by_mesh.values()
            if len(peers) > 1 and any(oid in shadow_ids for oid, _ in peers)
        ]
        if shared_shadow:
            summary = '; '.join(', '.join(names) for names in sorted(shared_shadow)[:5])
            report.add(
                'warning',
                'shared_shadow_mesh',
                f'{len(shared_shadow)} Shadow mesh(es) are shared across multiple objects, '
                f'causing the ball shadow to bleed onto every instance: {summary}',
            )


@LEVEL_CHECK_RULES.decorator('depth_test_cubes')
def _rule_depth_test_cubes(ctx: LevelCheckContext) -> None:
    report = ctx.report
    if 'DepthTestCubes' not in ctx.groups:
        report.add(
            'error',
            'no_depth_test_cubes',
            'no DepthTestCubes group: the depth test reports an error every frame',
        )
    elif not ctx.members('DepthTestCubes'):
        report.add(
            'warning',
            'empty_depth_test_cubes',
            'DepthTestCubes is empty: a ball off the track falls forever',
        )
    for m in ctx.groups.get('DepthTestCubes', []):
        name = m['name']
        res = ctx.resolve_member(m)
        if res is None:
            continue
        _, _, df = res
        if ctx.fields_visible(df):
            report.add(
                'warning',
                'visible_depth_test_cube',
                f'{name} is visible; the original fall zones are hidden',
            )
        mesh_id = df.get('current_mesh')
        if not mesh_id or ctx.mesh_vertices.get(mesh_id, 0) < 3:
            report.add(
                'warning',
                'empty_depth_test_cube_mesh',
                f'{name} has no valid geometry; the fall zone will not catch the ball',
            )


@LEVEL_CHECK_RULES.decorator('meshes_and_shadow_geometry')
def _rule_meshes_and_shadow_geometry(ctx: LevelCheckContext) -> None:
    if not ctx.names_by_class.get('CKMesh'):
        return
    phys_floor_ids = ctx.member_ids('Phys_Floors')
    visible_meshes = {
        fields['current_mesh']
        for _oid, (_name, fields) in ctx.entities_by_id.items()
        if ctx.fields_visible(fields) and fields.get('current_mesh')
    }
    floor_meshes = {
        fields['current_mesh']
        for oid, (_name, fields) in ctx.entities_by_id.items()
        if oid in phys_floor_ids and ctx.fields_visible(fields) and fields.get('current_mesh')
    }
    mesh_views_fn = getattr(ctx.nmo, 'mesh_views', None)
    native_meshes = mesh_views_fn(ctx.level) if callable(mesh_views_fn) else None
    if native_meshes is not None:
        _check_meshes(list(native_meshes.values()), visible_meshes, floor_meshes, ctx.report)
        meshes_by_id: dict[int, dict] | dict[int, NativeMeshView] = native_meshes
    else:
        exported_meshes = ctx.nmo.data('object', 'export', '--class', 'CKMesh', str(ctx.level))['objects']
        _check_meshes(exported_meshes, visible_meshes, floor_meshes, ctx.report)
        meshes_by_id = {m['id']: m for m in exported_meshes}
    if ctx.shadow_ids:
        shadow_entities = [
            (name, fields)
            for oid, (name, fields) in ctx.entities_by_id.items()
            if oid in ctx.shadow_ids and ctx.fields_visible(fields)
        ]
        _check_shadow_geometry(shadow_entities, meshes_by_id, ctx.report)


@LEVEL_CHECK_RULES.decorator('sky_layer')
def _rule_sky_layer(ctx: LevelCheckContext) -> None:
    sky_entities = [fields for _oid, (n, fields) in ctx.entities_by_id.items() if n == 'SkyLayer']
    if 'SkyLayer' not in ctx.names_by_class['CK3dObject']:
        ctx.report.add('warning', 'no_sky_layer', 'no SkyLayer object; every original level has one')
    elif any(ctx.fields_visible(f) for f in sky_entities):
        ctx.report.add(
            'warning',
            'visible_sky_layer',
            'SkyLayer is visible; original levels save it hidden so the Clouds option controls it',
        )


@LEVEL_CHECK_RULES.decorator('script_behaviors')
def _rule_script_behaviors(ctx: LevelCheckContext) -> None:
    if ctx.names_by_class.get('CKBehavior'):
        behaviors = ctx.nmo.data('object', 'export', '--class', 'CKBehavior', str(ctx.level))[
            'objects'
        ]
        for violation in validate_behavior_guids(behaviors):
            ctx.report.add(
                'error',
                'disallowed_behavior_bb',
                f'behavior {violation["name"]} uses non-stock building block GUID '
                f'{violation["guid"]}; single-file release allows stock Virtools 2.1 BBs only',
                behavior=violation['name'],
                guid=violation['guid'],
            )
    if ctx.names_by_class.get('CKParameterOperation'):
        operations = ctx.nmo.data(
            'object', 'export', '--class', 'CKParameterOperation', str(ctx.level)
        )['objects']
        for violation in validate_operation_guids(operations):
            ctx.report.add(
                'error',
                'disallowed_parameter_operation',
                f'parameter operation {violation["name"]} uses non-stock operation GUID '
                f'{violation["guid"]}; single-file release allows stock Virtools 2.1 ops only',
                operation=violation['name'],
                guid=violation['guid'],
            )


def check(level: Path, nmo: Nmo) -> Report:
    report = Report()
    version_info = nmo.data('convert', 'version', str(level))
    file_version = version_info.get('file_version', 0)

    objects = nmo.data('object', 'list', str(level))['objects']
    names_by_class: dict[str, list[str]] = defaultdict(list)
    for obj in objects:
        names_by_class[obj['class_name']].append(obj.get('name') or '')

    groups: dict[str, list[dict]] = {}
    for group in nmo.data('group', 'list', str(level))['groups']:
        if group['name'] in groups:
            report.add('error', 'duplicate_group', f'two groups are named {group["name"]}')
        groups[group['name']] = nmo.data('group', 'show', '--id', str(group['id']), str(level))[
            'members'
        ]

    entities_by_id: dict[int, tuple[str, dict]] = {}
    name_to_ids: dict[str, list[int]] = defaultdict(list)
    for idx, obj in enumerate(nmo.data('object', 'export', '--class', 'CK3dObject', str(level))['objects']):
        fields = {f['name']: f.get('value') for f in obj['fields']}
        raw_id = obj.get('id')
        key = raw_id if raw_id is not None else -(idx + 1)
        ename = obj.get('name') or ''
        entities_by_id[key] = (ename, fields)
        name_to_ids[ename].append(key)

    mesh_list = nmo.data('mesh', 'list', str(level))['meshes']
    mesh_vertices = {m['id']: m['vertices'] for m in mesh_list}

    ctx = LevelCheckContext(
        level=level,
        nmo=nmo,
        report=report,
        file_version=file_version,
        names_by_class=names_by_class,
        groups=groups,
        entities_by_id=entities_by_id,
        name_to_ids=name_to_ids,
        mesh_list=mesh_list,
        mesh_vertices=mesh_vertices,
        shadow_ids=set(),
    )
    for _rule_name, rule_fn in LEVEL_CHECK_RULES.items():
        rule_fn(ctx)
    return report
