"""The objects of a level to draw: from a level file, read through the nmo
CLI (and kept in a cache by the file's time), or from the folder a level
was built in (its manifest.json and OBJ meshes)."""

from __future__ import annotations

import hashlib
import json
import math
import os
import re
import shutil
import tempfile
from dataclasses import dataclass
from pathlib import Path
from typing import Any

from ..core.nmo import NativeMeshView, Nmo, compose_matrix, field_values, matrix_of, place, turn
from ..core.obj import Triangle, read_obj
from ..core.project import mesh_owners, object_mesh, object_position

# Hidden objects are left out, as the game does; and so is the cloud plane.
LEFT_OUT = {'SkyLayer'}


@dataclass(frozen=True, slots=True)
class PackedGeometry:
    """Contiguous float32 world-space geometry slice for one `SceneObject`."""

    positions: Any  # np.ndarray (N, 3, 3) float32
    normals: Any  # np.ndarray (N, 3, 3) float32
    uvs: Any  # np.ndarray (N, 3, 2) float32
    tri_material_id: Any  # np.ndarray (N,) uint32
    tri_material_slot: Any  # np.ndarray (N,) uint32
    material_names_by_id: dict[int, str]
    bbox_min: tuple[float, float, float]
    bbox_max: tuple[float, float, float]

    @property
    def triangle_count(self) -> int:
        return int(self.positions.shape[0])

    def material_name(self, mat_id: int, slot: int) -> str | None:
        if mat_id:
            return self.material_names_by_id.get(mat_id) or f'material_{slot}'
        if slot != 0xFFFFFFFF:
            return f'material_{slot}'
        return None


def _materialize_packed_triangles(packed: PackedGeometry | None) -> list[Triangle]:
    if packed is None or packed.triangle_count == 0:
        return []
    pos_list = packed.positions.tolist()
    nrm_list = packed.normals.tolist()
    uv_list = packed.uvs.tolist()
    mat_ids = packed.tri_material_id.tolist()
    mat_slots = packed.tri_material_slot.tolist()
    mat_names = packed.material_names_by_id
    out: list[Triangle] = []
    for pts, nrms, uvs, mid, slot in zip(pos_list, nrm_list, uv_list, mat_ids, mat_slots):
        if mid:
            mat: str | None = mat_names.get(mid) or f'material_{slot}'
        elif slot != 0xFFFFFFFF:
            mat = f'material_{slot}'
        else:
            mat = None
        out.append(
            Triangle(
                mat,
                [tuple(pts[0]), tuple(pts[1]), tuple(pts[2])],
                [tuple(uvs[0]), tuple(uvs[1]), tuple(uvs[2])],
                [tuple(nrms[0]), tuple(nrms[1]), tuple(nrms[2])],
            )
        )
    return out


class SceneObject:
    __slots__ = ('name', 'groups', '_triangles', 'at', 'visible', 'packed')

    def __init__(
        self,
        name: str,
        groups: list[str],
        triangles: list[Triangle] | None,
        at: tuple[float, float, float],
        visible: bool = True,
        *,
        packed: PackedGeometry | None = None,
    ) -> None:
        self.name = name
        self.groups = groups
        self._triangles: list[Triangle] | None = triangles
        self.at = at
        self.visible = visible
        self.packed: PackedGeometry | None = packed

    @property
    def triangle_count(self) -> int:
        if self.packed is not None:
            return self.packed.triangle_count
        return len(self._triangles) if self._triangles is not None else 0

    @property
    def triangles(self) -> list[Triangle]:
        if self._triangles is None:
            self._triangles = _materialize_packed_triangles(self.packed)
        return self._triangles

    @triangles.setter
    def triangles(self, value: list[Triangle]) -> None:
        self._triangles = value
        self.packed = None

    def __repr__(self) -> str:
        return (
            f'SceneObject(name={self.name!r}, groups={self.groups!r}, '
            f'triangles={self.triangle_count}, at={self.at!r}, visible={self.visible!r})'
        )


def load(source: Path, nmo: Nmo, hidden: bool = False) -> list[SceneObject]:
    """The visible objects of a level file, or of a folder holding a built
    level's manifest.json; with hidden, the hidden ones too (the invisible
    floors the ball still rolls against)."""
    scene = load_project(source, hidden) if source.is_dir() else load_level(source, nmo, hidden)
    return [obj for obj in scene if obj.name not in LEFT_OUT]


def _collect_level_objects(path: Path, nmo: Nmo) -> list[dict]:
    groups_by_id: dict[int, list[str]] = {}
    groups_by_name: dict[str, list[str]] = {}
    has_member_ids = False
    for group, members in nmo.groups(path).items():
        for member in members:
            mid = member.get('id')
            if mid is not None:
                has_member_ids = True
                groups_by_id.setdefault(mid, []).append(group)
            else:
                groups_by_name.setdefault(member['name'], []).append(group)
    objects = []
    for obj in nmo.objects(path, 'CK3dObject'):
        fields = field_values(obj)
        oid = obj.get('id')
        if oid is not None and has_member_ids:
            obj_groups = groups_by_id.get(oid, [])
        else:
            obj_groups = groups_by_name.get(obj['name'], [])
        objects.append(
            {
                'id': oid,
                'name': obj['name'],
                'mesh': fields.get('current_mesh'),
                'matrix': matrix_of(fields.get('world_matrix') or ''),
                'visible': 'CK_OBJECT_INTERFACEOBJ'
                in str(fields.get('visibility_flags', '')),
                'groups': obj_groups,
            }
        )
    return objects


def level_objects(path: Path, nmo: Nmo) -> list[dict]:
    """Every 3D object of a level file, hidden or not, with or without a
    mesh: name, mesh, world matrix, visible and groups (read once, then kept
    in the cache)."""
    if getattr(nmo, 'native_available', False):
        return _collect_level_objects(path, nmo)
    return json.loads((_cached(path, nmo) / 'objects.json').read_text(encoding='utf-8'))


def cached_level(path: Path, nmo: Nmo) -> Path:
    digest = hashlib.sha256(path.read_bytes()).hexdigest()[:16]
    root = Path(tempfile.gettempdir()) / 'ballance_map_view'
    cache = root / f'{path.stem}-{digest}'
    if not (cache / 'objects.json').is_file():
        root.mkdir(parents=True, exist_ok=True)
        stage = Path(tempfile.mkdtemp(prefix=f'.{path.stem}-', dir=root))
        try:
            (stage / 'meshes').mkdir(parents=True, exist_ok=True)
            nmo.export_meshes(path, stage / 'meshes')
            objects = _collect_level_objects(path, nmo)
            (stage / 'objects.json').write_text(json.dumps(objects), encoding='utf-8')
            try:
                os.replace(stage, cache)
            except OSError:
                # Another process populated the identical content-hashed cache concurrently.
                if (cache / 'objects.json').is_file():
                    shutil.rmtree(stage, ignore_errors=True)
                else:
                    shutil.rmtree(cache, ignore_errors=True)
                    os.replace(stage, cache)
        except Exception:
            shutil.rmtree(stage, ignore_errors=True)
            raise
    return cache


_cached = cached_level


def _mesh_view_indexed(
    view: NativeMeshView,
    mat_names_by_id: dict[int, str],
) -> tuple[
    list[tuple[float, float, float]],
    list[tuple[float, float, float]],
    list[tuple[float, float]],
    list[tuple[str | None, int, int, int]],
]:
    if view.vertex_count == 0 or view.face_count == 0:
        return [], [], [], []
    positions: list[tuple[float, float, float]] = []
    normals: list[tuple[float, float, float]] = []
    uvs: list[tuple[float, float]] = []
    all_zero_normals = True
    for px, py, pz, nx, ny, nz, u, v in view.iter_vertices():
        positions.append((px, py, pz))
        normals.append((nx, ny, nz))
        uvs.append((u, v))
        if all_zero_normals and (nx != 0.0 or ny != 0.0 or nz != 0.0):
            all_zero_normals = False

    indices = view.unpack_indices()
    n_verts = len(positions)
    tri_count = len(indices) // 3

    # Match `nmo mesh export` (`nmo_mesh_normals_are_derived`): rebuild smooth
    # vertex normals from faces only when the file omitted them, keeping explicit zeros.
    if all_zero_normals and not view.zero_normals_stored:
        acc_x = [0.0] * n_verts
        acc_y = [0.0] * n_verts
        acc_z = [0.0] * n_verts
        sqrt = math.sqrt
        for fi in range(tri_count):
            base = 3 * fi
            ia, ib, ic = indices[base], indices[base + 1], indices[base + 2]
            if ia >= n_verts or ib >= n_verts or ic >= n_verts:
                continue
            pa, pb, pc = positions[ia], positions[ib], positions[ic]
            ux, uy, uz = pb[0] - pa[0], pb[1] - pa[1], pb[2] - pa[2]
            vx, vy, vz = pc[0] - pa[0], pc[1] - pa[1], pc[2] - pa[2]
            nx, ny, nz = uy * vz - uz * vy, uz * vx - ux * vz, ux * vy - uy * vx
            ln = sqrt(nx * nx + ny * ny + nz * nz)
            if ln > 1e-12:
                nx /= ln
                ny /= ln
                nz /= ln
                acc_x[ia] += nx
                acc_y[ia] += ny
                acc_z[ia] += nz
                acc_x[ib] += nx
                acc_y[ib] += ny
                acc_z[ib] += nz
                acc_x[ic] += nx
                acc_y[ic] += ny
                acc_z[ic] += nz
        normals = []
        for vi in range(n_verts):
            nx, ny, nz = acc_x[vi], acc_y[vi], acc_z[vi]
            ln = sqrt(nx * nx + ny * ny + nz * nz)
            normals.append((nx / ln, ny / ln, nz / ln) if ln > 1e-12 else (0.0, 0.0, 0.0))

    mat_ids = view.material_ids or ()
    mat_slots: list[str | None] = [
        (mat_names_by_id.get(mid) or f'material_{gi}') if mid else f'material_{gi}'
        for gi, mid in enumerate(mat_ids)
    ]
    face_mats = view.face_materials or ()
    n_face_mats = len(face_mats)
    n_slots = len(mat_slots)
    default_mat = mat_slots[0] if n_slots else None

    faces: list[tuple[str | None, int, int, int]] = []
    for fi in range(tri_count):
        base = 3 * fi
        ia, ib, ic = indices[base], indices[base + 1], indices[base + 2]
        if ia >= n_verts or ib >= n_verts or ic >= n_verts:
            continue
        if fi < n_face_mats:
            gi = face_mats[fi]
            mat = mat_slots[gi] if gi < n_slots else default_mat
        else:
            mat = default_mat
        faces.append((mat, ia, ib, ic))
    return positions, normals, uvs, faces


def _load_level_native_extracted(
    path: Path, nmo: Nmo, hidden: bool = False
) -> list[SceneObject] | None:
    extract_fn = getattr(nmo, 'extract_scene_geometry', None)
    if not callable(extract_fn):
        return None
    geom = extract_fn(path, include_hidden=hidden, derive_normals=True)
    if geom is None:
        return None

    scene: list[SceneObject] = []
    positions = geom.positions_xyz
    normals = geom.normals_xyz
    uvs = geom.uvs_uv
    tri_mat_id = geom.tri_material_id
    tri_mat_slot = geom.tri_material_slot
    mat_names = geom.material_names_by_id
    for ent in geom.entities:
        start = ent.first_triangle
        end = start + ent.triangle_count
        packed = PackedGeometry(
            positions=positions[start:end],
            normals=normals[start:end],
            uvs=uvs[start:end],
            tri_material_id=tri_mat_id[start:end],
            tri_material_slot=tri_mat_slot[start:end],
            material_names_by_id=mat_names,
            bbox_min=ent.bbox_min,
            bbox_max=ent.bbox_max,
        )
        wm = ent.world_matrix
        scene.append(
            SceneObject(
                ent.name,
                list(ent.groups),
                None,
                (wm[12], wm[13], wm[14]),
                visible=ent.visible,
                packed=packed,
            )
        )
    return scene


def _load_level_native(path: Path, nmo: Nmo, hidden: bool = False) -> list[SceneObject] | None:
    extracted = _load_level_native_extracted(path, nmo, hidden)
    if extracted is not None:
        return extracted
    mesh_views_fn = getattr(nmo, 'mesh_views', None)
    if not callable(mesh_views_fn):
        return None
    views = mesh_views_fn(path, include_materials=True)
    if views is None:
        return None

    mat_names_by_id = {
        int(o['id']): str(o.get('name') or '')
        for o in nmo.data('object', 'list', str(path))['objects']
        if o.get('class_name') == 'CKMaterial'
    }
    local_cache: dict[
        int,
        tuple[
            list[tuple[float, float, float]],
            list[tuple[float, float, float]],
            list[tuple[float, float]],
            list[tuple[str | None, int, int, int]],
        ],
    ] = {}
    sqrt = math.sqrt
    scene: list[SceneObject] = []
    for obj in _collect_level_objects(path, nmo):
        mesh_id, m = obj['mesh'], obj['matrix']
        if not (obj['visible'] or hidden) or not mesh_id or int(mesh_id) not in views or len(m) < 16:
            continue
        mid_int = int(mesh_id)
        indexed = local_cache.get(mid_int)
        if indexed is None:
            indexed = _mesh_view_indexed(views[mid_int], mat_names_by_id)
            local_cache[mid_int] = indexed
        positions, normals, uvs, faces = indexed
        m0, m1, m2, _, m4, m5, m6, _, m8, m9, m10, _, m12, m13, m14, _ = m
        # Precompute cofactor matrix for normals once per entity instead of per corner.
        c00 = m5 * m10 - m6 * m9
        c01 = m6 * m8 - m4 * m10
        c02 = m4 * m9 - m5 * m8
        c10 = m9 * m2 - m10 * m1
        c11 = m10 * m0 - m8 * m2
        c12 = m8 * m1 - m9 * m0
        c20 = m1 * m6 - m2 * m5
        c21 = m2 * m4 - m0 * m6
        c22 = m0 * m5 - m1 * m4
        det = m0 * c00 + m1 * c01 + m2 * c02
        if abs(det) > 1e-12:
            inv_det = 1.0 / det
            n00, n01, n02 = c00 * inv_det, c01 * inv_det, c02 * inv_det
            n10, n11, n12 = c10 * inv_det, c11 * inv_det, c12 * inv_det
            n20, n21, n22 = c20 * inv_det, c21 * inv_det, c22 * inv_det
        else:
            n00, n01, n02 = m0, m1, m2
            n10, n11, n12 = m4, m5, m6
            n20, n21, n22 = m8, m9, m10

        world_pos = [
            (
                px * m0 + py * m4 + pz * m8 + m12,
                px * m1 + py * m5 + pz * m9 + m13,
                px * m2 + py * m6 + pz * m10 + m14,
            )
            for px, py, pz in positions
        ]
        world_nrm: list[tuple[float, float, float]] = []
        for nx, ny, nz in normals:
            rx = nx * n00 + ny * n10 + nz * n20
            ry = nx * n01 + ny * n11 + nz * n21
            rz = nx * n02 + ny * n12 + nz * n22
            ln = sqrt(rx * rx + ry * ry + rz * rz)
            world_nrm.append((rx / ln, ry / ln, rz / ln) if ln > 1e-12 else (0.0, 0.0, 0.0))

        triangles = [
            Triangle(
                mat,
                [world_pos[ia], world_pos[ib], world_pos[ic]],
                [uvs[ia], uvs[ib], uvs[ic]],
                [world_nrm[ia], world_nrm[ib], world_nrm[ic]],
            )
            for mat, ia, ib, ic in faces
        ]
        scene.append(
            SceneObject(
                obj['name'],
                obj['groups'],
                triangles,
                (m12, m13, m14),
                visible=bool(obj['visible']),
            )
        )
    return scene


def load_level(path: Path, nmo: Nmo, hidden: bool = False) -> list[SceneObject]:
    native_scene = _load_level_native(path, nmo, hidden)
    if native_scene is not None:
        return native_scene
    cache = _cached(path, nmo)
    objects = json.loads((cache / 'objects.json').read_text(encoding='utf-8'))
    meshes = {}
    for obj_path in (cache / 'meshes').glob('*.obj'):
        found = re.search(r'_(\d+)\.obj$', obj_path.name)
        if found:
            meshes[int(found.group(1))] = obj_path
    scene = []
    for obj in objects:
        mesh, m = obj['mesh'], obj['matrix']
        if not (obj['visible'] or hidden) or not mesh or int(mesh) not in meshes or len(m) < 16:
            continue
        triangles = [
            Triangle(
                t.material,
                [place(m, p) for p in t.points],
                t.uvs,
                [turn(m, n) for n in t.normals] if t.normals else t.normals,
            )
            for t in read_obj(meshes[int(mesh)])
        ]
        scene.append(
            SceneObject(
                obj['name'],
                obj['groups'],
                triangles,
                (m[12], m[13], m[14]),
                visible=bool(obj['visible']),
            )
        )
    return scene


def load_project(folder: Path, hidden: bool = False) -> list[SceneObject]:
    manifest = json.loads((folder / 'manifest.json').read_text(encoding='utf-8'))
    all_objects = [obj for scn in manifest.get('scenes', []) for obj in scn.get('objects', [])]
    owners = mesh_owners(all_objects)
    root_groups_by_ref: dict[str, list[str]] = {}
    for grp in manifest.get('groups', []):
        gname = grp.get('name')
        if not gname:
            continue
        for ref in grp.get('objects') or ():
            root_groups_by_ref.setdefault(str(ref), []).append(str(gname))
    scene = []
    for scn in manifest.get('scenes', []):
        for obj in scn.get('objects', []):
            mesh = object_mesh(obj, owners)
            if (
                not mesh
                or (obj.get('visible') is False and not hidden)
                or not (folder / mesh).exists()
            ):
                continue
            transform = obj.get('transform', {})
            raw_matrix = transform.get('matrix')
            if isinstance(raw_matrix, list) and len(raw_matrix) == 16:
                m = [float(v) for v in raw_matrix]
                pos = (m[12], m[13], m[14])
            else:
                pos_list = object_position(obj)
                pos = (pos_list[0], pos_list[1], pos_list[2])
                rot = transform.get('rotation_euler_deg', [0, 0, 0])
                scale = transform.get('scale', [1, 1, 1])
                m = compose_matrix(pos, rot, scale)
            groups = list(obj.get('groups', []))
            for ref_key in (obj.get('id'), obj.get('name')):
                if ref_key:
                    for gname in root_groups_by_ref.get(str(ref_key), ()):
                        if gname not in groups:
                            groups.append(gname)
            triangles = [
                Triangle(
                    t.material,
                    [place(m, p) for p in t.points],
                    t.uvs,
                    [turn(m, n) for n in t.normals] if t.normals else t.normals,
                )
                for t in read_obj(folder / mesh)
            ]
            scene.append(
                SceneObject(
                    obj['name'],
                    groups,
                    triangles,
                    pos,
                    visible=obj.get('visible') is not False,
                )
            )
    return scene
