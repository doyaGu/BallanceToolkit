"""Wavefront OBJ meshes: reading their triangles, writing new ones."""

from __future__ import annotations

import math
from pathlib import Path
from typing import Iterable, NamedTuple

Vec3 = tuple[float, float, float]
UV = tuple[float, float]


def decimal(value: float) -> str:
    # Trigonometric axes can multiply two rounding residues into e-48.
    # strtof rejects these underflows; they are geometrically zero. Nine
    # significant digits also preserve float32 vertices on large maps.
    return '0' if abs(value) < 1e-12 else f'{value:.9g}'


def unit(vector: Vec3, fallback: Vec3 = (0.0, 1.0, 0.0)) -> Vec3:
    length = math.sqrt(vector[0] * vector[0] + vector[1] * vector[1] + vector[2] * vector[2])
    if length > 1e-12:
        return (vector[0] / length, vector[1] / length, vector[2] / length)
    fallback_length = math.sqrt(
        fallback[0] * fallback[0] + fallback[1] * fallback[1] + fallback[2] * fallback[2]
    )
    if fallback_length > 1e-12:
        return (
            fallback[0] / fallback_length,
            fallback[1] / fallback_length,
            fallback[2] / fallback_length,
        )
    return (0.0, 1.0, 0.0)


class Triangle(NamedTuple):
    material: str | None
    points: list[Vec3]
    uvs: list[UV] | None  # all three, or None
    normals: list[Vec3] | None  # all three, or None


def read_obj(path: Path) -> list[Triangle]:
    """The OBJ's faces, fanned into triangles."""
    vs: list[Vec3] = []
    vts: list[UV] = []
    vns: list[Vec3] = []
    triangles: list[Triangle] = []
    material = None

    def ref(table: list, index: str):
        n = int(index)
        return table[n - 1 if n > 0 else len(table) + n]

    for line in path.read_text(encoding='utf-8', errors='replace').splitlines():
        t = line.split()
        if not t:
            continue
        if t[0] == 'v':
            vs.append((float(t[1]), float(t[2]), float(t[3])))
        elif t[0] == 'vt':
            vts.append((float(t[1]), float(t[2])))
        elif t[0] == 'vn':
            vns.append((float(t[1]), float(t[2]), float(t[3])))
        elif t[0] == 'usemtl':
            material = line.strip()[6:].strip() or None
        elif t[0] == 'f':
            corners = []
            for word in t[1:]:
                parts = word.split('/')
                corners.append(
                    (
                        ref(vs, parts[0]),
                        ref(vts, parts[1]) if len(parts) > 1 and parts[1] else None,
                        ref(vns, parts[2]) if len(parts) > 2 and parts[2] else None,
                    )
                )
            for k in range(1, len(corners) - 1):
                three = (corners[0], corners[k], corners[k + 1])
                uvs = [c[1] for c in three]
                normals = [c[2] for c in three]
                triangles.append(
                    Triangle(
                        material,
                        [c[0] for c in three],
                        None if None in uvs else uvs,
                        None if None in normals else normals,
                    )
                )
    return triangles


MAX_MESH_VERTICES = 65535


class Mesh:
    """Triangles to write as an OBJ, each wound to face a given way.  A corner
    is (point, uv) or (point, uv, normal); corners without an explicit normal
    receive the oriented triangle face normal so hard edges never average
    across adjacent faces on load."""

    def __init__(self) -> None:
        self.lines: list[str] = []
        self.count = 0
        self.face_count = 0
        self.material: str | None = None
        # each distinct corner (point, uv, normal) is written once and shared,
        # so a mesh's corners can stay under the 65535 vertices a CKMesh holds
        self.corners: dict[tuple, int] = {}

    def triangle(self, material: str, facing: Vec3, *corners: tuple) -> None:
        a, b, c = (corner[0] for corner in corners)
        ab = [b[i] - a[i] for i in range(3)]
        ac = [c[i] - a[i] for i in range(3)]
        normal = (
            ab[1] * ac[2] - ab[2] * ac[1],
            ab[2] * ac[0] - ab[0] * ac[2],
            ab[0] * ac[1] - ab[1] * ac[0],
        )
        if sum(normal[i] * facing[i] for i in range(3)) < 0:
            corners = (corners[0], corners[2], corners[1])
            normal = (-normal[0], -normal[1], -normal[2])
        face_normal = tuple(round(v, 6) for v in unit(normal, facing))
        if material != self.material:
            self.lines.append(f'usemtl {material}')
            self.material = material
        refs = []
        for corner in corners:
            (x, y, z), (u, v) = corner[0], corner[1]
            point = 'v ' + ' '.join(map(decimal, (x, y, z)))
            uv = 'vt ' + ' '.join(map(decimal, (u, v)))
            corner_normal = corner[2] if len(corner) > 2 else face_normal
            vn = 'vn ' + ' '.join(map(decimal, corner_normal))
            key = (point, uv, vn)
            if key not in self.corners:
                self.lines.append(point)
                self.lines.append(uv)
                self.lines.append(vn)
                self.count += 1
                self.corners[key] = self.count
            refs.append(self.corners[key])
        self.lines.append('f ' + ' '.join(f'{r}/{r}/{r}' for r in refs))
        self.face_count += 1

    def quad(self, material: str, facing: Vec3, *corners: tuple) -> None:
        self.triangle(material, facing, corners[0], corners[1], corners[2])
        self.triangle(material, facing, corners[0], corners[2], corners[3])

    def split(self, max_vertices: int = MAX_MESH_VERTICES) -> list[Mesh]:
        """Partition this mesh into chunks each strictly within CKMesh's 16-bit vertex limit."""
        if self.count <= max_vertices:
            return [self]
        if max_vertices < 3:
            raise ValueError('max_vertices must be at least 3')
        # Reverse index -> (point_line, uv_line, vn_line)
        by_idx: list[tuple[str, str, str] | None] = [None] * (self.count + 1)
        for key, idx in self.corners.items():
            by_idx[idx] = key
        chunks: list[Mesh] = []
        cur = Mesh()
        cur_mat: str | None = None
        for line in self.lines:
            if line.startswith('usemtl '):
                cur_mat = line[7:]
                continue
            if not line.startswith('f '):
                continue
            refs = [int(tok.split('/')[0]) for tok in line[2:].split()]
            keys = [by_idx[r] for r in refs]
            new_verts = sum(1 for k in keys if k is not None and k not in cur.corners)
            if cur.face_count > 0 and cur.count + new_verts > max_vertices:
                chunks.append(cur)
                cur = Mesh()
            if cur_mat is not None and cur_mat != cur.material:
                cur.lines.append(f'usemtl {cur_mat}')
                cur.material = cur_mat
            out_refs = []
            for key in keys:
                assert key is not None
                if key not in cur.corners:
                    cur.lines.append(key[0])
                    cur.lines.append(key[1])
                    cur.lines.append(key[2])
                    cur.count += 1
                    cur.corners[key] = cur.count
                out_refs.append(cur.corners[key])
            cur.lines.append('f ' + ' '.join(f'{r}/{r}/{r}' for r in out_refs))
            cur.face_count += 1
        if cur.face_count > 0 or not chunks:
            chunks.append(cur)
        return chunks

    def write(self, path: Path) -> None:
        verts: list[str] = []
        by_mat: dict[str | None, list[str]] = {}
        cur_mat: str | None = None
        for line in self.lines:
            if line.startswith('usemtl '):
                cur_mat = line[7:].strip() or None
            elif line.startswith('f '):
                by_mat.setdefault(cur_mat, []).append(line)
            else:
                verts.append(line)
        out = list(verts)
        unassigned = by_mat.pop(None, None)
        if unassigned:
            out.extend(unassigned)
        for mat, face_lines in by_mat.items():
            out.append(f'usemtl {mat}')
            out.extend(face_lines)
        path.write_text('\n'.join(out) + '\n', encoding='utf-8')


# How far a stored normal may sit from the one CK's BuildNormals makes for
# the OBJ to leave it out: well under what lighting shows.
DERIVED_NORMAL_TOLERANCE = 5e-4


def drop_derivable_normals(path: Path, tolerance: float = DERIVED_NORMAL_TOLERANCE) -> bool:
    """Leave the vn lines out of an OBJ whose normals CK's BuildNormals rebuilds
    within tolerance, so its CKMesh stores none and the game builds them when it
    loads the level. Only for OBJs laid out as Mesh writes them (triangles, one
    vn for each v, every corner r/r/r): the vertices, their order and the faces
    stay as they are, so a script sees the same mesh. Returns whether it
    rewrote the file."""
    import numpy as np

    lines = path.read_text(encoding='utf-8').splitlines()
    points: list[list[float]] = []
    normals: list[list[float]] = []
    corners: list[int] = []
    for line in lines:
        t = line.split()
        if not t:
            continue
        if t[0] == 'v':
            points.append([float(x) for x in t[1:4]])
        elif t[0] == 'vn':
            normals.append([float(x) for x in t[1:4]])
        elif t[0] == 'f':
            if len(t) != 4:
                return False
            for word in t[1:]:
                parts = word.split('/')
                if len(parts) != 3 or parts[0] != parts[2] or parts[1] not in ('', parts[0]):
                    return False
                corners.append(int(parts[0]) - 1)
        elif t[0] in ('l', 'p'):
            return False
    if not corners or not normals or len(normals) != len(points):
        return False
    index = np.asarray(corners, dtype=np.int64).reshape(-1, 3)
    if index.min() < 0 or index.max() >= len(points):
        return False
    stored = np.asarray(normals, dtype=np.float32)
    if not np.all(np.isfinite(stored)) or not np.any(stored):
        return False  # all-zero normals are kept on purpose
    # BuildNormals: unit face normals in double from float32 corners, summed
    # in float32 at each vertex, then made unit again.
    p = np.asarray(points, dtype=np.float32).astype(np.float64)
    face = np.cross(p[index[:, 1]] - p[index[:, 0]], p[index[:, 2]] - p[index[:, 0]])
    length = np.linalg.norm(face, axis=1)
    usable = np.isfinite(length) & (length > 0.0)
    face_unit = (face[usable] / length[usable, None]).astype(np.float32)
    summed = np.zeros((len(points), 3), dtype=np.float32)
    for k in range(3):
        np.add.at(summed, index[usable, k], face_unit)
    total = summed.astype(np.float64)
    size = np.linalg.norm(total, axis=1)
    rebuilt = np.zeros_like(total)
    ok = np.isfinite(size) & (size > 0.0)
    rebuilt[ok] = total[ok] / size[ok, None]
    if not np.all(np.abs(stored - rebuilt.astype(np.float32)) <= tolerance):
        return False
    out = []
    for line in lines:
        if line.startswith('vn '):
            continue
        if line.startswith('f '):
            line = 'f ' + ' '.join(
                word.split('/')[0] + ('/' + word.split('/')[1] if word.split('/')[1] else '')
                for word in line[2:].split()
            )
        out.append(line)
    path.write_text('\n'.join(out) + '\n', encoding='utf-8')
    return True


Box = tuple[float, float, float, float, float, float]  # x0, x1, y0, y1, z0, z1
CornerKey = tuple[str, str, str]
FaceRecord = tuple[str | None, list[CornerKey], list[Vec3]]


def mesh_bbox(mesh: Mesh) -> Box | None:
    """Return axis-aligned bounds (x0, x1, y0, y1, z0, z1) of all vertices in mesh."""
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


def extract_faces(mesh: Mesh) -> list[FaceRecord]:
    """Return [(material, corner_keys, xyz_points)] for every face in a Mesh."""
    by_idx: list[CornerKey | None] = [None] * (mesh.count + 1)
    for key, idx in mesh.corners.items():
        by_idx[idx] = key
    faces: list[FaceRecord] = []
    cur_mat: str | None = None
    for line in mesh.lines:
        if line.startswith('usemtl '):
            cur_mat = line[7:]
        elif line.startswith('f '):
            refs = [int(tok.split('/')[0]) for tok in line[2:].split()]
            keys = [by_idx[r] for r in refs if by_idx[r] is not None]
            if len(keys) < 3:
                continue
            pts = [tuple(float(v) for v in k[0].split()[1:4]) for k in keys]
            faces.append((cur_mat, keys, pts))
    return faces


def append_faces(dst: Mesh, faces: list[FaceRecord]) -> None:
    """Append extracted FaceRecords into dst, preserving materials and deduplicating corners."""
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


def pack_tagged_meshes(
    items: Iterable[tuple[Iterable[str], Mesh]],
    max_vertices: int = MAX_MESH_VERTICES,
) -> list[tuple[Mesh, list[str]]]:
    """Pack tagged sub-meshes into <= max_vertices chunks, preserving exact sorted owner IDs."""
    chunks: list[tuple[Mesh, list[str]]] = []
    cur_mesh = Mesh()
    cur_owners: set[str] = set()
    for owner_ids, sub in items:
        if sub.face_count == 0 or sub.count == 0:
            continue
        if sub.count > max_vertices:
            if cur_mesh.face_count > 0:
                chunks.append((cur_mesh, sorted(cur_owners)))
                cur_mesh = Mesh()
                cur_owners = set()
            sorted_ids = sorted(set(owner_ids))
            for part_mesh in sub.split(max_vertices):
                chunks.append((part_mesh, list(sorted_ids)))
            continue
        if cur_mesh.face_count > 0 and cur_mesh.count + sub.count > max_vertices:
            chunks.append((cur_mesh, sorted(cur_owners)))
            cur_mesh = Mesh()
            cur_owners = set()
        append_faces(cur_mesh, extract_faces(sub))
        cur_owners.update(owner_ids)
    if cur_mesh.face_count > 0:
        chunks.append((cur_mesh, sorted(cur_owners)))
    return chunks


def box_intersects(a: Box, b: Box, eps: float = 0.0) -> bool:
    """True if two 3D AABBs strictly intersect (shrunk by eps along each axis)."""
    return (
        min(a[1], b[1]) - max(a[0], b[0]) > eps
        and min(a[3], b[3]) - max(a[2], b[2]) > eps
        and min(a[5], b[5]) - max(a[4], b[4]) > eps
    )


def inset_box(box: Box, eps: float = 1e-3) -> Box:
    """Shrink each axis of box by eps when its span exceeds 2 * eps."""
    out: list[float] = []
    for k in (0, 2, 4):
        lo, hi = box[k], box[k + 1]
        if hi - lo > 2 * eps:
            out.extend((lo + eps, hi - eps))
        else:
            out.extend((lo, hi))
    return (out[0], out[1], out[2], out[3], out[4], out[5])


def subtract_box(box: Box, keep: Box) -> list[Box]:
    """Subtract an axis-aligned volume `keep` from `box`, yielding up to 6 disjoint boxes."""
    overlap = tuple(
        v for k in range(0, 6, 2) for v in (max(box[k], keep[k]), min(box[k + 1], keep[k + 1]))
    )
    if any(overlap[k] >= overlap[k + 1] for k in (0, 2, 4)):
        return [box]
    result: list[Box] = []
    core = list(box)
    for k in (0, 2, 4):
        if core[k] < overlap[k]:
            slab = core.copy()
            slab[k + 1] = overlap[k]
            result.append(tuple(slab))
        if overlap[k + 1] < core[k + 1]:
            slab = core.copy()
            slab[k] = overlap[k + 1]
            result.append(tuple(slab))
        core[k : k + 2] = overlap[k : k + 2]
    return result


def write_boxes(path: Path, boxes: list[Box]) -> None:
    """An OBJ of boxes, quads with no material or UVs."""
    faces = [(3, 4, 8, 7), (1, 5, 6, 2), (1, 2, 4, 3), (5, 7, 8, 6), (1, 3, 7, 5), (2, 6, 8, 4)]
    lines = []
    for k, (x0, x1, y0, y1, z0, z1) in enumerate(boxes):
        corners = [(x, y, z) for x in (x0, x1) for y in (y0, y1) for z in (z0, z1)]
        lines += ['v ' + ' '.join(map(decimal, c)) for c in corners]
        lines += ['f ' + ' '.join(str(8 * k + i) for i in face) for face in faces]
    path.write_text('\n'.join(lines) + '\n', encoding='utf-8')


def write_box(path: Path, box: Box) -> None:
    write_boxes(path, [box])
