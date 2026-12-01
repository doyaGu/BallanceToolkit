"""Wavefront OBJ meshes: reading their triangles, writing new ones."""

from __future__ import annotations

import math
from pathlib import Path
from typing import NamedTuple

Vec3 = tuple[float, float, float]
UV = tuple[float, float]


def decimal(value: float) -> str:
    # Trigonometric axes can multiply two rounding residues into e-48.
    # strtof rejects these underflows; they are geometrically zero. Nine
    # significant digits also preserve float32 vertices on large maps.
    return '0' if abs(value) < 1e-12 else f'{value:.9g}'


def _unit(vector: Vec3, fallback: Vec3 = (0.0, 1.0, 0.0)) -> Vec3:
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
            material = t[1]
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
        face_normal = tuple(round(v, 6) for v in _unit(normal, facing))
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
        path.write_text('\n'.join(self.lines) + '\n', encoding='utf-8')


Box = tuple[float, float, float, float, float, float]  # x0, x1, y0, y1, z0, z1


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
