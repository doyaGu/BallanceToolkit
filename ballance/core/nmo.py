"""The nmo CLI: running it, reading what it exports, and placing exported
meshes in the world."""

from __future__ import annotations

import argparse
import json
import math
import os
import re
import shutil
import subprocess
from pathlib import Path

Matrix = list[float]  # 16 values, row by row; rows 0-2 the axes, row 3 the position


class Nmo:
    """One nmo executable, run on files."""

    def __init__(self, executable: str | None = None) -> None:
        executable = executable or os.environ.get('NMO', 'nmo')
        # Gameplay changes cwd to the installation directory. Resolve the
        # caller's relative CLI path before that happens.
        found = shutil.which(executable)
        self.executable = (
            str(Path(found or executable).resolve())
            if found or os.path.dirname(executable)
            else executable
        )

    def run(self, *args: str) -> str:
        result = subprocess.run([self.executable, *args], capture_output=True, text=True)
        if result.returncode != 0:
            raise RuntimeError(f'nmo {" ".join(args[:2])} failed: {result.stderr.strip()}')
        return result.stdout

    def data(self, *args: str) -> dict:
        """The "data" of a command run with -f json."""
        return json.loads(self.run('-f', 'json', *args))['data']

    def objects(self, path: Path, class_name: str) -> list[dict]:
        """object export --class: each object's id, name and fields."""
        return self.data('object', 'export', '--class', class_name, str(path))['objects']

    def group_list(self, path: Path) -> list[dict]:
        return self.data('group', 'list', str(path))['groups']

    def group_members(self, path: Path, group_id: int) -> list[dict]:
        return self.data('group', 'show', '--id', str(group_id), str(path))['members']

    def groups(self, path: Path) -> dict[str, list[dict]]:
        """Each group's members, by group name."""
        return {
            group['name']: self.group_members(path, group['id']) for group in self.group_list(path)
        }

    def export_mesh(self, path: Path, mesh_id: int, folder: Path) -> None:
        self.run('mesh', 'export', '--id', str(mesh_id), '-d', str(folder), str(path))

    def export_meshes(self, path: Path, folder: Path) -> None:
        self.run('mesh', 'export', '--all', '-d', str(folder), str(path))


def add_nmo_argument(parser: argparse.ArgumentParser) -> None:
    parser.add_argument(
        '--nmo',
        default=os.environ.get('NMO', 'nmo'),
        help='nmo CLI to run (default: $NMO or nmo on PATH)',
    )


def field_values(obj: dict) -> dict:
    """An exported object's fields, name to value."""
    return {f['name']: f.get('value') for f in obj['fields']}


TOKEN_RE = re.compile(r'[^\s()\[\],;]+')
_MATRIX_TOKEN_RE = TOKEN_RE


def parse_floats(text: str, count: int) -> tuple[float, ...] | None:
    """Parse exactly `count` finite floats from a Virtools CLI text field, or None."""
    tokens = TOKEN_RE.findall(text or '')
    if len(tokens) != count:
        return None
    out: list[float] = []
    for tok in tokens:
        try:
            v = float(tok)
        except ValueError:
            return None
        if not math.isfinite(v):
            return None
        out.append(v)
    return tuple(out)


def parse_vec3(text: str) -> tuple[float, float, float] | None:
    """Parse a 3-element finite vector from a Virtools CLI text field, or None."""
    vals = parse_floats(text, 3)
    return (vals[0], vals[1], vals[2]) if vals is not None else None


def matrix_of(text: str) -> Matrix:
    """The 16 finite floats of an exported 4x4 matrix, or [] if malformed."""
    vals = parse_floats(text, 16)
    return list(vals) if vals is not None else []


def object_matrix(obj: dict) -> Matrix:
    """Compose the 4x4 world matrix for a manifest object dictionary."""
    transform = obj.get('transform', {})
    return compose_matrix(
        transform.get('position', [0.0, 0.0, 0.0]),
        transform.get('rotation_euler_deg', [0.0, 0.0, 0.0]),
        transform.get('scale', [1.0, 1.0, 1.0]),
    )


def compose_matrix(
    position: tuple[float, float, float] | list[float] = (0.0, 0.0, 0.0),
    rotation_euler_deg: tuple[float, float, float] | list[float] = (0.0, 0.0, 0.0),
    scale: tuple[float, float, float] | list[float] = (1.0, 1.0, 1.0),
) -> Matrix:
    """Compose a 4x4 Virtools world matrix matching src/project/scene_authoring.c."""
    rx, ry, rz = (math.radians(float(v)) for v in rotation_euler_deg)
    cx, sx = math.cos(rx), math.sin(rx)
    cy, sy = math.cos(ry), math.sin(ry)
    cz, sz = math.cos(rz), math.sin(rz)
    r00 = cy * cz
    r01 = cy * sz
    r02 = -sy
    r10 = sx * sy * cz - cx * sz
    r11 = sx * sy * sz + cx * cz
    r12 = sx * cy
    r20 = cx * sy * cz + sx * sz
    r21 = cx * sy * sz - sx * cz
    r22 = cx * cy
    sx0, sy0, sz0 = (float(v) for v in scale)
    px, py, pz = (float(v) for v in position)
    return [
        sx0 * r00, sx0 * r01, sx0 * r02, 0.0,
        sy0 * r10, sy0 * r11, sy0 * r12, 0.0,
        sz0 * r20, sz0 * r21, sz0 * r22, 0.0,
        px, py, pz, 1.0,
    ]


def place(m: Matrix, p: tuple[float, float, float]) -> tuple[float, float, float]:
    """A point of an object's mesh where the object's world matrix puts it."""
    return tuple(p[0] * m[i] + p[1] * m[4 + i] + p[2] * m[8 + i] + m[12 + i] for i in range(3))


def turn(m: Matrix, n: tuple[float, float, float]) -> tuple[float, float, float]:
    """A surface normal of an object's mesh turned into world space
    (inverse-transpose of the upper 3x3, normalized)."""
    r0 = (m[0], m[1], m[2])
    r1 = (m[4], m[5], m[6])
    r2 = (m[8], m[9], m[10])
    c0 = (
        r1[1] * r2[2] - r1[2] * r2[1],
        r1[2] * r2[0] - r1[0] * r2[2],
        r1[0] * r2[1] - r1[1] * r2[0],
    )
    c1 = (
        r2[1] * r0[2] - r2[2] * r0[1],
        r2[2] * r0[0] - r2[0] * r0[2],
        r2[0] * r0[1] - r2[1] * r0[0],
    )
    c2 = (
        r0[1] * r1[2] - r0[2] * r1[1],
        r0[2] * r1[0] - r0[0] * r1[2],
        r0[0] * r1[1] - r0[1] * r1[0],
    )
    det = r0[0] * c0[0] + r0[1] * c0[1] + r0[2] * c0[2]
    if abs(det) > 1e-12:
        raw = tuple((n[0] * c0[i] + n[1] * c1[i] + n[2] * c2[i]) / det for i in range(3))
    else:
        raw = tuple(n[0] * r0[i] + n[1] * r1[i] + n[2] * r2[i] for i in range(3))
    length = math.sqrt(sum(v * v for v in raw))
    if length <= 1e-12:
        return (0.0, 0.0, 0.0)
    return tuple(v / length for v in raw)


def into(m: Matrix, p: tuple[float, float, float], w: float = 1.0) -> tuple[float, float, float]:
    """A world point (w 1) or direction (w 0) in the frame of an object placed
    by m, unscaled."""
    d = [p[i] - m[12 + i] * w for i in range(3)]
    out = tuple(sum(d[k] * m[4 * i + k] for k in range(3)) for i in range(3))
    if w == 0.0:
        length = math.sqrt(sum(v * v for v in out))
        if length > 1e-12:
            return tuple(v / length for v in out)
    return out
