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
from typing import Any

from . import libnmo
from .nmo_native import (
    NativeMeshView,
    NativeNmo,
    NativeNmoError,
    NativeSceneGeometry,
    discover_data_dir,
    discover_library,
)

Matrix = list[float]  # 16 values, row by row; rows 0-2 the axes, row 3 the position

_SHARED_NATIVE: dict[tuple[str, str], NativeNmo] = {}


def _get_shared_native(library_path: Path, data_dir: Path | None) -> NativeNmo:
    key = (str(library_path.resolve()), str(data_dir.resolve()) if data_dir else '')
    inst = _SHARED_NATIVE.get(key)
    if inst is None:
        inst = NativeNmo(library_path, data_dir)
        _SHARED_NATIVE[key] = inst
    return inst


class Nmo:
    """One nmo executable, accelerated in-process by libnmo's C API when available."""

    def __init__(
        self,
        executable: str | None = None,
        *,
        use_native: bool | None = None,
        library_path: str | Path | None = None,
    ) -> None:
        executable = executable or os.environ.get('NMO', 'nmo')
        # Gameplay changes cwd to the installation directory. Resolve the
        # caller's relative CLI path before that happens.
        found = shutil.which(executable)
        self.executable = (
            str(Path(found or executable).resolve())
            if found or os.path.dirname(executable)
            else executable
        )
        libnmo.pin_data_dir(self.executable)
        self._use_native = use_native
        self._explicit_library = Path(library_path) if library_path is not None else None
        self._native_checked = False
        self._native: NativeNmo | None = None

    def _can_use_native(self) -> bool:
        if self._use_native is False:
            return False
        if type(self).run is not Nmo.run or type(self).data is not Nmo.data:
            return False
        if 'run' in self.__dict__ or 'data' in self.__dict__:
            return False
        return True

    def _get_native(self) -> NativeNmo | None:
        if not self._can_use_native():
            return None
        if self._native_checked:
            return self._native
        self._native_checked = True
        lib_path = (
            self._explicit_library
            if self._explicit_library is not None
            else discover_library(self.executable)
        )
        if lib_path is None or not lib_path.is_file():
            return None
        try:
            self._native = _get_shared_native(lib_path, discover_data_dir(self.executable))
        except (OSError, ImportError, RuntimeError):
            self._native = None
        return self._native

    @property
    def native_available(self) -> bool:
        """Whether in-process libnmo C API acceleration is active for this instance."""
        return self._get_native() is not None

    def invalidate(self, path: Path | str | None = None) -> None:
        """Invalidate any cached in-process libnmo document handle for `path`."""
        native = self._native if self._native_checked else None
        if native is not None:
            native.invalidate(path)

    def run(self, *args: str) -> str:
        result = subprocess.run(
            [self.executable, *args],
            capture_output=True,
            text=True,
            encoding='utf-8',
            errors='replace',
        )
        if result.returncode != 0:
            raise RuntimeError(f'nmo {" ".join(args[:2])} failed: {result.stderr.strip()}')
        if self._native is not None:
            for idx, arg in enumerate(args[:-1]):
                if arg in ('-o', '--output'):
                    self._native.invalidate(args[idx + 1])
        return result.stdout

    def _try_native_data(self, args: tuple[str, ...]) -> dict[str, Any] | None:
        native = self._get_native()
        if native is None:
            return None
        n = len(args)
        try:
            if n == 3 and args[0] == 'convert' and args[1] == 'version':
                return native.version_info(args[2])
            if n == 3 and args[0] == 'object' and args[1] == 'list':
                objs = native.object_list(args[2])
                return {'count': len(objs), 'objects': objs}
            if n == 5 and args[0] == 'object' and args[1] == 'export' and args[2] == '--class':
                objs = native.export_class(args[4], args[3], derived=True)
                return {'count': len(objs), 'objects': objs}
            if n == 5 and args[0] == 'object' and args[1] == 'export' and args[2] == '--id':
                obj = native.export_object(args[4], int(args[3]))
                return {'count': 1, 'objects': [obj]}
            if n == 3 and args[0] == 'group' and args[1] == 'list':
                groups = native.group_list(args[2])
                return {'count': len(groups), 'groups': groups}
            if n == 5 and args[0] == 'group' and args[1] == 'show' and args[2] == '--id':
                return native.group_show(args[4], int(args[3]))
            if n == 3 and args[0] == 'mesh' and args[1] == 'list':
                meshes = native.mesh_list(args[2])
                return {'count': len(meshes), 'meshes': meshes}
        except (NativeNmoError, ValueError):
            return None
        return None

    def data(self, *args: str) -> dict:
        """The "data" of a command run with -f json (accelerated in-process when possible)."""
        native_result = self._try_native_data(args)
        if native_result is not None:
            return native_result
        return json.loads(self.run('-f', 'json', *args))['data']

    def objects(self, path: Path, class_name: str) -> list[dict]:
        """object export --class: each object's id, name and fields."""
        native = self._get_native()
        if native is not None:
            try:
                return native.export_class(path, class_name, derived=True)
            except NativeNmoError:
                pass
        return self.data('object', 'export', '--class', class_name, str(path))['objects']

    def group_list(self, path: Path) -> list[dict]:
        native = self._get_native()
        if native is not None:
            try:
                return native.group_list(path)
            except NativeNmoError:
                pass
        return self.data('group', 'list', str(path))['groups']

    def group_members(self, path: Path, group_id: int) -> list[dict]:
        native = self._get_native()
        if native is not None:
            try:
                return native.group_show(path, group_id)['members']
            except NativeNmoError:
                pass
        return self.data('group', 'show', '--id', str(group_id), str(path))['members']

    def groups(self, path: Path) -> dict[str, list[dict]]:
        """Each group's members, by group name."""
        native = self._get_native()
        if native is not None:
            try:
                return native.groups(path)
            except NativeNmoError:
                pass
        return {
            group['name']: self.group_members(path, group['id']) for group in self.group_list(path)
        }

    def mesh_view(
        self,
        path: Path,
        mesh_id: int,
        *,
        include_materials: bool = False,
    ) -> NativeMeshView | None:
        """Direct binary CKMesh geometry view via libnmo, or None if unavailable."""
        native = self._get_native()
        if native is None or not native.has_mesh_view_api:
            return None
        try:
            return native.mesh_view(path, mesh_id, include_materials=include_materials)
        except NativeNmoError:
            return None

    def mesh_views(
        self,
        path: Path,
        *,
        include_materials: bool = False,
    ) -> dict[int, NativeMeshView] | None:
        """All CKMesh binary geometry views in `path`, or None if unavailable."""
        native = self._get_native()
        if native is None or not native.has_mesh_view_api:
            return None
        try:
            return native.mesh_views(path, include_materials=include_materials)
        except NativeNmoError:
            return None

    def extract_scene_geometry(
        self,
        path: Path,
        *,
        include_hidden: bool = False,
        derive_normals: bool = True,
        all_3d_entities: bool = False,
    ) -> NativeSceneGeometry | None:
        """Extract flat world-space scene triangle buffers directly in C, or None if unavailable."""
        native = self._get_native()
        if native is None or not native.has_scene_extract_api:
            return None
        try:
            return native.extract_scene_geometry(
                path,
                include_hidden=include_hidden,
                derive_normals=derive_normals,
                all_3d_entities=all_3d_entities,
            )
        except NativeNmoError:
            return None

    def export_mesh(self, path: Path, mesh_id: int, folder: Path) -> None:
        self.run('mesh', 'export', '--id', str(mesh_id), '-d', str(folder), str(path))

    def export_meshes(self, path: Path, folder: Path) -> None:
        self.run('mesh', 'export', '--all', '-d', str(folder), str(path))

    def export_gltf(
        self,
        path: Path,
        output_glb: Path,
        *,
        embed_textures: bool = True,
        color_key: bool = True,
    ) -> dict[str, int] | None:
        """Export a `.nmo` file to binary glTF 2.0 (`.glb`), in-process when available."""
        native = self._get_native()
        if native is not None:
            return native.export_gltf(
                path, output_glb, embed_textures=embed_textures, color_key=color_key
            )
        cmd = ['scene', 'export']
        if not embed_textures:
            cmd.append('--external-textures')
        if not color_key:
            cmd.append('--no-color-key')
        cmd.extend([str(path), '-o', str(output_glb)])
        self.run(*cmd)
        return None

    def create_object_with_fields(
        self,
        nmo_in: Path,
        nmo_out: Path,
        class_name: str,
        name: str,
        fields: list[tuple[str, str]],
        *,
        mesh_targets: set[str] | None = None,
    ) -> tuple[int, dict[str, int], dict[str, int]] | None:
        """In-process object creation + field writes when libnmo edit API is loaded."""
        native = self._get_native()
        if native is None or not native.has_edit_api:
            return None
        return native.create_object_with_fields(
            nmo_in, nmo_out, class_name, name, fields, mesh_targets=mesh_targets
        )

    def apply_edit_plan(
        self,
        input_path: Path,
        output_path: Path,
        plan_payload: dict[str, Any],
    ) -> bool:
        """Apply a v2 edit plan in-process via libnmo; returns False if CLI fallback is needed."""
        native = self._get_native()
        if native is None or not native.has_edit_api:
            return False
        native.apply_edit_plan(input_path, output_path, plan_payload)
        return True


def has_view(nmo: Nmo) -> bool:
    """Whether the nmo CLI can open a window (a build with -DNMO_VIEWER=ON)."""
    try:
        result = subprocess.run(
            [nmo.executable, 'behavior', 'run', '--window', os.devnull + '.nmo'],
            capture_output=True,
            text=True,
            timeout=10,
            encoding='utf-8',
            errors='replace',
        )
    except (OSError, subprocess.TimeoutExpired):
        return False
    return 'NMO_VIEWER' not in result.stdout + result.stderr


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
        sx0 * r00,
        sx0 * r01,
        sx0 * r02,
        0.0,
        sy0 * r10,
        sy0 * r11,
        sy0 * r12,
        0.0,
        sz0 * r20,
        sz0 * r21,
        sz0 * r22,
        0.0,
        px,
        py,
        pz,
        1.0,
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
