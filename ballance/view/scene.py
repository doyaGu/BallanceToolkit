"""The objects of a level to draw: from a level file, read through the nmo
CLI (and kept in a cache by the file's time), or from the folder a level
was built in (its manifest.json and OBJ meshes)."""

from __future__ import annotations

import hashlib
import json
import os
import re
import shutil
import tempfile
from dataclasses import dataclass
from pathlib import Path

from ..core.nmo import Nmo, compose_matrix, field_values, matrix_of, place, turn
from ..core.obj import Triangle, read_obj
from ..core.project import mesh_owners, object_mesh

# Hidden objects are left out, as the game does; and so is the cloud plane.
LEFT_OUT = {'SkyLayer'}


@dataclass
class SceneObject:
    name: str
    groups: list[str]
    triangles: list[Triangle]  # in the world
    at: tuple[float, float, float]  # its position


def load(source: Path, nmo: Nmo, hidden: bool = False) -> list[SceneObject]:
    """The visible objects of a level file, or of a folder holding a built
    level's manifest.json; with hidden, the hidden ones too (the invisible
    floors the ball still rolls against)."""
    scene = load_project(source, hidden) if source.is_dir() else load_level(source, nmo, hidden)
    return [obj for obj in scene if obj.name not in LEFT_OUT]


def level_objects(path: Path, nmo: Nmo) -> list[dict]:
    """Every 3D object of a level file, hidden or not, with or without a
    mesh: name, mesh, world matrix, visible and groups (read once, then kept
    in the cache)."""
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


def load_level(path: Path, nmo: Nmo, hidden: bool = False) -> list[SceneObject]:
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
        scene.append(SceneObject(obj['name'], obj['groups'], triangles, (m[12], m[13], m[14])))
    return scene


def load_project(folder: Path, hidden: bool = False) -> list[SceneObject]:
    manifest = json.loads((folder / 'manifest.json').read_text(encoding='utf-8'))
    owners = mesh_owners(
        [obj for scn in manifest.get('scenes', []) for obj in scn.get('objects', [])]
    )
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
            pos = transform.get('position', [0, 0, 0])
            rot = transform.get('rotation_euler_deg', [0, 0, 0])
            scale = transform.get('scale', [1, 1, 1])
            m = compose_matrix(pos, rot, scale)
            triangles = [
                Triangle(
                    t.material,
                    [place(m, p) for p in t.points],
                    t.uvs,
                    [turn(m, n) for n in t.normals] if t.normals else t.normals,
                )
                for t in read_obj(folder / mesh)
            ]
            scene.append(SceneObject(obj['name'], obj.get('groups', []), triangles, tuple(pos)))
    return scene
