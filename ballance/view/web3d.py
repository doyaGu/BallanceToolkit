"""A built level as data for the browser's 3D view (`ballance/view3d.js`).

The scene's triangles are merged into batches, one per sector and material,
and sent as one block of little-endian float32: every batch's positions,
then their normals, then their texture coordinates.  `meta` says where each
batch starts; textures go as PNGs keyed by file name.
"""

from __future__ import annotations

import io
import re
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import numpy as np
from PIL import Image

from ..extract.scene import SceneObject
from ..game.materials import load_presets, textures_by_material
from .render import colour_of

SECTOR_PREFIX = re.compile(r'A(\d+)_')
SAFE_KEY = re.compile(r'[^a-z0-9_.-]')


@dataclass
class WebScene:
    meta: dict[str, Any]
    data: bytes
    textures: dict[str, bytes] = field(default_factory=dict)  # key -> PNG


def sector_of(obj: SceneObject) -> int:
    for group in obj.groups:
        if group.startswith('Sector_'):
            try:
                return int(group.split('_')[1])
            except ValueError:
                pass
    named = SECTOR_PREFIX.match(obj.name)
    return int(named[1]) if named else 0


def _object_arrays(obj: SceneObject) -> tuple[np.ndarray, np.ndarray, np.ndarray, list[str | None]]:
    """Positions (N, 3, 3), normals (N, 3, 3), uvs (N, 3, 2) and each triangle's material."""
    packed = obj.packed
    if packed is not None:
        positions = np.asarray(packed.positions, dtype=np.float32)
        normals = np.asarray(packed.normals, dtype=np.float32)
        uvs = np.asarray(packed.uvs, dtype=np.float32)
        materials = [
            packed.material_name(int(mat), int(slot))
            for mat, slot in zip(packed.tri_material_id, packed.tri_material_slot)
        ]
        return positions, normals, uvs, materials
    triangles = obj.triangles
    count = len(triangles)
    positions = np.zeros((count, 3, 3), dtype=np.float32)
    normals = np.zeros((count, 3, 3), dtype=np.float32)
    uvs = np.zeros((count, 3, 2), dtype=np.float32)
    for index, triangle in enumerate(triangles):
        positions[index] = triangle.points
        if triangle.normals:
            normals[index] = triangle.normals
        if triangle.uvs:
            uvs[index] = triangle.uvs
    return positions, normals, uvs, [triangle.material for triangle in triangles]


def _fill_flat_normals(positions: np.ndarray, normals: np.ndarray) -> None:
    """Faces without normals get their own."""
    missing = ~np.any(normals, axis=(1, 2))
    if not missing.any():
        return
    p = positions[missing]
    face = np.cross(p[:, 1] - p[:, 0], p[:, 2] - p[:, 0])
    length = np.linalg.norm(face, axis=1, keepdims=True)
    face = np.divide(face, length, out=np.zeros_like(face), where=length > 0)
    normals[missing] = face[:, None, :]


class TextureFolder:
    """The game's textures as PNGs, read once per file."""

    def __init__(self, folder: Path | None) -> None:
        self.folder = folder if folder is not None and folder.is_dir() else None
        self.by_material = textures_by_material() if self.folder else {}
        self.files = (
            {path.name.lower(): path for path in self.folder.iterdir()} if self.folder else {}
        )
        self._png: dict[str, tuple[bytes, bool] | None] = {}

    def key(self, material: str | None) -> str | None:
        name = self.by_material.get(material or '')
        if not name or name.lower() not in self.files:
            return None
        return SAFE_KEY.sub('_', name.lower().rsplit('.', 1)[0])

    def png(self, material: str | None) -> tuple[str, bytes, bool] | None:
        """The material's texture: its key, PNG bytes and whether it is see-through."""
        key = self.key(material)
        if key is None:
            return None
        if key not in self._png:
            path = self.files[str(self.by_material[material or '']).lower()]
            try:
                image = Image.open(path).convert('RGBA')
            except OSError:
                self._png[key] = None
            else:
                alpha = image.getchannel('A')
                see_through = alpha.getextrema()[0] < 250
                if not see_through:
                    image = image.convert('RGB')
                out = io.BytesIO()
                image.save(out, 'PNG')
                self._png[key] = (out.getvalue(), see_through)
        found = self._png[key]
        return None if found is None else (key, *found)


SEE_THROUGH_MATERIALS = ('Glas', 'Schatten', '_fade', 'Verlauf')
ENVIRONMENT_MARK = 'environment'  # a texture reflected by the view (sphere map), as on rails


def _presets() -> dict[str, dict[str, Any]]:
    try:
        return {m['name']: m for m in load_presets()}
    except (OSError, ValueError):
        return {}


def _shading(material: str | None, colour: tuple[int, int, int], presets: dict) -> dict[str, Any]:
    """The material's colours as Virtools lights it: diffuse (with alpha),
    emissive, specular and its power.  Without a preset, the preview colour."""
    preset = presets.get(material or '')
    if preset is None:
        return {
            'diffuse': [round(c / 255, 3) for c in colour] + [1.0],
            'emissive': [0.0, 0.0, 0.0],
            'specular': [0.0, 0.0, 0.0],
            'power': 1.0,
            'environment': False,
        }
    texture = str(preset.get('texture') or '')
    return {
        'diffuse': [round(float(v), 3) for v in preset.get('diffuse', [1, 1, 1, 1])[:4]],
        'emissive': [round(float(v), 3) for v in preset.get('emissive', [0, 0, 0])[:3]],
        'specular': [round(float(v), 3) for v in preset.get('specular', [0, 0, 0])[:3]],
        'power': float(preset.get('specular_power') or 1.0),
        'environment': ENVIRONMENT_MARK in texture.lower(),
    }


def web_scene(
    scene: list[SceneObject],
    textures: TextureFolder,
    *,
    skip: tuple[str, ...] = ('SkyLayer',),
    unframed: tuple[str, ...] = (),
) -> WebScene:
    """The scene, batched by sector and material, for view3d.js.  Objects
    named with a prefix in skip are left out; those in unframed are drawn but
    left out of the bounds the view frames (tall scenery, say)."""
    framed: list[np.ndarray] = []
    groups: dict[tuple[int, str | None, tuple[int, int, int]], list[tuple[np.ndarray, ...]]] = {}
    for obj in scene:
        if not obj.visible or obj.triangle_count == 0 or obj.name.startswith(skip):
            continue
        positions, normals, uvs, materials = _object_arrays(obj)
        _fill_flat_normals(positions, normals)
        if not (unframed and obj.name.startswith(unframed)):
            framed.append(positions.reshape(-1, 3))
        sector = sector_of(obj)
        names = np.array([m or '' for m in materials])
        for material in dict.fromkeys(materials):
            chosen = names == (material or '')
            key = (sector, material, colour_of(obj, material))
            groups.setdefault(key, []).append((positions[chosen], normals[chosen], uvs[chosen]))

    presets = _presets()
    batches: list[dict[str, Any]] = []
    blocks: tuple[list[np.ndarray], list[np.ndarray], list[np.ndarray]] = ([], [], [])
    used: dict[str, bytes] = {}
    first = 0
    for (sector, material, colour), parts in sorted(
        groups.items(), key=lambda item: (item[0][0], item[0][1] or '')
    ):
        positions = np.concatenate([p[0] for p in parts])
        count = positions.shape[0]
        blocks[0].append(positions)
        blocks[1].append(np.concatenate([p[1] for p in parts]))
        blocks[2].append(np.concatenate([p[2] for p in parts]))
        texture = textures.png(material)
        if texture is not None:
            used[texture[0]] = texture[1]
        batches.append(
            {
                'sector': sector,
                'material': material,
                'texture': texture[0] if texture else None,
                **_shading(material, colour, presets),
                'blend': bool(texture and texture[2])
                or any(mark in (material or '') for mark in SEE_THROUGH_MATERIALS),
                'first': first,
                'count': count,
            }
        )
        first += count

    if framed or first:
        everything = np.concatenate(framed) if framed else np.concatenate(blocks[0]).reshape(-1, 3)
        low = everything.min(axis=0).tolist()
        high = everything.max(axis=0).tolist()
    else:
        low = high = [0.0, 0.0, 0.0]
    data = b''.join(
        np.ascontiguousarray(np.concatenate(block) if block else np.zeros(0), dtype='<f4').tobytes()
        for block in blocks
    )
    meta = {
        'format': 1,
        'triangles': first,
        'bounds': [[round(v, 3) for v in low], [round(v, 3) for v in high]],
        'batches': batches,
    }
    return WebScene(meta, data, used)
