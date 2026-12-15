"""The mechanisms of an original level, where the game puts them.

A level holds only a placeholder for each mechanism (P_Modul_NN_MM, hidden),
each box (P_Box_MM) and each loose ball (P_Ball_Paper_MM, ...);
Levelinit copies the module's template from 3D Entities/PH over it, the
template's objects placed by the placeholder's world matrix.  Here the
templates' parts are placed the same way, as scene objects the terrain can
take for ground (the parts the ball rolls on: bridges, plates, the seesaw,
the stone on its box, ...), and the fans are found apart: their lift is no
ground but a way up, for the explorer to try.
"""

from __future__ import annotations

import math
import re
from collections.abc import Iterable, Iterator
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from ..core.nmo import Nmo, place, turn
from ..core.obj import Triangle, read_obj
from ..extract.scene import (
    PackedGeometry,
    SceneObject,
    cached_level as _cached,
    level_objects,
    load_level,
)
from .terrain import Point3

PLACEHOLDER = re.compile(r'^(P_Modul_\d+|P_Box|P_Ball_(?:Paper|Wood|Stone))_\d+[A-Za-z]*$')
# mechanisms, and the boxes and loose balls to push
FAN = 'P_Modul_18'
PUSHER = 'P_Modul_01'
STONE_STACK = 'P_Modul_34'
SWITCH_BRIDGE = 'P_Modul_37'
NO_GROUND = {FAN, 'P_Modul_26'}  # the fan's air and the sack on its rope
# Visual-only template parts with physical=false in motion_catalog.json (no IVP collision).
NO_GROUND_PARTS = {'P_Modul_19_Axis', 'P_Modul_08_Fix'}
PUSHABLE = {'P_Box', 'P_Ball_Paper', 'P_Ball_Wood', 'P_Ball_Stone'}
COLLISION = re.compile(r'_Coll?\d*_')  # a mesh the physics collides with, not one drawn


@dataclass
class Placed:
    name: str  # the placeholder's
    kind: str
    matrix: list[float]
    sector: int | None

    @property
    def at(self) -> tuple[float, float, float]:
        return (self.matrix[12], self.matrix[13], self.matrix[14])


_templates: dict[tuple[Path, str], list[SceneObject]] = {}


def template(game: Path, nmo: Nmo, kind: str) -> list[SceneObject]:
    """The parts of a mechanism's template (3D Entities/PH), loaded once."""
    if (game, kind) not in _templates:
        path = game / '3D Entities' / 'PH' / f'{kind}.nmo'
        parts = load_level(path, nmo, hidden=True) if path.is_file() else []
        _templates[(game, kind)] = _colliding(path, nmo, parts) if parts else parts
    return _templates[(game, kind)]


def _box(points) -> tuple[list[float], list[float]]:
    return (
        [min(p[k] for p in points) for k in range(3)],
        [max(p[k] for p in points) for k in range(3)],
    )


def _colliding(path: Path, nmo: Nmo, parts: list[SceneObject]) -> list[SceneObject]:
    """The parts as the physics has them: where a template has collision
    meshes of its own (the convex pieces a body is physicalized with, drawn
    nowhere), a part is those of them that lie in its mesh's room, placed as
    it is, in place of the mesh drawn.  A plank with a cut-out target is a
    plank to roll on."""
    cache = _cached(path, nmo)
    meshes = {}
    for obj_path in (cache / 'meshes').glob('*.obj'):
        found = re.search(r'_(\d+)\.obj$', obj_path.name)
        if found:
            meshes[int(found.group(1))] = obj_path
    objects = {o['name']: o for o in level_objects(path, nmo)}
    drawn = {int(o['mesh']) for o in objects.values() if o.get('mesh')}
    pieces = [
        (number, read_obj(file)) for number, file in sorted(meshes.items())
        if number not in drawn and COLLISION.search(file.name)
    ]
    if not pieces:
        return parts
    rooms = {}  # by mesh drawn: parts drawn with one mesh are given the same pieces
    for part in parts:
        o = objects.get(part.name)
        if o and o.get('mesh') and int(o['mesh']) in meshes and int(o['mesh']) not in rooms:
            mesh = int(o['mesh'])
            rooms[mesh] = _box([p for t in read_obj(meshes[mesh]) for p in t.points])
    given: dict[int, list] = {}
    for _, triangles in pieces:
        low, high = _box([p for t in triangles for p in t.points])
        best, most = None, 0.0
        for name, (a, b) in rooms.items():
            shared = 1.0
            for k in range(3):
                shared *= max(0.0, min(high[k], b[k]) - max(low[k], a[k]))
            if shared > most:
                best, most = name, shared
        if best is not None:
            given.setdefault(best, []).extend(triangles)
    found = []
    for part in parts:
        o = objects.get(part.name) or {}
        mesh = int(o['mesh']) if o.get('mesh') else None
        if mesh not in given:
            found.append(part)
            continue
        m = o['matrix']
        triangles = [
            Triangle(t.material, [place(m, p) for p in t.points], t.uvs,
                     [turn(m, n) for n in t.normals] if t.normals else t.normals)
            for t in given[mesh]
        ]
        found.append(SceneObject(part.name, part.groups, triangles, part.at))
    return found


def placed(level: Path, nmo: Nmo) -> list[Placed]:
    """The level's mechanism placeholders."""
    found = []
    for obj in level_objects(level, nmo):
        match = PLACEHOLDER.match(obj['name'])
        if not match or len(obj['matrix']) < 16:
            continue
        sector = next(
            (int(g[7:]) for g in obj['groups'] if re.fullmatch(r'Sector_\d+', g)), None
        )
        found.append(Placed(obj['name'], match.group(1), obj['matrix'], sector))
    return found


def ground_parts(
    level: Path,
    game: Path,
    nmo: Nmo,
    moved: dict[tuple[str, str], tuple] | None = None,
    pushables: bool = False,
) -> list[SceneObject]:
    """The mechanisms' parts the ball may roll on, placed, as floors; a part
    in moved ((placeholder, part) -> (dx, dy, dz)) where it went; with
    pushables, the boxes and loose balls too (which the ball shoves aside
    as it rolls, so they are no ground and no wall to it)."""
    moved = moved or {}
    parts = []
    for p in placed(level, nmo):
        if p.kind in NO_GROUND or (not pushables and p.kind in PUSHABLE):
            continue
        m = p.matrix
        rot = np.array(
            [[m[0], m[1], m[2]], [m[4], m[5], m[6]], [m[8], m[9], m[10]]],
            dtype=np.float64,
        )
        det = float(np.linalg.det(rot))
        nrm_mat = np.linalg.inv(rot).T if abs(det) > 1e-12 else rot
        for obj in template(game, nmo, p.kind):
            if obj.name in NO_GROUND_PARTS:
                continue
            dx, dy, dz = moved.get((p.name, obj.name), (0.0, 0.0, 0.0))

            def at(q, m=m, dx=dx, dy=dy, dz=dz):
                x, y, z = place(m, q)
                return (x + dx, y + dy, z + dz)

            packed = getattr(obj, 'packed', None)
            if packed is not None and packed.triangle_count > 0:
                trans = np.array([m[12] + dx, m[13] + dy, m[14] + dz], dtype=np.float64)
                pos = np.asarray(packed.positions, dtype=np.float64) @ rot + trans
                raw_nrm = np.asarray(packed.normals, dtype=np.float64) @ nrm_mat
                nrm_len = np.linalg.norm(raw_nrm, axis=-1, keepdims=True)
                nrm = np.where(nrm_len > 1e-12, raw_nrm / np.where(nrm_len > 1e-12, nrm_len, 1.0), 0.0)
                lo = pos.min(axis=(0, 1))
                hi = pos.max(axis=(0, 1))
                parts.append(
                    SceneObject(
                        f'{p.name}:{obj.name}',
                        ['Phys_Floors', 'Mechanism', p.kind],
                        None,
                        at(obj.at),
                        packed=PackedGeometry(
                            positions=pos,
                            normals=nrm,
                            uvs=packed.uvs,
                            tri_material_id=packed.tri_material_id,
                            tri_material_slot=packed.tri_material_slot,
                            material_names_by_id=packed.material_names_by_id,
                            bbox_min=(float(lo[0]), float(lo[1]), float(lo[2])),
                            bbox_max=(float(hi[0]), float(hi[1]), float(hi[2])),
                        ),
                    )
                )
                continue
            triangles = [
                Triangle(
                    t.material,
                    [at(q) for q in t.points],
                    t.uvs,
                    [turn(m, n) for n in t.normals] if t.normals else t.normals,
                )
                for t in obj.triangles
            ]
            parts.append(
                SceneObject(
                    f'{p.name}:{obj.name}',
                    ['Phys_Floors', 'Mechanism', p.kind],
                    triangles,
                    at(obj.at),
                )
            )
    return parts


def fans(level: Path, nmo: Nmo) -> list[Placed]:
    return [p for p in placed(level, nmo) if p.kind == FAN]


@dataclass(frozen=True, slots=True)
class FanField:
    low: Point3
    high: Point3


@dataclass(frozen=True, slots=True)
class BridgeSwitch:
    part: str
    pedal: Point3
    towards: tuple[float, float]

    def opened(self, axes: tuple | None) -> bool:
        """The plank lies horizontally on the road side of its hinge."""
        dx, dz = self.towards
        return axes is not None and -(axes[0] * dx + axes[2] * dz) >= 0.997


@dataclass(frozen=True, slots=True)
class Pusher:
    part: str
    axis: tuple[float, float]

    def travel(self, start: Point3, at: Point3) -> float:
        dx, dz = self.axis
        return (at[0] - start[0]) * dx + (at[2] - start[2]) * dz

    def cleared(self, start: Point3, at: Point3) -> bool:
        # The plate overlaps the lane by half its five-unit width at rest.
        return abs(self.travel(start, at)) >= 2.5


def crate_barriers(
    bodies: Iterable[tuple[str, Point3]],
) -> Iterator[tuple[Point3, tuple[float, float]]]:
    """Loose stones lined up with stacked crates, with the axis toward the crates."""
    boxes, stones = [], []
    for name, at in bodies:
        if name.startswith('P_Box_'):
            boxes.append(at)
        elif name.startswith('P_Ball_Stone'):
            stones.append(at)
    if not boxes or not stones:
        return

    stacked = [
        (x, y, z) for x, y, z in boxes
        if any(3.5 < high - y < 6.5 and math.hypot(xx - x, zz - z) < 2.0
               for xx, high, zz in boxes)
    ]
    for stone in stones:
        x, y, z = stone
        for xx, yy, zz in stacked:
            dx, dz = xx - x, zz - z
            if 3.5 < math.hypot(dx, dz) < 9.0 and abs(yy - y) < 2.0:
                axis = ((math.copysign(1.0, dx), 0.0) if abs(dx) > abs(dz)
                        else (0.0, math.copysign(1.0, dz)))
                yield stone, axis


def pushers(level: Path, nmo: Nmo) -> dict[str, Pusher]:
    result = {}
    for p in placed(level, nmo):
        if p.kind == PUSHER:
            name = f'{p.name}:{PUSHER}_Pusher'
            dx, dz = p.matrix[0], p.matrix[2]
            length = math.hypot(dx, dz)
            if length:
                result[name] = Pusher(name, (dx / length, dz / length))
    return result


def stack_axes(level: Path, nmo: Nmo) -> dict[str, tuple[float, float]]:
    """The horizontal axis along which the crate can be knocked out."""
    axes = {}
    for p in placed(level, nmo):
        if p.kind == STONE_STACK:
            dx, dz = p.matrix[8], p.matrix[10]
            length = math.hypot(dx, dz)
            if length:
                axes[p.name] = (dx / length, dz / length)
    return axes


def bridge_switches(level: Path, nmo: Nmo) -> dict[str, BridgeSwitch]:
    switches = {}
    for p in placed(level, nmo):
        if p.kind == SWITCH_BRIDGE:
            name = f'{p.name}:{SWITCH_BRIDGE}_Bridge'
            dx, dz = -p.matrix[0], -p.matrix[2]
            length = math.hypot(dx, dz)
            if length:
                switches[name] = BridgeSwitch(name, p.at, (dx / length, dz / length))
    return switches


def fan_fields(level: Path, game: Path, nmo: Nmo) -> list[FanField]:
    """World bounds of the mesh that detects contact with the fan's air."""
    found = fans(level, nmo)
    if not found:
        return []
    field = next((p for p in template(game, nmo, FAN)
                  if p.name == 'P_Modul_18_Kollisionsquader'), None)
    if field is None:
        return []
    points = {p for face in field.triangles for p in face.points}
    if not points:
        return []
    fields = []
    for fan in found:
        axes = tuple(zip(*(place(fan.matrix, p) for p in points)))
        fields.append(FanField(
            tuple(min(axis) for axis in axes),
            tuple(max(axis) for axis in axes),
        ))
    return fields
