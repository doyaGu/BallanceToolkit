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

import re
from dataclasses import dataclass
from pathlib import Path

from ..core.nmo import Nmo, place, turn
from ..core.obj import Triangle
from ..view.scene import SceneObject, level_objects, load_level

PLACEHOLDER = re.compile(r'^(P_Modul_\d+|P_Box|P_Ball_(?:Paper|Wood|Stone))_\d+$')
# mechanisms, and the boxes and loose balls to push
FAN = 'P_Modul_18'
NO_GROUND = {FAN, 'P_Modul_26'}  # the fan's air and the sack on its rope
PUSHABLE = {'P_Box', 'P_Ball_Paper', 'P_Ball_Wood', 'P_Ball_Stone'}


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
        _templates[(game, kind)] = load_level(path, nmo, hidden=True) if path.is_file() else []
    return _templates[(game, kind)]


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
        for obj in template(game, nmo, p.kind):
            dx, dy, dz = moved.get((p.name, obj.name), (0.0, 0.0, 0.0))

            def at(q, m=m, dx=dx, dy=dy, dz=dz):
                x, y, z = place(m, q)
                return (x + dx, y + dy, z + dz)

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
