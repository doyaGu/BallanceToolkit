"""Calibrated room-board constants, direction helpers, and 3D mesh primitives."""

from __future__ import annotations

import math
from typing import Literal

from ..core.geometry import right_of as _right_of_heading, turn_of as _turn_of_heading
from ..core.obj import Mesh
from ..core.types import BallKind, DIR_VEC, DirName, OPP_DIR, dir_name_of
from ..game.catalog import STONE_BLOCK_GROUPS
from .catalog import ROOM_CATALOG

_G = ROOM_CATALOG.geometry

# --- Calibrated Physical Constants (loaded from `ballance/specs/room_catalog.json`) ---
TILE = _G.tile
WALL_T = _G.wall_thickness
WALL_H = _G.wall_height
FLOOR_D = _G.floor_depth
LINTEL_BOTTOM = _G.lintel_bottom
LINTEL_TOP = _G.lintel_top

BOX_SIZE = _G.box_size
PIT_WIDTH = _G.pit_width
PIT_DEPTH = _G.pit_depth
PIT_WELL_LEN = _G.pit_well_len
PIT_SLOT_LEN = _G.pit_slot_len
DECK_H = _G.deck_height

LinkKind = Literal[
    'open',
    'lintel',
    'plates',
    'paper_slabs',
    'paper_lift',
    'drawbridge',
    'switch_bridge',
    'box_pit',
    'drop',
]

WALL_GROUPS = list(STONE_BLOCK_GROUPS)
SolidBox = tuple[float, float, float, float, float, float, str]

__all__ = [
    'BOX_SIZE',
    'BallKind',
    'DECK_H',
    'DIR_VEC',
    'DirName',
    'FLOOR_D',
    'LINTEL_BOTTOM',
    'LINTEL_TOP',
    'LinkKind',
    'OPP_DIR',
    'PIT_DEPTH',
    'PIT_SLOT_LEN',
    'PIT_WELL_LEN',
    'PIT_WIDTH',
    'SolidBox',
    'TILE',
    'WALL_GROUPS',
    'WALL_H',
    'WALL_T',
    'add_bridge_corridor',
    'add_convex_quad_prism',
    'add_oriented_box',
    'add_sloped_box',
    'add_sloped_corridor',
    'add_textured_box',
    'check_mesh_overlaps',
    'dir_name_of',
    'right_of',
    'turn_deg',
]


def turn_deg(dx: float, dz: float) -> float:
    """Virtools Y-rotation degrees where local +X aligns with (dx, dz)."""
    return _turn_of_heading((dx, dz))


def right_of(dx: float, dz: float) -> tuple[float, float]:
    """Right-hand perpendicular vector in Ballance's left-handed Y-up world."""
    return _right_of_heading((dx, dz))


def add_textured_box(
    mesh: Mesh,
    x0: float,
    x1: float,
    y0: float,
    y1: float,
    z0: float,
    z1: float,
    top_mat: str = 'Floor_Top_Boderless',
    side_mat: str = 'Floor_Side',
    bottom_mat: str | None = None,
    uv_scale: float = 0.2,
    solids: list[SolidBox] | None = None,
    label: str = '',
) -> None:
    """Append an axis-aligned box with outward normals and native Ballance UVs."""
    if x1 - x0 <= 1e-6 or y1 - y0 <= 1e-6 or z1 - z0 <= 1e-6:
        return
    if solids is not None:
        solids.append((x0, x1, y0, y1, z0, z1, label))
    bmat = bottom_mat or side_mat
    mesh.quad(
        top_mat,
        (0.0, 1.0, 0.0),
        ((x0, y1, z0), (x0 * uv_scale, z0 * uv_scale)),
        ((x0, y1, z1), (x0 * uv_scale, z1 * uv_scale)),
        ((x1, y1, z1), (x1 * uv_scale, z1 * uv_scale)),
        ((x1, y1, z0), (x1 * uv_scale, z0 * uv_scale)),
    )
    mesh.quad(
        bmat,
        (0.0, -1.0, 0.0),
        ((x0, y0, z0), (x0 * uv_scale, z0 * uv_scale)),
        ((x1, y0, z0), (x1 * uv_scale, z0 * uv_scale)),
        ((x1, y0, z1), (x1 * uv_scale, z1 * uv_scale)),
        ((x0, y0, z1), (x0 * uv_scale, z1 * uv_scale)),
    )

    def side_uv(along: float, yy: float) -> tuple[float, float]:
        if side_mat == 'Floor_Side':
            return ((y1 - yy) * uv_scale, along * uv_scale)
        return (along * uv_scale, yy * uv_scale)

    mesh.quad(
        side_mat,
        (0.0, 0.0, -1.0),
        ((x0, y0, z0), side_uv(x0, y0)),
        ((x0, y1, z0), side_uv(x0, y1)),
        ((x1, y1, z0), side_uv(x1, y1)),
        ((x1, y0, z0), side_uv(x1, y0)),
    )
    mesh.quad(
        side_mat,
        (0.0, 0.0, 1.0),
        ((x1, y0, z1), side_uv(x1, y0)),
        ((x1, y1, z1), side_uv(x1, y1)),
        ((x0, y1, z1), side_uv(x0, y1)),
        ((x0, y0, z1), side_uv(x0, y0)),
    )
    mesh.quad(
        side_mat,
        (-1.0, 0.0, 0.0),
        ((x0, y0, z1), side_uv(z1, y0)),
        ((x0, y1, z1), side_uv(z1, y1)),
        ((x0, y1, z0), side_uv(z0, y1)),
        ((x0, y0, z0), side_uv(z0, y0)),
    )
    mesh.quad(
        side_mat,
        (1.0, 0.0, 0.0),
        ((x1, y0, z0), side_uv(z0, y0)),
        ((x1, y1, z0), side_uv(z0, y1)),
        ((x1, y1, z1), side_uv(z1, y1)),
        ((x1, y0, z1), side_uv(z1, y0)),
    )


def add_convex_quad_prism(
    mesh: Mesh,
    pts_xz: list[tuple[float, float]],
    y0: float,
    y1: float,
    top_mat: str = 'Floor_Top_Flat',
    side_mat: str = 'Floor_Side',
    uv_scale: float = 0.2,
    solids: list[SolidBox] | None = None,
    label: str = '',
) -> None:
    """Append a vertical convex 4-gon prism in XZ with outward normals."""
    assert len(pts_xz) == 4
    if solids is not None:
        xs = [p[0] for p in pts_xz]
        zs = [p[1] for p in pts_xz]
        solids.append((min(xs), max(xs), y0, y1, min(zs), max(zs), label))
    area2 = sum(
        pts_xz[i][0] * pts_xz[(i + 1) % 4][1] - pts_xz[(i + 1) % 4][0] * pts_xz[i][1]
        for i in range(4)
    )
    pts = list(pts_xz) if area2 > 0 else list(reversed(pts_xz))
    mesh.quad(
        top_mat,
        (0.0, 1.0, 0.0),
        *(((x, y1, z), (x * uv_scale, z * uv_scale)) for x, z in pts),
    )
    mesh.quad(
        side_mat,
        (0.0, -1.0, 0.0),
        *(((x, y0, z), (x * uv_scale, z * uv_scale)) for x, z in reversed(pts)),
    )

    def side_uv(along: float, yy: float) -> tuple[float, float]:
        if side_mat == 'Floor_Side':
            return ((y1 - yy) * uv_scale, along * uv_scale)
        return (along * uv_scale, yy * uv_scale)

    for i in range(4):
        ax, az = pts[i]
        bx, bz = pts[(i + 1) % 4]
        ex, ez = bx - ax, bz - az
        elen = math.hypot(ex, ez)
        if elen < 1e-6:
            continue
        nx, nz = ez / elen, -ex / elen
        mesh.quad(
            side_mat,
            (nx, 0.0, nz),
            ((ax, y0, az), side_uv(0.0, y0)),
            ((ax, y1, az), side_uv(0.0, y1)),
            ((bx, y1, bz), side_uv(elen, y1)),
            ((bx, y0, bz), side_uv(elen, y0)),
        )


def check_mesh_overlaps(solids: list[SolidBox], eps: float = 1e-3) -> list[str]:
    """Detect any 3D interior AABB overlaps (cause of coplanar Z-fighting flicker)."""
    issues: list[str] = []
    n = len(solids)
    for i in range(n):
        ax0, ax1, ay0, ay1, az0, az1, al = solids[i]
        for j in range(i + 1, n):
            bx0, bx1, by0, by1, bz0, bz1, bl = solids[j]
            ox = min(ax1, bx1) - max(ax0, bx0)
            if ox <= eps:
                continue
            oy = min(ay1, by1) - max(ay0, by0)
            if oy <= eps:
                continue
            oz = min(az1, bz1) - max(az0, bz0)
            if oz <= eps:
                continue
            issues.append(f'OVERLAP ({ox:.3f}x{oy:.3f}x{oz:.3f}): {al} <-> {bl}')
    return issues


def add_oriented_box(
    mesh: Mesh,
    ox: float,
    oz: float,
    dx: float,
    dz: float,
    a0: float,
    a1: float,
    y0: float,
    y1: float,
    c0: float,
    c1: float,
    top_mat: str,
    side_mat: str,
    *,
    solids: list[SolidBox] | None = None,
    label: str = '',
) -> None:
    rx, rz = right_of(dx, dz)
    corners_x = [ox + dx * a + rx * c for a in (a0, a1) for c in (c0, c1)]
    corners_z = [oz + dz * a + rz * c for a in (a0, a1) for c in (c0, c1)]
    add_textured_box(
        mesh,
        min(corners_x),
        max(corners_x),
        y0,
        y1,
        min(corners_z),
        max(corners_z),
        top_mat,
        side_mat,
        solids=solids,
        label=label,
    )


def add_bridge_corridor(
    floor_mesh: Mesh,
    wall_mesh: Mesh,
    sx: float,
    sz: float,
    dx: float,
    dz: float,
    length: float,
    y: float,
    *,
    width: float = 5.6,
    walls: bool = True,
    top_mat: str = 'Floor_Top_Boderless',
    solids: list[SolidBox] | None = None,
    label: str = '',
) -> None:
    hw = width / 2.0
    add_oriented_box(
        floor_mesh,
        sx,
        sz,
        dx,
        dz,
        0.0,
        length,
        y - FLOOR_D,
        y,
        -hw,
        hw,
        top_mat,
        'Floor_Side',
        solids=solids,
        label=f'{label}:floor',
    )
    if walls:
        add_oriented_box(
            wall_mesh,
            sx,
            sz,
            dx,
            dz,
            0.0,
            length,
            y,
            y + WALL_H,
            -hw - WALL_T,
            -hw,
            'Floor_Top_Flat',
            'Floor_Side',
            solids=solids,
            label=f'{label}:wL',
        )
        add_oriented_box(
            wall_mesh,
            sx,
            sz,
            dx,
            dz,
            0.0,
            length,
            y,
            y + WALL_H,
            hw,
            hw + WALL_T,
            'Floor_Top_Flat',
            'Floor_Side',
            solids=solids,
            label=f'{label}:wR',
        )


def add_sloped_box(
    mesh: Mesh,
    ox: float,
    oz: float,
    dx: float,
    dz: float,
    a0: float,
    a1: float,
    y_bot0: float,
    y_top0: float,
    y_bot1: float,
    y_top1: float,
    c0: float,
    c1: float,
    top_mat: str,
    side_mat: str,
    *,
    uv_scale: float = 0.2,
    solids: list[SolidBox] | None = None,
    label: str = '',
) -> None:
    length = a1 - a0
    if length <= 1e-6 or c1 - c0 <= 1e-6:
        return
    rx, rz = right_of(dx, dz)

    def pt(a: float, yy: float, c: float) -> tuple[float, float, float]:
        return (ox + dx * a + rx * c, yy, oz + dz * a + rz * c)

    b00, b10, b11, b01 = (
        pt(a0, y_bot0, c0),
        pt(a1, y_bot1, c0),
        pt(a1, y_bot1, c1),
        pt(a0, y_bot0, c1),
    )
    t00, t10, t11, t01 = (
        pt(a0, y_top0, c0),
        pt(a1, y_top1, c0),
        pt(a1, y_top1, c1),
        pt(a0, y_top0, c1),
    )

    if solids is not None:
        pts = (b00, b10, b11, b01, t00, t10, t11, t01)
        solids.append(
            (
                min(p[0] for p in pts),
                max(p[0] for p in pts),
                min(p[1] for p in pts),
                max(p[1] for p in pts),
                min(p[2] for p in pts),
                max(p[2] for p in pts),
                label,
            )
        )

    dy_t = y_top1 - y_top0
    st = math.hypot(length, dy_t)
    nt = (-dy_t * dx / st, length / st, -dy_t * dz / st)
    dy_b = y_bot1 - y_bot0
    sb = math.hypot(length, dy_b)
    nb = (dy_b * dx / sb, -length / sb, dy_b * dz / sb)

    def top_uv(p: tuple[float, float, float]) -> tuple[float, float]:
        return (p[0] * uv_scale, p[2] * uv_scale)

    def side_uv(along: float, yy: float, y_ref: float) -> tuple[float, float]:
        if side_mat == 'Floor_Side':
            return ((y_ref - yy) * uv_scale, along * uv_scale)
        return (along * uv_scale, yy * uv_scale)

    y_ref = max(y_top0, y_top1)
    mesh.quad(
        top_mat,
        nt,
        (t00, top_uv(t00)),
        (t10, top_uv(t10)),
        (t11, top_uv(t11)),
        (t01, top_uv(t01)),
    )
    mesh.quad(
        side_mat,
        nb,
        (b00, top_uv(b00)),
        (b01, top_uv(b01)),
        (b11, top_uv(b11)),
        (b10, top_uv(b10)),
    )
    mesh.quad(
        side_mat,
        (-dx, 0.0, -dz),
        (b00, side_uv(c0, y_bot0, y_ref)),
        (t00, side_uv(c0, y_top0, y_ref)),
        (t01, side_uv(c1, y_top0, y_ref)),
        (b01, side_uv(c1, y_bot0, y_ref)),
    )
    mesh.quad(
        side_mat,
        (dx, 0.0, dz),
        (b11, side_uv(c1, y_bot1, y_ref)),
        (t11, side_uv(c1, y_top1, y_ref)),
        (t10, side_uv(c0, y_top1, y_ref)),
        (b10, side_uv(c0, y_bot1, y_ref)),
    )
    mesh.quad(
        side_mat,
        (-rx, 0.0, -rz),
        (b10, side_uv(a1, y_bot1, y_ref)),
        (t10, side_uv(a1, y_top1, y_ref)),
        (t00, side_uv(a0, y_top0, y_ref)),
        (b00, side_uv(a0, y_bot0, y_ref)),
    )
    mesh.quad(
        side_mat,
        (rx, 0.0, rz),
        (b01, side_uv(a0, y_bot0, y_ref)),
        (t01, side_uv(a0, y_top0, y_ref)),
        (t11, side_uv(a1, y_top1, y_ref)),
        (b11, side_uv(a1, y_bot1, y_ref)),
    )


def add_sloped_corridor(
    floor_mesh: Mesh,
    wall_mesh: Mesh,
    sx: float,
    sz: float,
    dx: float,
    dz: float,
    length: float,
    y0: float,
    y1: float,
    *,
    width: float = 5.0,
    walls: bool = True,
    wall_h: float = WALL_H,
    top_mat: str = 'Floor_Top_Flat',
    solids: list[SolidBox] | None = None,
    label: str = '',
) -> None:
    hw = width / 2.0
    add_sloped_box(
        floor_mesh,
        sx,
        sz,
        dx,
        dz,
        0.0,
        length,
        y0 - FLOOR_D,
        y0,
        y1 - FLOOR_D,
        y1,
        -hw,
        hw,
        top_mat,
        'Floor_Side',
        solids=solids,
        label=f'{label}:floor',
    )
    if walls:
        add_sloped_box(
            wall_mesh,
            sx,
            sz,
            dx,
            dz,
            0.0,
            length,
            y0,
            y0 + wall_h,
            y1,
            y1 + wall_h,
            -hw - WALL_T,
            -hw,
            'Floor_Top_Flat',
            'Floor_Side',
            solids=solids,
            label=f'{label}:wL',
        )
        add_sloped_box(
            wall_mesh,
            sx,
            sz,
            dx,
            dz,
            0.0,
            length,
            y0,
            y0 + wall_h,
            y1,
            y1 + wall_h,
            hw,
            hw + WALL_T,
            'Floor_Top_Flat',
            'Floor_Side',
            solids=solids,
            label=f'{label}:wR',
        )
