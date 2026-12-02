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

# Authentic Ballance Floor_Top_Border brick rim + bevel width (u in [0.0, 0.25] at 0.2/u).
FLOOR_BORDER_WIDTH = 1.25

_DIRECTIONAL_TOP_MATERIALS = frozenset(
    {'Floor_Top_Flat', 'Floor_Top_Profile', 'Floor_Top_ProfileFlat'}
)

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
    'FLOOR_BORDER_WIDTH',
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
    'add_bordered_floor_box',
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


def _emit_vertical_side_quad(
    mesh: Mesh,
    side_mat: str,
    normal: tuple[float, float, float],
    ax: float,
    az: float,
    bx: float,
    bz: float,
    y0: float,
    y1: float,
    along0: float,
    along1: float,
    uv_scale: float,
) -> None:
    """Emit a single-quad vertical side wall with authentic Ballance Floor_Side UVs.

    Floor_Side.bmp puts its red-brick cornice strictly at u in [0.0, 0.14] and
    stone body in [0.22, 0.98]. Keep every vertical wall face as ONE quad
    (never split mid-wall, because IVP turns each concave mesh face into an
    independent two-sided ledge whose horizontal seam can snag sliding P_Box
    crates) and clamp u_bot <= 0.99 so the cornice stays strictly at the top
    and never wraps into a second brick band on walls taller than 5u.
    """
    if side_mat != 'Floor_Side':
        mesh.quad(
            side_mat,
            normal,
            ((ax, y0, az), (along0 * uv_scale, y0 * uv_scale)),
            ((ax, y1, az), (along0 * uv_scale, y1 * uv_scale)),
            ((bx, y1, bz), (along1 * uv_scale, y1 * uv_scale)),
            ((bx, y0, bz), (along1 * uv_scale, y0 * uv_scale)),
        )
        return

    height = y1 - y0
    v0, v1 = along0 * uv_scale, along1 * uv_scale
    u_top = 0.0
    u_bot = min(0.99, height * uv_scale)
    mesh.quad(
        side_mat,
        normal,
        ((ax, y0, az), (u_bot, v0)),
        ((ax, y1, az), (u_top, v0)),
        ((bx, y1, bz), (u_top, v1)),
        ((bx, y0, bz), (u_bot, v1)),
    )


def _emit_box_bottom_and_sides(
    mesh: Mesh,
    x0: float,
    x1: float,
    y0: float,
    y1: float,
    z0: float,
    z1: float,
    side_mat: str,
    bottom_mat: str | None,
    uv_scale: float,
) -> None:
    bmat = bottom_mat or side_mat
    mesh.quad(
        bmat,
        (0.0, -1.0, 0.0),
        ((x0, y0, z0), (x0 * uv_scale, z0 * uv_scale)),
        ((x1, y0, z0), (x1 * uv_scale, z0 * uv_scale)),
        ((x1, y0, z1), (x1 * uv_scale, z1 * uv_scale)),
        ((x0, y0, z1), (x0 * uv_scale, z1 * uv_scale)),
    )
    _emit_vertical_side_quad(mesh, side_mat, (0.0, 0.0, -1.0), x0, z0, x1, z0, y0, y1, x0, x1, uv_scale)
    _emit_vertical_side_quad(mesh, side_mat, (0.0, 0.0, 1.0), x1, z1, x0, z1, y0, y1, x1, x0, uv_scale)
    _emit_vertical_side_quad(mesh, side_mat, (-1.0, 0.0, 0.0), x0, z1, x0, z0, y0, y1, z1, z0, uv_scale)
    _emit_vertical_side_quad(mesh, side_mat, (1.0, 0.0, 0.0), x1, z0, x1, z1, y0, y1, z0, z1, uv_scale)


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
    top_uv_axis: Literal['world', 'x', 'z'] = 'world',
) -> None:
    """Append an axis-aligned box with outward normals and authentic Ballance UVs.

    When `top_uv_axis` is `'x'` (road running along X, width along Z), `u` maps
    0 -> 1 across `[z0, z1]` and `v` runs along X so bordered materials like
    `Floor_Top_Flat` frame the left & right road edges cleanly. Symmetrically
    for `'z'` (`u` across `[x0, x1]`, `v` along Z).
    """
    if x1 - x0 <= 1e-6 or y1 - y0 <= 1e-6 or z1 - z0 <= 1e-6:
        return
    if solids is not None:
        solids.append((x0, x1, y0, y1, z0, z1, label))

    def top_uv(x: float, z: float) -> tuple[float, float]:
        if top_uv_axis == 'x':
            return ((z - z0) / (z1 - z0), x * uv_scale)
        if top_uv_axis == 'z':
            return ((x - x0) / (x1 - x0), z * uv_scale)
        return (x * uv_scale, z * uv_scale)

    mesh.quad(
        top_mat,
        (0.0, 1.0, 0.0),
        ((x0, y1, z0), top_uv(x0, z0)),
        ((x0, y1, z1), top_uv(x0, z1)),
        ((x1, y1, z1), top_uv(x1, z1)),
        ((x1, y1, z0), top_uv(x1, z0)),
    )
    _emit_box_bottom_and_sides(mesh, x0, x1, y0, y1, z0, z1, side_mat, bottom_mat, uv_scale)


def add_bordered_floor_box(
    mesh: Mesh,
    x0: float,
    x1: float,
    y0: float,
    y1: float,
    z0: float,
    z1: float,
    bordered_sides: set[DirName],
    *,
    wall_insets: dict[DirName, float] | None = None,
    border_width: float = FLOOR_BORDER_WIDTH,
    interior_mat: str = 'Floor_Top_Boderless',
    border_mat: str = 'Floor_Top_Border',
    flat_mat: str = 'Floor_Top_Flat',
    travel_axis: Literal['world', 'x', 'z'] = 'x',
    side_mat: str = 'Floor_Side',
    bottom_mat: str | None = None,
    uv_scale: float = 0.2,
    solids: list[SolidBox] | None = None,
    label: str = '',
) -> None:
    """Append a zero-subdivision flat stone floor slab (EXACTLY 2 top triangles)
    whose visible edges carry authentic Ballance brick framing:

    - 0 bordered sides: `Floor_Top_Boderless` seamless stone.
    - 1 bordered side: `Floor_Top_Border` (`u=0` at visible wall/cliff -> `u<=0.98`).
    - 2 opposite / 3 / 4 bordered sides: `Floor_Top_Flat` (`u: 0 -> 1` across visible width).
    - 2 adjacent bordered sides (square-ish room corner): 45-degree mitered
      `Floor_Top_Border` using the quad's OWN two triangles split along the
      outer-to-inner corner diagonal (matching `ballance.kit.floors`), adding
      ZERO extra collision edges for IVP `AddConcaveSurface`.
    """
    _ = border_width  # kept in signature for caller compatibility
    if x1 - x0 <= 1e-6 or y1 - y0 <= 1e-6 or z1 - z0 <= 1e-6:
        return
    if not bordered_sides:
        add_textured_box(
            mesh,
            x0,
            x1,
            y0,
            y1,
            z0,
            z1,
            interior_mat,
            side_mat,
            bottom_mat=bottom_mat,
            uv_scale=uv_scale,
            solids=solids,
            label=label,
        )
        return

    if solids is not None:
        solids.append((x0, x1, y0, y1, z0, z1, label))

    insets = wall_insets or {}
    in_nx = max(0.0, float(insets.get('-x', 0.0)))
    in_px = max(0.0, float(insets.get('+x', 0.0)))
    in_nz = max(0.0, float(insets.get('-z', 0.0)))
    in_pz = max(0.0, float(insets.get('+z', 0.0)))

    vx0 = min(x1, x0 + in_nx)
    vx1 = max(vx0, x1 - in_px)
    vz0 = min(z1, z0 + in_nz)
    vz1 = max(vz0, z1 - in_pz)

    b_nx = '-x' in bordered_sides
    b_px = '+x' in bordered_sides
    b_nz = '-z' in bordered_sides
    b_pz = '+z' in bordered_sides
    repeat = 1.0 / uv_scale

    def _u_from_edge(coord: float, edge: float, far: float) -> float:
        dist = far - edge
        if abs(dist) <= 1e-6:
            return 0.0
        span = max(repeat, abs(dist) / 0.98)
        return ((coord - edge) / span) if dist > 0.0 else ((edge - coord) / span)

    def _emit_flat_across_x() -> None:
        if vx1 - vx0 <= 1e-5:
            _emit_plain()
            return
        mesh.quad(
            flat_mat,
            (0.0, 1.0, 0.0),
            ((x0, y1, z0), ((x0 - vx0) / (vx1 - vx0), z0 * uv_scale)),
            ((x0, y1, z1), ((x0 - vx0) / (vx1 - vx0), z1 * uv_scale)),
            ((x1, y1, z1), ((x1 - vx0) / (vx1 - vx0), z1 * uv_scale)),
            ((x1, y1, z0), ((x1 - vx0) / (vx1 - vx0), z0 * uv_scale)),
        )

    def _emit_flat_across_z() -> None:
        if vz1 - vz0 <= 1e-5:
            _emit_plain()
            return
        mesh.quad(
            flat_mat,
            (0.0, 1.0, 0.0),
            ((x0, y1, z0), ((z0 - vz0) / (vz1 - vz0), x0 * uv_scale)),
            ((x0, y1, z1), ((z1 - vz0) / (vz1 - vz0), x0 * uv_scale)),
            ((x1, y1, z1), ((z1 - vz0) / (vz1 - vz0), x1 * uv_scale)),
            ((x1, y1, z0), ((z0 - vz0) / (vz1 - vz0), x1 * uv_scale)),
        )

    def _emit_plain() -> None:
        mesh.quad(
            interior_mat,
            (0.0, 1.0, 0.0),
            ((x0, y1, z0), (x0 * uv_scale, z0 * uv_scale)),
            ((x0, y1, z1), (x0 * uv_scale, z1 * uv_scale)),
            ((x1, y1, z1), (x1 * uv_scale, z1 * uv_scale)),
            ((x1, y1, z0), (x1 * uv_scale, z0 * uv_scale)),
        )

    def _emit_single_border(side: DirName) -> None:
        if side == '-x':
            def uv(x: float, z: float) -> tuple[float, float]:
                return (_u_from_edge(x, vx0, x1), z * uv_scale)
        elif side == '+x':
            def uv(x: float, z: float) -> tuple[float, float]:
                return (_u_from_edge(x, vx1, x0), z * uv_scale)
        elif side == '-z':
            def uv(x: float, z: float) -> tuple[float, float]:
                return (_u_from_edge(z, vz0, z1), x * uv_scale)
        else:
            def uv(x: float, z: float) -> tuple[float, float]:
                return (_u_from_edge(z, vz1, z0), x * uv_scale)
        mesh.quad(
            border_mat,
            (0.0, 1.0, 0.0),
            ((x0, y1, z0), uv(x0, z0)),
            ((x0, y1, z1), uv(x0, z1)),
            ((x1, y1, z1), uv(x1, z1)),
            ((x1, y1, z0), uv(x1, z0)),
        )

    n_bordered = len(bordered_sides)
    if n_bordered == 1:
        _emit_single_border(next(iter(bordered_sides)))
    elif n_bordered == 2 and ((b_nx and b_px) or (b_nz and b_pz)):
        if b_nx and b_px:
            _emit_flat_across_x()
        else:
            _emit_flat_across_z()
    elif n_bordered == 2:
        # Adjacent corner: keep the exact `(x0,z0)-(x1,z1)` quad diagonal everywhere so
        # IVP collision triangles remain 100% bit-identical to `add_textured_box`.
        # SW (`-x,-z`) and NE (`+x,+z`) naturally align with `(x0,z0)-(x1,z1)` for a
        # zero-subdivision 45-degree miter; SE/NW keep a single `Floor_Top_Border` quad
        # preferring a walled edge (or Z edge if tied) to preserve the same diagonal.
        w, d = x1 - x0, z1 - z0
        is_sw_or_ne = (b_nx and b_nz) or (b_px and b_pz)
        if not is_sw_or_ne or max(w, d) > 2.0 * min(w, d):
            x_side: DirName = '-x' if b_nx else '+x'
            z_side: DirName = '-z' if b_nz else '+z'
            if max(w, d) > 2.0 * min(w, d):
                chosen = x_side if d > w else z_side
            else:
                x_in = in_nx if b_nx else in_px
                z_in = in_nz if b_nz else in_pz
                chosen = z_side if z_in >= x_in else x_side
            _emit_single_border(chosen)
        else:
            # Emit Face 0 `(p00, p01, p11)` and Face 1 `(p00, p11, p10)` in the EXACT
            # same face order and vertex order as `mesh.quad((x0,z0), (x0,z1), (x1,z1), (x1,z0))`
            # so every `IVP_Compact_Ledge` built by `AddConcaveSurface` is bit-identical!
            p00 = (x0, y1, z0)
            p01 = (x0, y1, z1)
            p11 = (x1, y1, z1)
            p10 = (x1, y1, z0)
            if b_nx and b_nz:
                # SW corner: Face 0 is the -x half, Face 1 is the -z half.
                mesh.triangle(
                    border_mat,
                    (0.0, 1.0, 0.0),
                    (p00, (_u_from_edge(x0, vx0, x1), z0 * uv_scale)),
                    (p01, (_u_from_edge(x0, vx0, x1), z1 * uv_scale)),
                    (p11, (_u_from_edge(x1, vx0, x1), z1 * uv_scale)),
                )
                mesh.triangle(
                    border_mat,
                    (0.0, 1.0, 0.0),
                    (p00, (_u_from_edge(z0, vz0, z1), x0 * uv_scale)),
                    (p11, (_u_from_edge(z1, vz0, z1), x1 * uv_scale)),
                    (p10, (_u_from_edge(z0, vz0, z1), x1 * uv_scale)),
                )
            else:
                # NE corner (`+x, +z`): Face 0 is the +z half, Face 1 is the +x half.
                mesh.triangle(
                    border_mat,
                    (0.0, 1.0, 0.0),
                    (p00, (_u_from_edge(z0, vz1, z0), x0 * uv_scale)),
                    (p01, (_u_from_edge(z1, vz1, z0), x0 * uv_scale)),
                    (p11, (_u_from_edge(z1, vz1, z0), x1 * uv_scale)),
                )
                mesh.triangle(
                    border_mat,
                    (0.0, 1.0, 0.0),
                    (p00, (_u_from_edge(x0, vx1, x0), z0 * uv_scale)),
                    (p11, (_u_from_edge(x1, vx1, x0), z1 * uv_scale)),
                    (p10, (_u_from_edge(x1, vx1, x0), z0 * uv_scale)),
                )
    elif n_bordered == 3:
        if b_nx and b_px:
            _emit_flat_across_x()
        else:
            _emit_flat_across_z()
    else:
        # 4 bordered sides (cliff/bridge landing pad): frame sides along travel axis.
        if travel_axis == 'z':
            _emit_flat_across_x()
        else:
            _emit_flat_across_z()

    _emit_box_bottom_and_sides(mesh, x0, x1, y0, y1, z0, z1, side_mat, bottom_mat, uv_scale)


def add_convex_quad_prism(
    mesh: Mesh,
    pts_xz: list[tuple[float, float]],
    y0: float,
    y1: float,
    top_mat: str = 'Floor_Top_Boderless',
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
    for i in range(4):
        ax, az = pts[i]
        bx, bz = pts[(i + 1) % 4]
        ex, ez = bx - ax, bz - az
        elen = math.hypot(ex, ez)
        if elen < 1e-6:
            continue
        nx, nz = ez / elen, -ex / elen
        _emit_vertical_side_quad(
            mesh, side_mat, (nx, 0.0, nz), ax, az, bx, bz, y0, y1, 0.0, elen, uv_scale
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
    uv_axis: Literal['world', 'x', 'z'] = (
        ('x' if abs(dx) >= abs(dz) else 'z') if top_mat in _DIRECTIONAL_TOP_MATERIALS else 'world'
    )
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
        top_uv_axis=uv_axis,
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
    top_mat: str = 'Floor_Top_Flat',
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
            'Floor_Top_Boderless',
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
            'Floor_Top_Boderless',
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

    def bot_uv(p: tuple[float, float, float]) -> tuple[float, float]:
        return (p[0] * uv_scale, p[2] * uv_scale)

    def top_uv(p: tuple[float, float, float], a_val: float, c_val: float) -> tuple[float, float]:
        if top_mat in _DIRECTIONAL_TOP_MATERIALS:
            u = (c_val - c0) / (c1 - c0)
            v = ((a_val - a0) / length) * st * uv_scale
            return (u, v)
        return (p[0] * uv_scale, p[2] * uv_scale)

    def side_uv(along: float, yy: float, y_top_local: float) -> tuple[float, float]:
        if side_mat == 'Floor_Side':
            u = min(0.98, max(0.0, (y_top_local - yy) * uv_scale))
            return (u, along * uv_scale)
        return (along * uv_scale, yy * uv_scale)

    mesh.quad(
        top_mat,
        nt,
        (t00, top_uv(t00, a0, c0)),
        (t10, top_uv(t10, a1, c0)),
        (t11, top_uv(t11, a1, c1)),
        (t01, top_uv(t01, a0, c1)),
    )
    mesh.quad(
        side_mat,
        nb,
        (b00, bot_uv(b00)),
        (b01, bot_uv(b01)),
        (b11, bot_uv(b11)),
        (b10, bot_uv(b10)),
    )
    mesh.quad(
        side_mat,
        (-dx, 0.0, -dz),
        (b00, side_uv(c0, y_bot0, y_top0)),
        (t00, side_uv(c0, y_top0, y_top0)),
        (t01, side_uv(c1, y_top0, y_top0)),
        (b01, side_uv(c1, y_bot0, y_top0)),
    )
    mesh.quad(
        side_mat,
        (dx, 0.0, dz),
        (b11, side_uv(c1, y_bot1, y_top1)),
        (t11, side_uv(c1, y_top1, y_top1)),
        (t10, side_uv(c0, y_top1, y_top1)),
        (b10, side_uv(c0, y_bot1, y_top1)),
    )
    mesh.quad(
        side_mat,
        (-rx, 0.0, -rz),
        (b10, side_uv(a1, y_bot1, y_top1)),
        (t10, side_uv(a1, y_top1, y_top1)),
        (t00, side_uv(a0, y_top0, y_top0)),
        (b00, side_uv(a0, y_bot0, y_top0)),
    )
    mesh.quad(
        side_mat,
        (rx, 0.0, rz),
        (b01, side_uv(a0, y_bot0, y_top0)),
        (t01, side_uv(a0, y_top0, y_top0)),
        (t11, side_uv(a1, y_top1, y_top1)),
        (b11, side_uv(a1, y_bot1, y_top1)),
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
            'Floor_Top_Boderless',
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
            'Floor_Top_Boderless',
            'Floor_Side',
            solids=solids,
            label=f'{label}:wR',
        )
