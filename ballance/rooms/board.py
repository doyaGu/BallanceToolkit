"""Unified multi-sector 3D room & logic-puzzle board compiler for Ballance.

Single Source of Truth: a `RoomBoard` (or compatible board object declaring
tiles, connectors, vertical chutes, boxes, free balls, switches, checkpoints,
and stoppers) compiles from ONE input into:
  1. `derive_board_semantics()` -> canonical transition graph, collinear push
     rules, pit entries, stopper blockers, and stable entity IDs consumed by
     solvers and verifiers.
  2. `compile_board()` -> standalone Virtools 2.1 (v8) `.nmo` packed through
     `ballance.core.project.pack_release` plus `gameplay_semantics.json` bound
     to exact native manifest objects (including split stopper chunks).
"""

from __future__ import annotations

import json
import shutil
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Literal

from ..core import project as ballance_project
from ..core.nmo import Nmo
from ..core.obj import (
    MAX_MESH_VERTICES as DEFAULT_MAX_MESH_VERTICES,
    Mesh,
    append_faces,
    extract_faces,
)
from ..game.catalog import (
    LEVEL_GROUPS,
    STONE_FLOOR_GROUPS,
    STOPPER_GROUPS,
)
from ..game.materials import load_presets as load_materials
from ..game.measures import (
    BALLOON_BELOW_ROAD,
    BALLOON_REACH,
    BRIDGES,
    CHECKPOINT_OPENING,
    DRAWBRIDGE_HINGE,
    ELEMENT_LIFT,
    FAN_BELOW,
    FIRST_RESET_ABOVE,
    RESET_ABOVE,
    ROAD_ABOVE_MARKER,
    SKY_BELOW,
    SLAB,
    SLAB_GAP,
    START_OPENING,
    SWITCH_MODULE,
    SWITCH_SPAN,
    TRAFO_LIFTS,
)
from ..game.resources import resource
from ..kit.pieces import pad as add_trafo_pad
from ..route.assets import Assets
from ..route.falls import write_fall_zones
from ..route.manifest import (
    FLAMES_TEXTURE,
    FLOOR_MATERIALS,
    Manifest,
    add_underside,
    mesh_materials,
)
from ..route.modules import MODULE_FLOORS
from .primitives import (
    BOX_SIZE,
    DECK_H,
    DIR_VEC,
    FLOOR_D,
    LINTEL_BOTTOM,
    LINTEL_TOP,
    OPP_DIR,
    PIT_DEPTH,
    PIT_SLOT_LEN,
    PIT_WELL_LEN,
    PIT_WIDTH,
    TILE,
    WALL_GROUPS,
    WALL_H,
    WALL_T,
    BallKind,
    DirName,
    LinkKind,
    SolidBox,
    add_bridge_corridor as _add_bridge_corridor,
    add_convex_quad_prism,
    add_oriented_box as _add_oriented_box,
    add_sloped_corridor as _add_sloped_corridor,
    add_textured_box,
    check_mesh_overlaps,
    dir_name_of,
    right_of,
    turn_deg,
)
from .semantics import (
    check_board_runways,
    derive_board_semantics,
    stopper_entity_id as _stopper_entity_id,
)


@dataclass
class TileNode:
    """One logical & physical square cell in a multi-sector room board."""

    id: str
    cx: float
    cy: float
    cz: float
    size: float = TILE
    deck: int = 0
    trafo: BallKind | None = None
    top_mat: str = 'Floor_Top_Boderless'
    open_sides: set[DirName] = field(default_factory=set)
    lintel_sides: set[DirName] = field(default_factory=set)
    stopper_sides: set[DirName] = field(default_factory=set)
    has_fan_hole: bool = False
    is_chute_pad: bool = False
    can_fall: bool = False
    guide_width: float | None = None
    bevel_entrances: bool = False
    native_pad: Literal['Floor_Start', 'Floor_Checkpoint'] | None = None
    checkpoint_dir: DirName | None = None
    no_walls: bool = False
    sector: int = 1
    note: str = ''


@dataclass
class LinkSpec:
    """Physical + logical connection between two TileNodes."""

    u: str
    v: str
    direction: DirName
    kind: LinkKind
    latch_id: str | None = None
    pit_id: str | None = None
    pit_capacity: int = 2
    slab_count: int = 3
    blocked_by_box_at: str | None = None
    switch_side: Literal['left', 'right'] = 'right'
    switch_room: str | None = None
    switch_player_balls: tuple[BallKind, ...] = ('Wood', 'Stone')
    sector: int = 1
    note: str = ''


@dataclass
class ChuteSpec:
    """Vertical box or free-ball drop chute."""

    pusher_tile: str
    box_tile: str
    landing_tile: str
    direction: DirName
    kind: Literal['box', 'ball'] = 'box'
    sector: int = 1


@dataclass(frozen=True)
class FreeBallSpec:
    id: str
    kind: BallKind
    start_room: str


@dataclass(frozen=True)
class SwitchSpec:
    id: str
    latch_id: str
    room: str
    player_balls: tuple[BallKind, ...] = ('Wood', 'Stone')
    needs_free_ball_kind: BallKind | None = None
    free_ball_room: str | None = None


@dataclass(frozen=True)
class PushRule:
    pusher_room: str
    from_room: str
    to_room: str
    push_balls: tuple[BallKind, ...] = ('Wood', 'Stone')
    requires_latch: str | None = None
    requires_pit: str | None = None
    player_follows: bool = True


class RoomBoard:
    """Authoring model for multi-sector, multi-deck Ballance room levels."""

    def __init__(self, name: str, start_ball: BallKind = 'Wood') -> None:
        self.name = name
        self.start_ball: BallKind = start_ball
        self.current_sector: int = 1
        self.tiles: dict[str, TileNode] = {}
        self.links: list[LinkSpec] = []
        self.chutes: list[ChuteSpec] = []
        self.box_starts: list[str] = []
        self.free_balls: list[Any] = []
        self.extra_points: list[str] = []
        self.extra_lives: list[str] = []
        self.checkpoints: list[tuple[str, DirName, int, int]] = []
        self.start_tile: str | None = None
        self.start_dir: DirName = '+x'
        self.goal_tile: str | None = None
        self.goal_dir: DirName = '+x'
        self.switches: list[Any] = []
        self.free_ball_pushes: list[Any] = []
        self.manual_box_pushes: list[Any] = []
        self._adj_dir: dict[tuple[str, DirName], tuple[str, LinkSpec]] = {}

    def set_sector(self, sector: int) -> None:
        assert sector >= 1
        self.current_sector = sector

    def add_tile(
        self,
        tid: str,
        cx: float,
        cy: float,
        cz: float,
        *,
        size: float = TILE,
        deck: int = 0,
        trafo: BallKind | None = None,
        top_mat: str | None = None,
        can_fall: bool = False,
        guide_width: float | None = None,
        bevel_entrances: bool = False,
        native_pad: Literal['Floor_Start', 'Floor_Checkpoint'] | None = None,
        checkpoint_dir: DirName | None = None,
        no_walls: bool = False,
        sector: int | None = None,
        note: str = '',
    ) -> TileNode:
        if tid in self.tiles:
            raise ValueError(f'Duplicate tile {tid!r}')
        node = TileNode(
            id=tid,
            cx=cx,
            cy=cy,
            cz=cz,
            size=size,
            deck=deck,
            trafo=trafo,
            top_mat=top_mat if top_mat is not None else 'Floor_Top_Boderless',
            can_fall=can_fall,
            guide_width=guide_width,
            bevel_entrances=bevel_entrances,
            native_pad=native_pad,
            checkpoint_dir=checkpoint_dir,
            no_walls=no_walls,
            sector=self.current_sector if sector is None else sector,
            note=note,
        )
        self.tiles[tid] = node
        return node

    def add_checkpoint(
        self,
        tid: str,
        cx: float,
        cy: float,
        cz: float,
        direction: DirName,
        *,
        sector_before: int,
        sector_after: int,
        note: str = '',
    ) -> TileNode:
        node = self.add_tile(
            tid,
            cx,
            cy,
            cz,
            size=9.84,
            deck=0,
            native_pad='Floor_Checkpoint',
            checkpoint_dir=direction,
            sector=sector_after,
            note=note,
        )
        self.checkpoints.append((tid, direction, sector_before, sector_after))
        return node

    def add_grid_room(
        self,
        prefix: str,
        origin_x: float,
        y: float,
        origin_z: float,
        coords: list[tuple[int, int, str]],
        *,
        deck: int = 0,
        size: float = TILE,
        trafos: dict[str, BallKind] | None = None,
        open_interior: bool = True,
    ) -> dict[tuple[int, int], str]:
        trafos = trafos or {}
        by_xy: dict[tuple[int, int], str] = {}
        for gx, gz, suffix in coords:
            tid = f'{prefix}_{suffix}' if prefix else suffix
            self.add_tile(
                tid,
                origin_x + gx * size,
                y,
                origin_z + gz * size,
                size=size,
                deck=deck,
                trafo=trafos.get(tid),
            )
            by_xy[(gx, gz)] = tid
        if open_interior:
            for (gx, gz), u in by_xy.items():
                for dname, (dx, dz) in (('+x', (1, 0)), ('+z', (0, 1))):
                    v = by_xy.get((gx + dx, gz + dz))
                    if v is not None:
                        self.connect(u, v, dname, 'open')
        return by_xy

    def connect(
        self,
        u: str,
        v: str,
        direction: DirName,
        kind: LinkKind,
        *,
        latch_id: str | None = None,
        pit_id: str | None = None,
        pit_capacity: int = 2,
        slab_count: int = 3,
        blocked_by_box_at: str | None = None,
        switch_side: Literal['left', 'right'] = 'right',
        switch_room: str | None = None,
        switch_player_balls: tuple[BallKind, ...] = ('Wood', 'Stone'),
        sector: int | None = None,
        note: str = '',
    ) -> LinkSpec:
        tu, tv = self.tiles[u], self.tiles[v]
        opp = OPP_DIR[direction]
        if kind != 'paper_lift':
            tu.open_sides.add(direction)
        if kind not in ('drop',):
            tv.open_sides.add(opp)
        if kind == 'lintel':
            tu.lintel_sides.add(direction)
            tv.lintel_sides.add(opp)
        if kind == 'paper_lift':
            tu.has_fan_hole = True
        if kind in ('plates', 'paper_slabs', 'drawbridge', 'switch_bridge', 'box_pit'):
            tu.can_fall = True
            tv.can_fall = True
        if kind == 'switch_bridge' and switch_room and switch_room in self.tiles:
            dx, dz = DIR_VEC[direction]
            rx, rz = right_of(dx, dz)
            sign = 1 if switch_side == 'right' else -1
            out_dx, out_dz = sign * int(rx), sign * int(rz)
            self.tiles[switch_room].open_sides.add(OPP_DIR[dir_name_of(out_dx, out_dz)])
        lk_sector = tu.sector if sector is None else sector
        link = LinkSpec(
            u=u,
            v=v,
            direction=direction,
            kind=kind,
            latch_id=latch_id,
            pit_id=pit_id,
            pit_capacity=pit_capacity,
            slab_count=slab_count,
            blocked_by_box_at=blocked_by_box_at,
            switch_side=switch_side,
            switch_room=switch_room,
            switch_player_balls=switch_player_balls,
            sector=lk_sector,
            note=note,
        )
        self.links.append(link)
        self._adj_dir[(u, direction)] = (v, link)
        if kind not in ('drop', 'paper_lift'):
            self._adj_dir[(v, opp)] = (u, link)
        return link

    def add_chute(
        self,
        pusher_tile: str,
        box_tile: str,
        landing_tile: str,
        direction: DirName,
        *,
        kind: Literal['box', 'ball'] = 'box',
        sector: int | None = None,
    ) -> None:
        self.tiles[box_tile].open_sides.add(direction)
        self.tiles[box_tile].is_chute_pad = True
        self.tiles[box_tile].can_fall = True
        ch_sector = self.tiles[box_tile].sector if sector is None else sector
        self.chutes.append(
            ChuteSpec(pusher_tile, box_tile, landing_tile, direction, kind=kind, sector=ch_sector)
        )

    def add_ball_chute(
        self,
        pusher_tile: str,
        ball_tile: str,
        landing_tile: str,
        direction: DirName,
        *,
        sector: int | None = None,
    ) -> None:
        self.add_chute(pusher_tile, ball_tile, landing_tile, direction, kind='ball', sector=sector)

    def set_start(self, tile_id: str, exit_dir: DirName) -> None:
        self.start_tile = tile_id
        self.start_dir = exit_dir

    def set_goal(self, tile_id: str, entry_dir: DirName) -> None:
        self.goal_tile = tile_id
        self.goal_dir = entry_dir
        self.tiles[tile_id].open_sides.add(entry_dir)

    def check_runways(self, max_pit_runway: float = 12.6) -> list[str]:
        return check_board_runways(self, max_pit_runway=max_pit_runway)


def _pack_tagged_stopper_chunks(
    entries: list[tuple[str, Mesh]],
    max_vertices: int,
) -> list[tuple[Mesh, list[str]]]:
    """Pack per-stopper sub-meshes into <= max_vertices chunks while preserving exact owner IDs."""
    chunks: list[tuple[Mesh, list[str]]] = []
    current = Mesh()
    owners: set[str] = set()
    for owner_id, piece in entries:
        if piece.face_count == 0:
            continue
        if current.face_count > 0 and current.count + piece.count > max_vertices:
            chunks.append((current, sorted(owners)))
            current = Mesh()
            owners = set()
        if piece.count > max_vertices:
            for sub in piece.split(max_vertices):
                chunks.append((sub, [owner_id]))
            continue
        append_faces(current, extract_faces(piece))
        owners.add(owner_id)
    if current.face_count > 0:
        chunks.append((current, sorted(owners)))
    return chunks


def compile_board(
    board: Any,
    out_dir: Path,
    elements_dir: Path,
    nmo_bin: Path,
    *,
    out_nmo: Path | None = None,
    max_mesh_vertices: int | None = None,
) -> dict[str, Any]:
    """Compile a `RoomBoard` (or compatible board) into a verified Virtools v8 `.nmo`
    plus `gameplay_semantics.json` bound by stable entity IDs."""
    max_verts = DEFAULT_MAX_MESH_VERTICES if max_mesh_vertices is None else int(max_mesh_vertices)
    out_dir = out_dir.resolve()
    if out_dir.exists():
        shutil.rmtree(out_dir)
    out_dir.mkdir(parents=True)

    floor_buckets: dict[tuple[int, int, str], Mesh] = {}
    floor_solids: dict[tuple[int, int, str], list[SolidBox]] = {}
    wall_buckets: dict[tuple[int, int], Mesh] = {}
    tagged_stoppers: list[tuple[str, Mesh]] = []
    solids: list[SolidBox] = []
    ramp_counter = 0

    def y_band(y: float) -> str:
        return f'y{round(y * 10):+05d}'

    def get_floor_mesh(sec: int, deck: int, tag: str) -> tuple[tuple[int, int, str], Mesh]:
        key = (sec, deck, tag)
        if key not in floor_buckets:
            floor_buckets[key] = Mesh()
            floor_solids[key] = []
        return key, floor_buckets[key]

    def get_wall_mesh(sec: int, deck: int) -> Mesh:
        key = (sec, deck)
        if key not in wall_buckets:
            wall_buckets[key] = Mesh()
        return wall_buckets[key]

    def record_floor_solids(key: tuple[int, int, str], start_idx: int) -> None:
        for item in solids[start_idx:]:
            if not item[6].endswith((':wL', ':wR')):
                floor_solids[key].append(item)

    elements: list[tuple[str, list[float], float, int, tuple[str, Any] | None]] = []
    modules: list[tuple[str, list[float], float, int, tuple[str, Any] | None]] = []
    module_floors: list[tuple[str, list[float], float, int]] = []
    fan_housings: list[tuple[list[float], int]] = []
    trafo_kinds_used: set[str] = set()
    checkpoint_tiles: list[Any] = []

    def tile_half_extent(tile: Any, direction: DirName) -> float:
        if tile.native_pad == 'Floor_Start':
            return START_OPENING
        if tile.native_pad == 'Floor_Checkpoint':
            return CHECKPOINT_OPENING
        return tile.size / 2.0

    def tile_wall_t(tile: Any) -> float:
        if tile.no_walls or tile.native_pad is not None:
            return 0.0
        return (tile.size - tile.guide_width) / 2.0 if tile.guide_width is not None else WALL_T

    # Ensure switch_room sides are opened before wall emission.
    for lk in board.links:
        if lk.kind == 'switch_bridge' and lk.switch_room and lk.switch_room in board.tiles:
            dx, dz = DIR_VEC[lk.direction]
            rx, rz = right_of(dx, dz)
            sign = 1.0 if lk.switch_side == 'right' else -1.0
            out_dx, out_dz = sign * rx, sign * rz
            board.tiles[lk.switch_room].open_sides.add(OPP_DIR[dir_name_of(out_dx, out_dz)])

    # --- A. Floor tiles, Floor_Trafo_* pedestals, tagged stoppers, and disjoint walls ---
    for t in board.tiles.values():
        hx = tile_half_extent(t, '+x')
        hz = tile_half_extent(t, '+z')
        sx0, sx1 = t.cx - hx, t.cx + hx
        sz0, sz1 = t.cz - hz, t.cz + hz
        y = t.cy
        for dname in ('+x', '-x', '+z', '-z'):
            if dname in t.stopper_sides:
                sm = Mesh()
                if dname == '+x':
                    add_textured_box(sm, sx1 - 0.3, sx1, y + 0.1, y + 4.5, sz0, sz1, 'Floor_Stopper_Wood', 'Floor_Stopper_Wood')
                elif dname == '-x':
                    add_textured_box(sm, sx0, sx0 + 0.3, y + 0.1, y + 4.5, sz0, sz1, 'Floor_Stopper_Wood', 'Floor_Stopper_Wood')
                elif dname == '+z':
                    add_textured_box(sm, sx0, sx1, y + 0.1, y + 4.5, sz1 - 0.3, sz1, 'Floor_Stopper_Wood', 'Floor_Stopper_Wood')
                elif dname == '-z':
                    add_textured_box(sm, sx0, sx1, y + 0.1, y + 4.5, sz0, sz0 + 0.3, 'Floor_Stopper_Wood', 'Floor_Stopper_Wood')
                tagged_stoppers.append((_stopper_entity_id(t.id, dname), sm))

        if t.native_pad == 'Floor_Checkpoint':
            checkpoint_tiles.append(t)
            continue
        if t.native_pad == 'Floor_Start':
            continue

        hs = t.size / 2.0
        x0, x1 = t.cx - hs, t.cx + hs
        z0, z1 = t.cz - hs, t.cz + hs
        fkey, floor_mesh = get_floor_mesh(t.sector, t.deck, y_band(y))
        wall_mesh = get_wall_mesh(t.sector, t.deck)
        s0 = len(solids)

        if t.has_fan_hole or t.trafo is not None:
            hx0, hx1 = t.cx - 2.5, t.cx + 2.5
            hz0, hz1 = t.cz - 2.5, t.cz + 2.5
            if hx0 - x0 > 1e-4:
                add_textured_box(floor_mesh, x0, hx0, y - FLOOR_D, y, z0, z1, t.top_mat, 'Floor_Side', solids=solids, label=f'floor:{t.id}:W')
            if x1 - hx1 > 1e-4:
                add_textured_box(floor_mesh, hx1, x1, y - FLOOR_D, y, z0, z1, t.top_mat, 'Floor_Side', solids=solids, label=f'floor:{t.id}:E')
            if hz0 - z0 > 1e-4:
                add_textured_box(floor_mesh, hx0, hx1, y - FLOOR_D, y, z0, hz0, t.top_mat, 'Floor_Side', solids=solids, label=f'floor:{t.id}:S')
            if z1 - hz1 > 1e-4:
                add_textured_box(floor_mesh, hx0, hx1, y - FLOOR_D, y, hz1, z1, t.top_mat, 'Floor_Side', solids=solids, label=f'floor:{t.id}:N')

            if t.has_fan_hole:
                record_floor_solids(fkey, s0)
                fan_housings.append(([t.cx, y, t.cz], t.sector))
                modules.append(('P_Modul_18', [t.cx, y - FAN_BELOW, t.cz], 0.0, t.sector, None))
                solids.append((hx0, hx1, y - 3.07, y + 0.35, hz0, hz1, f'fan:{t.id}'))
            elif t.trafo is not None:
                mat = f'Floor_Trafo_{t.trafo}'
                trafo_kinds_used.add(t.trafo)
                add_trafo_pad(floor_mesh, t.cx, t.cz, y, mat)
                floor_mesh.quad(
                    'Floor_Side',
                    (0.0, -1.0, 0.0),
                    ((hx0, y - FLOOR_D, hz0), (0.0, 0.0)),
                    ((hx1, y - FLOOR_D, hz0), (1.0, 0.0)),
                    ((hx1, y - FLOOR_D, hz1), (1.0, 1.0)),
                    ((hx0, y - FLOOR_D, hz1), (0.0, 1.0)),
                )
                solids.append((hx0, hx1, y - FLOOR_D, y, hz0, hz1, f'trafo_pad:{t.id}'))
                record_floor_solids(fkey, s0)
                elements.append((f'P_Trafo_{t.trafo}', [t.cx, y + TRAFO_LIFTS[t.trafo], t.cz], 0.0, t.sector, None))
        else:
            add_textured_box(floor_mesh, x0, x1, y - FLOOR_D, y, z0, z1, t.top_mat, 'Floor_Side', solids=solids, label=f'floor:{t.id}')
            record_floor_solids(fkey, s0)

        if t.no_walls:
            continue

        wt = tile_wall_t(t)
        b_len = 2.0 if t.bevel_entrances else 0.0
        tip_t = 0.08
        has_nx = '-x' not in t.open_sides
        has_px = '+x' not in t.open_sides
        x_in0 = x0 + (wt if has_nx else 0.0)
        x_in1 = x1 - (wt if has_px else 0.0)

        for dname in ('+x', '-x', '+z', '-z'):
            if dname not in t.open_sides:
                if dname in ('+x', '-x'):
                    bev_lo = b_len if (b_len > 0 and board._adj_dir.get((t.id, '-z')) and board._adj_dir[(t.id, '-z')][1].kind == 'open') else 0.0
                    bev_hi = b_len if (b_len > 0 and board._adj_dir.get((t.id, '+z')) and board._adj_dir[(t.id, '+z')][1].kind == 'open') else 0.0
                    za, zb = z0 + bev_lo, z1 - bev_hi
                    if dname == '+x':
                        add_textured_box(wall_mesh, x1 - wt, x1, y, y + WALL_H, za, zb, 'Floor_Top_Flat', 'Floor_Side', solids=solids, label=f'wall:{t.id}:+x')
                        if bev_lo > 0:
                            add_convex_quad_prism(wall_mesh, [(x1 - tip_t, z0), (x1, z0), (x1, za), (x1 - wt, za)], y, y + WALL_H, 'Floor_Top_Flat', 'Floor_Side', solids=solids, label=f'bevel:{t.id}:+x:-z')
                        if bev_hi > 0:
                            add_convex_quad_prism(wall_mesh, [(x1 - wt, zb), (x1, zb), (x1, z1), (x1 - tip_t, z1)], y, y + WALL_H, 'Floor_Top_Flat', 'Floor_Side', solids=solids, label=f'bevel:{t.id}:+x:+z')
                    else:
                        add_textured_box(wall_mesh, x0, x0 + wt, y, y + WALL_H, za, zb, 'Floor_Top_Flat', 'Floor_Side', solids=solids, label=f'wall:{t.id}:-x')
                        if bev_lo > 0:
                            add_convex_quad_prism(wall_mesh, [(x0, z0), (x0 + tip_t, z0), (x0 + wt, za), (x0, za)], y, y + WALL_H, 'Floor_Top_Flat', 'Floor_Side', solids=solids, label=f'bevel:{t.id}:-x:-z')
                        if bev_hi > 0:
                            add_convex_quad_prism(wall_mesh, [(x0, zb), (x0 + wt, zb), (x0 + tip_t, z1), (x0, z1)], y, y + WALL_H, 'Floor_Top_Flat', 'Floor_Side', solids=solids, label=f'bevel:{t.id}:-x:+z')
                else:
                    bev_lo = b_len if (b_len > 0 and not has_nx and board._adj_dir.get((t.id, '-x')) and board._adj_dir[(t.id, '-x')][1].kind == 'open') else 0.0
                    bev_hi = b_len if (b_len > 0 and not has_px and board._adj_dir.get((t.id, '+x')) and board._adj_dir[(t.id, '+x')][1].kind == 'open') else 0.0
                    xa, xb = x_in0 + bev_lo, x_in1 - bev_hi
                    if dname == '+z':
                        add_textured_box(wall_mesh, xa, xb, y, y + WALL_H, z1 - wt, z1, 'Floor_Top_Flat', 'Floor_Side', solids=solids, label=f'wall:{t.id}:+z')
                        if bev_lo > 0:
                            add_convex_quad_prism(wall_mesh, [(x_in0, z1 - tip_t), (xa, z1 - wt), (xa, z1), (x_in0, z1)], y, y + WALL_H, 'Floor_Top_Flat', 'Floor_Side', solids=solids, label=f'bevel:{t.id}:+z:-x')
                        if bev_hi > 0:
                            add_convex_quad_prism(wall_mesh, [(xb, z1 - wt), (x_in1, z1 - tip_t), (x_in1, z1), (xb, z1)], y, y + WALL_H, 'Floor_Top_Flat', 'Floor_Side', solids=solids, label=f'bevel:{t.id}:+z:+x')
                    else:
                        add_textured_box(wall_mesh, xa, xb, y, y + WALL_H, z0, z0 + wt, 'Floor_Top_Flat', 'Floor_Side', solids=solids, label=f'wall:{t.id}:-z')
                        if bev_lo > 0:
                            add_convex_quad_prism(wall_mesh, [(x_in0, z0), (xa, z0), (xa, z0 + wt), (x_in0, z0 + tip_t)], y, y + WALL_H, 'Floor_Top_Flat', 'Floor_Side', solids=solids, label=f'bevel:{t.id}:-z:-x')
                        if bev_hi > 0:
                            add_convex_quad_prism(wall_mesh, [(xb, z0), (x_in1, z0), (x_in1, z0 + tip_t), (xb, z0 + wt)], y, y + WALL_H, 'Floor_Top_Flat', 'Floor_Side', solids=solids, label=f'bevel:{t.id}:-z:+x')

    # --- B. Connectors, lintels, pits, lifts, and stock PH modules ---
    for lk in board.links:
        tu, tv = board.tiles[lk.u], board.tiles[lk.v]
        dx, dz = DIR_VEC[lk.direction]
        rx, rz = right_of(dx, dz)
        u_ext = tile_half_extent(tu, lk.direction)
        v_ext = tile_half_extent(tv, OPP_DIR[lk.direction])
        u_edge_x = tu.cx + dx * u_ext
        u_edge_z = tu.cz + dz * u_ext
        v_edge_x = tv.cx - dx * v_ext
        v_edge_z = tv.cz - dz * v_ext
        gap = (v_edge_x - u_edge_x) * dx + (v_edge_z - u_edge_z) * dz
        y = tu.cy
        link_wall = get_wall_mesh(lk.sector, tu.deck)

        if lk.kind == 'lintel':
            v_wt = tile_wall_t(tv)
            d_left = dir_name_of(-rx, -rz)
            d_right = dir_name_of(rx, rz)
            c_lo = -(tv.size / 2.0 - (v_wt if d_left not in tv.open_sides else WALL_T))
            c_hi = +(tv.size / 2.0 - (v_wt if d_right not in tv.open_sides else WALL_T))
            _add_oriented_box(
                get_wall_mesh(tv.sector, tv.deck),
                v_edge_x,
                v_edge_z,
                dx,
                dz,
                0.0,
                0.7,
                tv.cy + LINTEL_BOTTOM,
                tv.cy + WALL_H,
                c_lo,
                c_hi,
                'Floor_Wood',
                'Floor_Wood',
                solids=solids,
                label=f'lintel:{lk.u}->{lk.v}',
            )

        if lk.kind in ('open', 'lintel'):
            if gap > 0.01:
                is_classic_narrow = (
                    tu.native_pad is not None
                    or tv.native_pad is not None
                    or tu.no_walls
                    or tv.no_walls
                )
                if abs(tu.cy - tv.cy) > 1e-3:
                    ramp_counter += 1
                    rkey, rmesh = get_floor_mesh(lk.sector, min(tu.deck, tv.deck), f'ramp_{ramp_counter:02d}')
                    s0 = len(solids)
                    _add_sloped_corridor(
                        rmesh,
                        link_wall,
                        u_edge_x,
                        u_edge_z,
                        dx,
                        dz,
                        gap,
                        tu.cy,
                        tv.cy,
                        width=5.0 if is_classic_narrow else 6.5,
                        walls=not is_classic_narrow,
                        top_mat='Floor_Top_Flat' if is_classic_narrow else 'Floor_Top_Boderless',
                        solids=solids,
                        label=f'ramp:{lk.u}->{lk.v}',
                    )
                    record_floor_solids(rkey, s0)
                else:
                    fkey, fmesh = get_floor_mesh(lk.sector, tu.deck, y_band(y))
                    s0 = len(solids)
                    _add_bridge_corridor(
                        fmesh,
                        link_wall,
                        u_edge_x,
                        u_edge_z,
                        dx,
                        dz,
                        gap,
                        y,
                        width=5.0 if is_classic_narrow else 6.5,
                        walls=not is_classic_narrow,
                        top_mat='Floor_Top_Flat' if is_classic_narrow else 'Floor_Top_Boderless',
                        solids=solids,
                        label=f'corr:{lk.u}->{lk.v}',
                    )
                    record_floor_solids(fkey, s0)

        elif lk.kind == 'box_pit':
            pw = PIT_WIDTH / 2.0
            pit_wt = max(WALL_T, (tu.size - PIT_WIDTH) / 2.0)
            depth = lk.pit_capacity * BOX_SIZE + 0.08
            mid_x = (u_edge_x + v_edge_x) / 2.0
            mid_z = (u_edge_z + v_edge_z) / 2.0
            hl = gap / 2.0
            pkey, pmesh = get_floor_mesh(lk.sector, tu.deck, f'pit_{lk.pit_id or lk.u}')
            s0 = len(solids)
            _add_oriented_box(
                pmesh,
                mid_x,
                mid_z,
                dx,
                dz,
                -hl,
                hl,
                y - depth - 2.0,
                y - depth,
                -pw - pit_wt,
                pw + pit_wt,
                'Floor_Top_Boderless',
                'Floor_Side',
                solids=solids,
                label=f'pit:{lk.pit_id}:bottom',
            )
            record_floor_solids(pkey, s0)
            if depth > FLOOR_D + 1e-3:
                _add_oriented_box(
                    link_wall,
                    mid_x,
                    mid_z,
                    dx,
                    dz,
                    -hl - 0.6,
                    -hl,
                    y - depth,
                    y - FLOOR_D,
                    -pw,
                    pw,
                    'Floor_Top_Flat',
                    'Floor_Side',
                    solids=solids,
                    label=f'pit:{lk.pit_id}:front_low',
                )
                _add_oriented_box(
                    link_wall,
                    mid_x,
                    mid_z,
                    dx,
                    dz,
                    hl,
                    hl + 0.6,
                    y - depth,
                    y - FLOOR_D,
                    -pw,
                    pw,
                    'Floor_Top_Flat',
                    'Floor_Side',
                    solids=solids,
                    label=f'pit:{lk.pit_id}:back_low',
                )
            _add_oriented_box(
                link_wall,
                mid_x,
                mid_z,
                dx,
                dz,
                -hl,
                hl,
                y - depth,
                y + WALL_H,
                -pw - pit_wt,
                -pw,
                'Floor_Top_Flat',
                'Floor_Side',
                solids=solids,
                label=f'pit:{lk.pit_id}:left_wall',
            )
            _add_oriented_box(
                link_wall,
                mid_x,
                mid_z,
                dx,
                dz,
                -hl,
                hl,
                y - depth,
                y + WALL_H,
                pw,
                pw + pit_wt,
                'Floor_Top_Flat',
                'Floor_Side',
                solids=solids,
                label=f'pit:{lk.pit_id}:right_wall',
            )

        elif lk.kind == 'plates':
            need_gap, along, below = BRIDGES['P_Modul_29']
            pad_each = max(0.0, (gap - need_gap) / 2.0)
            if pad_each > 0.01:
                ukey, umesh = get_floor_mesh(tu.sector, tu.deck, y_band(y))
                s0 = len(solids)
                _add_bridge_corridor(umesh, link_wall, u_edge_x, u_edge_z, dx, dz, pad_each, y, width=5.0, walls=False, top_mat='Floor_Top_Flat', solids=solids, label=f'plates_u:{lk.u}')
                record_floor_solids(ukey, s0)
                vkey, vmesh = get_floor_mesh(tv.sector, tv.deck, y_band(y))
                s0 = len(solids)
                _add_bridge_corridor(vmesh, link_wall, v_edge_x - dx * pad_each, v_edge_z - dz * pad_each, dx, dz, pad_each, y, width=5.0, walls=False, top_mat='Floor_Top_Flat', solids=solids, label=f'plates_v:{lk.v}')
                record_floor_solids(vkey, s0)
            mx = u_edge_x + dx * (pad_each + along)
            mz = u_edge_z + dz * (pad_each + along)
            modules.append(('P_Modul_29', [mx, y - below, mz], turn_deg(dx, dz), lk.sector, None))

        elif lk.kind == 'paper_slabs':
            step = SLAB + SLAB_GAP
            need_gap = step * lk.slab_count + SLAB_GAP
            pad_each = max(0.0, (gap - need_gap) / 2.0)
            if pad_each > 0.01:
                ukey, umesh = get_floor_mesh(tu.sector, tu.deck, y_band(y))
                s0 = len(solids)
                _add_bridge_corridor(umesh, link_wall, u_edge_x, u_edge_z, dx, dz, pad_each, y, width=5.0, walls=False, top_mat='Floor_Top_Flat', solids=solids, label=f'slabs_u:{lk.u}')
                record_floor_solids(ukey, s0)
                vkey, vmesh = get_floor_mesh(tv.sector, tv.deck, y_band(y))
                s0 = len(solids)
                _add_bridge_corridor(vmesh, link_wall, v_edge_x - dx * pad_each, v_edge_z - dz * pad_each, dx, dz, pad_each, y, width=5.0, walls=False, top_mat='Floor_Top_Flat', solids=solids, label=f'slabs_v:{lk.v}')
                record_floor_solids(vkey, s0)
            turn = turn_deg(-dx, -dz)
            for k in range(lk.slab_count):
                along = pad_each + SLAB_GAP + SLAB / 2.0 + step * k
                mx = u_edge_x + dx * along
                mz = u_edge_z + dz * along
                modules.append(('P_Modul_41', [mx, y, mz], turn, lk.sector, None))

        elif lk.kind == 'drawbridge':
            need_gap = 20.0
            pad_each = max(0.0, (gap - need_gap) / 2.0)
            if pad_each > 0.01:
                ukey, umesh = get_floor_mesh(tu.sector, tu.deck, y_band(y))
                s0 = len(solids)
                _add_bridge_corridor(umesh, link_wall, u_edge_x, u_edge_z, dx, dz, pad_each, y, width=5.0, walls=False, top_mat='Floor_Top_Flat', solids=solids, label=f'db_u:{lk.u}')
                record_floor_solids(ukey, s0)
                vkey, vmesh = get_floor_mesh(tv.sector, tv.deck, y_band(y))
                s0 = len(solids)
                _add_bridge_corridor(vmesh, link_wall, v_edge_x - dx * pad_each, v_edge_z - dz * pad_each, dx, dz, pad_each, y, width=5.0, walls=False, top_mat='Floor_Top_Flat', solids=solids, label=f'db_v:{lk.v}')
                record_floor_solids(vkey, s0)
            mx = u_edge_x + dx * (pad_each + DRAWBRIDGE_HINGE)
            mz = u_edge_z + dz * (pad_each + DRAWBRIDGE_HINGE)
            turn = turn_deg(-dx, -dz)
            tag = ('latch', lk.latch_id) if lk.latch_id else None
            modules.append(('P_Modul_25', [mx, y, mz], turn, lk.sector, tag))
            module_floors.append(('P_Modul_25', [mx, y, mz], turn, lk.sector))
            d_left = dir_name_of(-rx, -rz)
            d_right = dir_name_of(rx, rz)
            for tile_end, ex, ez, a0, a1, side_lbl in (
                (tu, u_edge_x, u_edge_z, -0.5, 0.0, 'u'),
                (tv, v_edge_x, v_edge_z, 0.0, 0.5, 'v'),
            ):
                twt = tile_wall_t(tile_end)
                for sign, side_d in ((-1.0, d_left), (1.0, d_right)):
                    outer = tile_end.size / 2.0 - (twt if side_d not in tile_end.open_sides else 0.0)
                    if outer > 2.5 + 1e-3:
                        c0, c1 = sorted((sign * 2.5, sign * outer))
                        _add_oriented_box(
                            get_wall_mesh(tile_end.sector, tile_end.deck),
                            ex,
                            ez,
                            dx,
                            dz,
                            a0,
                            a1,
                            y,
                            y + WALL_H,
                            c0,
                            c1,
                            'Floor_Top_Flat',
                            'Floor_Side',
                            solids=solids,
                            label=f'db_jamb:{lk.latch_id}:{side_lbl}:{side_d}',
                        )

        elif lk.kind == 'switch_bridge':
            need_gap = 2 * SWITCH_SPAN
            pad_each = max(0.0, (gap - need_gap) / 2.0)
            if pad_each > 0.01:
                ukey, umesh = get_floor_mesh(tu.sector, tu.deck, y_band(y))
                s0 = len(solids)
                _add_bridge_corridor(umesh, link_wall, u_edge_x, u_edge_z, dx, dz, pad_each, y, width=5.0, walls=False, top_mat='Floor_Top_Flat', solids=solids, label=f'sb_u:{lk.u}')
                record_floor_solids(ukey, s0)
                vkey, vmesh = get_floor_mesh(tv.sector, tv.deck, y_band(y))
                s0 = len(solids)
                _add_bridge_corridor(vmesh, link_wall, v_edge_x - dx * pad_each, v_edge_z - dz * pad_each, dx, dz, pad_each, y, width=5.0, walls=False, top_mat='Floor_Top_Flat', solids=solids, label=f'sb_v:{lk.v}')
                record_floor_solids(vkey, s0)
            sign = 1.0 if lk.switch_side == 'right' else -1.0
            out_dx, out_dz = sign * rx, sign * rz
            mid_along = pad_each + SWITCH_SPAN
            mx = u_edge_x + dx * mid_along + out_dx * SWITCH_MODULE
            mz = u_edge_z + dz * mid_along + out_dz * SWITCH_MODULE
            turn = turn_deg(out_dx, out_dz)
            tag = ('latch', lk.latch_id) if lk.latch_id else None
            modules.append(('P_Modul_37', [mx, y, mz], turn, lk.sector, tag))
            module_floors.append(('P_Modul_37', [mx, y, mz], turn, lk.sector))
            ckey, cmesh = get_floor_mesh(lk.sector, tu.deck, y_band(y))
            s0 = len(solids)
            _add_bridge_corridor(cmesh, link_wall, u_edge_x + dx * pad_each, u_edge_z + dz * pad_each, dx, dz, 0.25, y, width=5.0, walls=False, top_mat='Floor_Top_Flat', solids=solids, label=f'sb_col_u:{lk.latch_id}')
            _add_bridge_corridor(cmesh, link_wall, v_edge_x - dx * (pad_each + 0.25), v_edge_z - dz * (pad_each + 0.25), dx, dz, 0.25, y, width=5.0, walls=False, top_mat='Floor_Top_Flat', solids=solids, label=f'sb_col_v:{lk.latch_id}')
            record_floor_solids(ckey, s0)
            if lk.switch_room and lk.switch_room in board.tiles:
                sr = board.tiles[lk.switch_room]
                pad_outer_x = mx + out_dx * 8.73
                pad_outer_z = mz + out_dz * 8.73
                sr_near_x = sr.cx - out_dx * (sr.size / 2.0)
                sr_near_z = sr.cz - out_dz * (sr.size / 2.0)
                conn_len = (sr_near_x - pad_outer_x) * out_dx + (sr_near_z - pad_outer_z) * out_dz
                if conn_len > 0.05:
                    if sr.cy - y >= 3.5:
                        cliff_drop = 2.5
                        y_top_ramp = sr.cy - cliff_drop
                        ramp_counter += 1
                        rkey, rmesh = get_floor_mesh(lk.sector, tu.deck, f'ramp_{ramp_counter:02d}')
                        s0 = len(solids)
                        _add_sloped_corridor(
                            rmesh,
                            link_wall,
                            pad_outer_x,
                            pad_outer_z,
                            out_dx,
                            out_dz,
                            conn_len,
                            y,
                            y_top_ramp,
                            width=5.0,
                            walls=True,
                            wall_h=WALL_H + cliff_drop,
                            top_mat='Floor_Top_Flat',
                            solids=solids,
                            label=f'sb_pad_chute:{lk.latch_id}',
                        )
                        record_floor_solids(rkey, s0)
                    elif abs(sr.cy - y) > 1e-3:
                        ramp_counter += 1
                        rkey, rmesh = get_floor_mesh(lk.sector, tu.deck, f'ramp_{ramp_counter:02d}')
                        s0 = len(solids)
                        _add_sloped_corridor(
                            rmesh,
                            link_wall,
                            pad_outer_x,
                            pad_outer_z,
                            out_dx,
                            out_dz,
                            conn_len,
                            y,
                            sr.cy,
                            width=5.0,
                            walls=True,
                            top_mat='Floor_Top_Flat',
                            solids=solids,
                            label=f'sb_pad_ramp:{lk.latch_id}',
                        )
                        record_floor_solids(rkey, s0)
                    else:
                        s0 = len(solids)
                        _add_bridge_corridor(
                            cmesh,
                            link_wall,
                            pad_outer_x,
                            pad_outer_z,
                            out_dx,
                            out_dz,
                            conn_len,
                            y,
                            width=5.0,
                            walls=False,
                            top_mat='Floor_Top_Flat',
                            solids=solids,
                            label=f'sb_pad_conn:{lk.latch_id}',
                        )
                        record_floor_solids(ckey, s0)
                sr.open_sides.add(OPP_DIR[dir_name_of(out_dx, out_dz)])

        elif lk.kind == 'paper_lift':
            sh = tu.size / 2.0 - WALL_T
            for sdir in ('+x', '-x', '+z', '-z'):
                if sdir in tu.open_sides and sdir not in tu.lintel_sides:
                    sdx, sdz = DIR_VEC[sdir]
                    adj = board._adj_dir.get((tu.id, sdir))
                    c_lintel = 2.5 if (adj and adj[1].kind == 'drawbridge') else sh
                    _add_oriented_box(
                        link_wall,
                        tu.cx,
                        tu.cz,
                        sdx,
                        sdz,
                        sh,
                        sh + WALL_T,
                        tu.cy + 4.8,
                        tu.cy + WALL_H,
                        -c_lintel,
                        c_lintel,
                        'Floor_Top_Flat',
                        'Floor_Side',
                        solids=solids,
                        label=f'fan_lintel:{tu.id}:{sdir}',
                    )
            for sdir in ('+x', '-x', '+z', '-z'):
                sdx, sdz = DIR_VEC[sdir]
                bot = tu.cy + WALL_H
                top = tv.cy if sdir == lk.direction else tv.cy + WALL_H
                if top > bot + 0.1:
                    c_ext = (sh + WALL_T) if sdir in ('+x', '-x') else sh
                    _add_oriented_box(
                        get_wall_mesh(tv.sector, tv.deck),
                        tu.cx,
                        tu.cz,
                        sdx,
                        sdz,
                        sh,
                        sh + WALL_T,
                        bot,
                        top,
                        -c_ext,
                        c_ext,
                        'Floor_Top_Flat',
                        'Floor_Side',
                        solids=solids,
                        label=f'fan_tower:{tu.id}:{sdir}',
                    )
            lip_start_x = tu.cx + dx * (tu.size / 2.0)
            lip_start_z = tu.cz + dz * (tu.size / 2.0)
            lip_len = (v_edge_x - lip_start_x) * dx + (v_edge_z - lip_start_z) * dz
            if lip_len > 0.05:
                lkey, lmesh = get_floor_mesh(tv.sector, tv.deck, y_band(tv.cy))
                s0 = len(solids)
                _add_bridge_corridor(
                    lmesh,
                    get_wall_mesh(tv.sector, tv.deck),
                    lip_start_x,
                    lip_start_z,
                    dx,
                    dz,
                    lip_len,
                    tv.cy,
                    width=6.5,
                    walls=True,
                    solids=solids,
                    label=f'fan_lip:{lk.u}->{lk.v}',
                )
                record_floor_solids(lkey, s0)

        elif lk.kind == 'drop':
            lip_len = max(0.0, gap - 4.5)
            if lip_len > 0.05:
                dkey, dmesh = get_floor_mesh(tu.sector, tu.deck, y_band(tu.cy))
                s0 = len(solids)
                _add_bridge_corridor(
                    dmesh,
                    link_wall,
                    u_edge_x,
                    u_edge_z,
                    dx,
                    dz,
                    lip_len,
                    tu.cy,
                    width=5.6,
                    walls=True,
                    solids=solids,
                    label=f'drop_lip:{lk.u}->{lk.v}',
                )
                record_floor_solids(dkey, s0)

    # --- C. Vertical box & free-ball drop chutes ---
    for ch in board.chutes:
        tb = board.tiles[ch.box_tile]
        tl = board.tiles[ch.landing_tile]
        dx, dz = DIR_VEC[ch.direction]
        chute_t = 0.45
        bot = tl.cy + WALL_H
        top = tb.cy + 4.5
        chute_wall = get_wall_mesh(ch.sector, tb.deck)
        if ch.kind == 'ball':
            sh_along = 2.65
            sh_cross = (tb.guide_width / 2.0) if tb.guide_width is not None else 2.65
            for sdir in ('+x', '-x', '+z', '-z'):
                sdx, sdz = DIR_VEC[sdir]
                is_along = (sdx * dx + sdz * dz) != 0
                sh_this = sh_along if is_along else sh_cross
                c_ext = sh_cross if is_along else (sh_along + chute_t)
                s_top = tb.cy if sdir == OPP_DIR[ch.direction] else top
                if s_top > bot + 0.1:
                    _add_oriented_box(
                        chute_wall,
                        tl.cx,
                        tl.cz,
                        sdx,
                        sdz,
                        sh_this,
                        sh_this + chute_t,
                        bot,
                        s_top,
                        -c_ext,
                        c_ext,
                        'Floor_Top_Flat',
                        'Floor_Side',
                        solids=solids,
                        label=f'chute:{ch.box_tile}:{sdir}',
                    )
        else:
            sh_far = 3.55
            sh_near = 3.55
            sh_cross = (tb.guide_width / 2.0) if tb.guide_width is not None else 2.80
            _add_oriented_box(
                chute_wall,
                tl.cx,
                tl.cz,
                dx,
                dz,
                sh_far,
                sh_far + chute_t,
                bot,
                top,
                -sh_cross,
                sh_cross,
                'Floor_Top_Flat',
                'Floor_Side',
                solids=solids,
                label=f'chute:{ch.box_tile}:far',
            )
            near_top = tb.cy - FLOOR_D
            if near_top > bot + 0.1:
                _add_oriented_box(
                    chute_wall,
                    tl.cx,
                    tl.cz,
                    dx,
                    dz,
                    -sh_near - chute_t,
                    -sh_near,
                    bot,
                    near_top,
                    -sh_cross,
                    sh_cross,
                    'Floor_Top_Flat',
                    'Floor_Side',
                    solids=solids,
                    label=f'chute:{ch.box_tile}:near',
                )
            a_lo = -(TILE - tb.size / 2.0)
            a_hi = sh_far + chute_t
            for side_tag, c0, c1 in (
                ('left', -sh_cross - chute_t, -sh_cross),
                ('right', sh_cross, sh_cross + chute_t),
            ):
                _add_oriented_box(
                    chute_wall,
                    tl.cx,
                    tl.cz,
                    dx,
                    dz,
                    a_lo,
                    a_hi,
                    bot,
                    top,
                    c0,
                    c1,
                    'Floor_Top_Flat',
                    'Floor_Side',
                    solids=solids,
                    label=f'chute:{ch.box_tile}:{side_tag}',
                )

    # --- C2. Automated Anti-Z-Fighting, Shadow Isolation & Checkpoint Verification ---
    overlaps = check_mesh_overlaps(solids)
    if overlaps:
        raise RuntimeError(
            f'Detected {len(overlaps)} overlapping solid mesh region(s) (Z-fighting risk):\n  '
            + '\n  '.join(overlaps[:20])
        )
    chunk_bboxes: dict[tuple[int, int, str], tuple[float, float, float, float, float, float]] = {}
    shadow_issues: list[str] = []
    for key, csolids in floor_solids.items():
        if not csolids:
            continue
        for i in range(len(csolids)):
            ax0, ax1, ay0, ay1, az0, az1, al = csolids[i]
            for j in range(i + 1, len(csolids)):
                bx0, bx1, by0, by1, bz0, bz1, bl = csolids[j]
                if (
                    min(ax1, bx1) - max(ax0, bx0) > 0.1
                    and min(az1, bz1) - max(az0, bz0) > 0.1
                    and (abs(ay1 - by1) > 2.5 or abs(ay0 - by0) > 2.5)
                ):
                    shadow_issues.append(f'INTRA-CHUNK VERTICAL OVERLAP in {key}: {al} <-> {bl}')
        chunk_bboxes[key] = (
            min(s[0] for s in csolids),
            max(s[1] for s in csolids),
            min(s[2] for s in csolids),
            max(s[3] for s in csolids),
            min(s[4] for s in csolids),
            max(s[5] for s in csolids),
        )
    chunk_keys = sorted(chunk_bboxes)
    for i in range(len(chunk_keys)):
        ka = chunk_keys[i]
        ba = chunk_bboxes[ka]
        for j in range(i + 1, len(chunk_keys)):
            kb = chunk_keys[j]
            bb = chunk_bboxes[kb]
            if min(ba[1], bb[1]) - max(ba[0], bb[0]) <= 0.1 or min(ba[5], bb[5]) - max(ba[4], bb[4]) <= 0.1:
                continue
            for sa in floor_solids[ka]:
                for sb in floor_solids[kb]:
                    if min(sa[1], sb[1]) - max(sa[0], sb[0]) <= 0.1 or min(sa[5], sb[5]) - max(sa[4], sb[4]) <= 0.1:
                        continue
                    if sa[3] > sb[3] + 2.5 and ba[2] <= sb[3] + 4.0:
                        shadow_issues.append(
                            f'UPWARD SHADOW BLEED AABB: {ka} ({sa[6]}, chunk fmin.y={ba[2]:.1f}) over {kb} ({sb[6]}, y_top={sb[3]:.1f})'
                        )
                    if sb[3] > sa[3] + 2.5 and bb[2] <= sa[3] + 4.0:
                        shadow_issues.append(
                            f'UPWARD SHADOW BLEED AABB: {kb} ({sb[6]}, chunk fmin.y={bb[2]:.1f}) over {ka} ({sa[6]}, y_top={sa[3]:.1f})'
                        )
    if shadow_issues:
        raise RuntimeError(
            f'Detected {len(shadow_issues)} Shadow-group floor overlap hazard(s):\n  '
            + '\n  '.join(shadow_issues[:20])
        )
    if board.checkpoints:
        checkpoint_tiles = [board.tiles[tid] for tid, _, _, _ in sorted(board.checkpoints, key=lambda c: c[2])]
    if not checkpoint_tiles:
        raise ValueError(
            'Ballance levels require at least one Floor_Checkpoint (PC_Checkpoints >= 1); '
            'otherwise Gameplay_Events stalls in "set first Checkpoint" and disables the ESC pause menu.'
        )
    for ct in checkpoint_tiles:
        cdir = ct.checkpoint_dir or board.goal_dir
        in_lk = board._adj_dir.get((ct.id, OPP_DIR[cdir]))
        out_lk = board._adj_dir.get((ct.id, cdir))
        if not (in_lk and in_lk[1].kind == 'open' and out_lk and out_lk[1].kind == 'open'):
            raise ValueError(
                f'Floor_Checkpoint {ct.id!r} (dir={cdir}) must connect to solid open stone roads on BOTH ends '
                f'(got in={in_lk[1].kind if in_lk else None}, out={out_lk[1].kind if out_lk else None}); '
                f'otherwise its 5x5 end openings show missing faces!'
            )

    # --- D. Place P_Box crates, Free Balls, and Rewards ---
    for idx, br in enumerate(board.box_starts):
        t = board.tiles[br]
        elements.append(('P_Box', [t.cx, t.cy + ELEMENT_LIFT['P_Box'], t.cz], 0.0, t.sector, ('box', idx)))
    for fb in board.free_balls:
        t = board.tiles[fb.start_room]
        elements.append((f'P_Ball_{fb.kind}', [t.cx, t.cy + ELEMENT_LIFT[f'P_Ball_{fb.kind}'], t.cz], 0.0, t.sector, ('free_ball', fb.id)))
    for ep in board.extra_points:
        t = board.tiles[ep]
        elements.append(('P_Extra_Point', [t.cx, t.cy + ELEMENT_LIFT['P_Extra_Point'], t.cz], 0.0, t.sector, None))
    for el in board.extra_lives:
        t = board.tiles[el]
        elements.append(('P_Extra_Life', [t.cx, t.cy + ELEMENT_LIFT['P_Extra_Life'], t.cz], 0.0, t.sector, None))

    # --- E. Assemble manifest.json using unified ballance.route.manifest.Manifest ---
    used_kinds = sorted({k for k, _, _, _, _ in elements + modules})
    used_mod_kinds = sorted({k for k, _, _, _ in module_floors})
    assets = Assets(out_dir, used_kinds, used_mod_kinds, elements_dir)

    manifest = Manifest()
    assert board.start_tile and board.goal_tile
    st = board.tiles[board.start_tile]
    sdx, sdz = DIR_VEC[board.start_dir]
    s_heading = turn_deg(sdx, sdz)
    manifest.add(
        'PS_FourFlames_01',
        assets.mesh('PS_FourFlames'),
        [st.cx, st.cy - ROAD_ABOVE_MARKER, st.cz],
        ['PS_Levelstart'],
        turn=s_heading - 90.0,
    )
    manifest.add(
        'PR_Resetpoint_01',
        assets.mesh('PR_Resetpoint'),
        [st.cx, st.cy - ROAD_ABOVE_MARKER + FIRST_RESET_ABOVE, st.cz],
        ['PR_Resetpoints'],
        turn=s_heading + 180.0,
    )
    if st.native_pad == 'Floor_Start':
        s_pos = [st.cx, st.cy - ROAD_ABOVE_MARKER, st.cz]
        manifest.add('A01_Floor_01', assets.mesh('Floor_Start'), s_pos, STONE_FLOOR_GROUPS, turn=s_heading)
        manifest.materials.update(mesh_materials(assets.out / assets.mesh('Floor_Start')))
        manifest.materials.add('Floor_Top_Checkpoint')

    native_bindings: dict[str, Any] = {
        'stoppers': {},
        'boxes': {},
        'free_balls': {},
        'checkpoints': {},
        'latches': {},
    }

    gt = board.tiles[board.goal_tile]
    gdx, gdz = DIR_VEC[board.goal_dir]
    g_heading = turn_deg(gdx, gdz)
    for idx, ct in enumerate(checkpoint_tiles, start=1):
        c_pos = [ct.cx, ct.cy - ROAD_ABOVE_MARKER, ct.cz]
        cdir = ct.checkpoint_dir or board.goal_dir
        cdx, cdz = DIR_VEC[cdir]
        c_turn = turn_deg(cdx, cdz)
        pc_name = f'PC_TwoFlames_{idx:02d}'
        pr_name = f'PR_Resetpoint_{idx + 1:02d}'
        cname = f'A{idx + 1:02d}_Floor_01'
        manifest.add(pc_name, assets.mesh('PC_TwoFlames'), c_pos, ['PC_Checkpoints'], turn=c_turn)
        manifest.add(
            pr_name,
            assets.mesh('PR_Resetpoint'),
            [ct.cx, ct.cy - ROAD_ABOVE_MARKER + RESET_ABOVE, ct.cz],
            ['PR_Resetpoints'],
            turn=c_turn + 180.0,
        )
        manifest.add(cname, assets.mesh('Floor_Checkpoint'), c_pos, STONE_FLOOR_GROUPS, turn=c_turn)
        manifest.materials.update(mesh_materials(assets.out / assets.mesh('Floor_Checkpoint')))
        manifest.materials.add('Floor_Top_Checkpoint')
        native_bindings['checkpoints'][ct.id] = [pc_name, pr_name, cname]

    g_ext = tile_half_extent(gt, board.goal_dir)
    g_edge_x = gt.cx + gdx * g_ext
    g_edge_z = gt.cz + gdz * g_ext
    balloon_res = resource('Balloon')
    b_marker = balloon_res['parts'][0]
    bx = g_edge_x + gdx * BALLOON_REACH
    bz = g_edge_z + gdz * BALLOON_REACH
    manifest.add(
        'PE_Balloon_01',
        assets.mesh(b_marker['name']),
        [bx, gt.cy - BALLOON_BELOW_ROAD, bz],
        b_marker['groups'],
        turn=g_heading + balloon_res['placement']['yaw_offset'],
    )

    used_floor_nums: dict[int, int] = {}
    if st.native_pad == 'Floor_Start':
        used_floor_nums[1] = 1
    for idx in range(1, len(checkpoint_tiles) + 1):
        used_floor_nums[idx + 1] = 1
    for sec, deck, tag in sorted(floor_buckets):
        fmesh = floor_buckets[(sec, deck, tag)]
        if fmesh.face_count == 0:
            continue
        for chunk in fmesh.split(max_verts):
            fnum = used_floor_nums.get(sec, 0) + 1
            used_floor_nums[sec] = fnum
            obj_name = f'floor_s{sec:02d}_{fnum:02d}.obj'
            chunk.write(out_dir / obj_name)
            manifest.add(f'A{sec:02d}_Floor_{fnum:02d}', obj_name, [0.0, 0.0, 0.0], STONE_FLOOR_GROUPS)

    used_wall_nums: dict[int, int] = {}
    for sec, deck in sorted(wall_buckets):
        wmesh = wall_buckets[(sec, deck)]
        if wmesh.face_count == 0:
            continue
        for chunk in wmesh.split(max_verts):
            wnum = used_wall_nums.get(sec, 0) + 1
            used_wall_nums[sec] = wnum
            obj_name = f'wall_s{sec:02d}_{wnum:02d}.obj'
            chunk.write(out_dir / obj_name)
            manifest.add(f'A{sec:02d}_Wall_{wnum:02d}', obj_name, [0.0, 0.0, 0.0], WALL_GROUPS)

    for sidx, (chunk, owner_ids) in enumerate(
        _pack_tagged_stopper_chunks(tagged_stoppers, max_verts), start=1
    ):
        obj_name = 'puzzle_stoppers.obj' if sidx == 1 else f'puzzle_stoppers_{sidx:02d}.obj'
        chunk.write(out_dir / obj_name)
        sname = f'A01_Stopper_{sidx:02d}'
        manifest.add(sname, obj_name, [0.0, 0.0, 0.0], STOPPER_GROUPS, visible=False)
        for oid in owner_ids:
            native_bindings['stoppers'].setdefault(oid, []).append(sname)

    for idx, (pos, sec) in enumerate(fan_housings, 1):
        manifest.add(f'A{sec:02d}_Floor_Modul_18_{idx:02d}', assets.mesh('Floor_Modul_18'), pos, STONE_FLOOR_GROUPS)
    if fan_housings:
        manifest.materials.update(('Modul18_Top', 'Modul18_Gitter'))

    for kind, pos, turn, sec in module_floors:
        for mf in MODULE_FLOORS.get(kind, []):
            n = manifest.number(mf.name)
            mname = f'A{sec:02d}_{mf.name}_{n:02d}'
            manifest.add(mname, assets.mesh(mf.name), pos, mf.groups, visible=mf.visible, turn=turn)
            manifest.materials.update(mesh_materials(assets.out / assets.mesh(mf.name)))
            if mf.visible and 'Phys_Floors' in mf.groups:
                add_underside(manifest, assets, mname, mf.name, pos, turn)

    for kind, pos, turn, sec, btag in elements + modules:
        n = manifest.number(kind)
        ename = f'{kind}_{n:02d}'
        manifest.add(ename, assets.mesh(kind), pos, [kind, f'Sector_{sec:02d}'], turn=turn)
        if btag is not None:
            bkind, bkey = btag
            if bkind == 'box':
                native_bindings['boxes'][bkey] = ename
            elif bkind == 'free_ball':
                native_bindings['free_balls'][bkey] = ename
            elif bkind == 'latch':
                native_bindings['latches'].setdefault(bkey, []).append(ename)

    manifest.materials.update(FLOOR_MATERIALS | {'Floor_Wood', 'Floor_Stopper_Wood'})
    manifest.materials.update(f'Floor_Trafo_{k}' for k in trafo_kinds_used)

    fall_meshes = write_fall_zones(manifest.objects, out_dir)
    for idx, mesh_name in enumerate(fall_meshes, start=1):
        manifest.add(f'Quader{idx:02d}', mesh_name, [0.0, 0.0, 0.0], ['DepthTestCubes'], visible=False)

    xs = [t.cx for t in board.tiles.values()] + [bx]
    zs = [t.cz for t in board.tiles.values()] + [bz]
    ys = [t.cy for t in board.tiles.values()] + [s[2] for s in solids]
    min_y = min(ys)
    if assets.has('SkyLayer'):
        manifest.add(
            'SkyLayer',
            assets.mesh('SkyLayer'),
            [(min(xs) + max(xs)) / 2.0, min_y - SKY_BELOW, (min(zs) + max(zs)) / 2.0],
            [],
            visible=False,
        )
        manifest.materials.add('SkyLayer')

    presets = load_materials()
    has_checkpoints = len(checkpoint_tiles) > 0
    mat_list = [m for m in presets if m['name'] in manifest.materials] + (
        [] if has_checkpoints else [FLAMES_TEXTURE]
    )
    sector_groups = [f'Sector_{i:02d}' for i in range(1, len(checkpoint_tiles) + 2)]
    all_groups = list(LEVEL_GROUPS) + sector_groups + used_kinds
    seen_g: set[str] = set()
    groups_json = []
    for g in all_groups:
        if g not in seen_g:
            seen_g.add(g)
            groups_json.append({'name': g})

    bad_shadow_refs = [
        obj['name']
        for obj in manifest.objects
        if 'Shadow' in obj.get('groups', []) and 'of' in obj.get('mesh', {})
    ]
    if bad_shadow_refs:
        raise RuntimeError(f'Shadow-group objects must never share CKMesh via mesh.of: {bad_shadow_refs}')

    manifest_doc = {
        'version': 1,
        'document': {'name': board.name, 'kind': 'objects'},
        'materials': mat_list,
        'groups': groups_json,
        'scenes': [{'name': board.name, 'objects': manifest.objects}],
    }
    (out_dir / 'manifest.json').write_text(json.dumps(manifest_doc, indent=2) + '\n', encoding='utf-8')

    semantics = derive_board_semantics(board, native_bindings=native_bindings)
    ballance_project.write_json(out_dir / 'gameplay_semantics.json', semantics)

    final_nmo = out_nmo.resolve() if out_nmo else (out_dir / 'Level_01.NMO')
    ballance_project.pack_release(
        out_dir,
        final_nmo,
        Nmo(str(nmo_bin)),
        compress=9,
        check=True,
        strict=False,
        block_codes=('shared_shadow_mesh', 'shadow_vertical_overlap', 'shadow_aabb_bleed'),
    )
    if final_nmo != (out_dir / 'Level_01.NMO'):
        shutil.copyfile(final_nmo, out_dir / 'Level_01.NMO')

    (out_dir / 'route_sectors.json').write_text(
        json.dumps(
            [{'sector': i, 'ball': board.start_ball} for i in range(1, len(checkpoint_tiles) + 2)],
            indent=2,
        )
        + '\n',
        encoding='utf-8',
    )
    return {
        'nmo': final_nmo,
        'out_dir': out_dir,
        'semantics': out_dir / 'gameplay_semantics.json',
        'tiles': {tid: (t.cx, t.cy, t.cz) for tid, t in board.tiles.items()},
        'balloon': (bx, gt.cy, bz),
        'size_bytes': final_nmo.stat().st_size,
        'solids_checked': len(solids),
        'checkpoints': len(checkpoint_tiles),
        'sectors': len(checkpoint_tiles) + 1,
    }


__all__ = [
    'BOX_SIZE',
    'BallKind',
    'ChuteSpec',
    'DECK_H',
    'DIR_VEC',
    'DirName',
    'FLOOR_D',
    'FreeBallSpec',
    'LINTEL_BOTTOM',
    'LINTEL_TOP',
    'LinkKind',
    'LinkSpec',
    'OPP_DIR',
    'PIT_DEPTH',
    'PIT_SLOT_LEN',
    'PIT_WELL_LEN',
    'PIT_WIDTH',
    'PushRule',
    'RoomBoard',
    'SolidBox',
    'SwitchSpec',
    'TILE',
    'TileNode',
    'WALL_GROUPS',
    'WALL_H',
    'WALL_T',
    'add_convex_quad_prism',
    'add_textured_box',
    'check_board_runways',
    'check_mesh_overlaps',
    'compile_board',
    'derive_board_semantics',
    'dir_name_of',
    'right_of',
    'turn_deg',
]
