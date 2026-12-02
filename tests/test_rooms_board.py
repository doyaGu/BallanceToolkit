"""Tests for unified multi-sector room-board compiler (ballance.rooms.board).

Verifies:
  1. Single-source-of-truth stopper flip changes BOTH `gameplay_semantics.json`
     and real IVP box passability under stable entity IDs.
  2. Multi-chunk stopper splitting binds each stopper entity_id strictly to its
     own native `A01_Stopper_NN` chunk.
  3. Safety invariants: anti-Z-fighting overlap rejection, missing checkpoint
     rejection, unsealed checkpoint end rejection, and rejected-candidate
     preservation of existing `.nmo` bytes.
"""

from __future__ import annotations

import csv
import hashlib
import json
import os
import shutil
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from ballance.core.nmo import Nmo
from ballance.core.obj import Mesh, read_obj
from ballance.rooms.board import (
    TILE,
    RoomBoard,
    compile_board,
    derive_board_semantics,
)
from ballance.rooms.primitives import (
    add_bordered_floor_box,
    add_bridge_corridor,
    add_sloped_corridor,
    add_textured_box,
)

REPO_ROOT = Path(__file__).resolve().parents[3]
DEFAULT_GAME = Path(os.environ.get('BALLANCE_GAME_DIR') or os.environ.get('BALLANCE_GAME', ''))
DEFAULT_ELEMENTS = Path(os.environ.get('BALLANCE_ELEMENTS_DIR', ''))


def _find_nmo() -> Path | None:
    for env_key in ('NMO', 'NMO_BIN', 'NMO_TEST_CLI'):
        val = os.environ.get(env_key)
        if val and Path(val).is_file():
            return Path(val)
    found = shutil.which('nmo')
    return Path(found) if found else None


def _sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _make_one_way_stopper_board(stopper_side: str) -> RoomBoard:
    """Build a minimal 2-sector board with one pushable crate on B flanked by A (west) and C (east)."""
    b = RoomBoard(f'BoardStopper_{stopper_side}', start_ball='Wood')
    b.set_sector(1)
    # START pad (Floor_Start opening = 7.39) -> A (-2.5) -> B (+5.0) -> C (+12.5) -> CP1 -> GOAL
    b.add_tile('START', -13.64, 0.0, 0.0, size=14.78, native_pad='Floor_Start')
    b.add_tile('A', -2.5, 0.0, 0.0, size=TILE)
    b.add_tile('B', 5.0, 0.0, 0.0, size=TILE)
    b.add_tile('C', 12.5, 0.0, 0.0, size=TILE)
    b.add_tile('CP1_IN', 18.75, 0.0, 0.0, size=5.0, top_mat='Floor_Top_Flat', no_walls=True)
    b.add_checkpoint('CP_1', 26.17, 0.0, 0.0, '+x', sector_before=1, sector_after=2)
    b.set_sector(2)
    b.add_tile('GOAL', 33.59, 0.0, 0.0, size=5.0, top_mat='Floor_Top_Flat', no_walls=True)

    b.set_start('START', '+x')
    b.set_goal('GOAL', '+x')
    b.connect('START', 'A', '+x', 'open', sector=1)
    b.connect('A', 'B', '+x', 'open', sector=1)
    b.connect('B', 'C', '+x', 'open', sector=1)
    b.connect('C', 'CP1_IN', '+x', 'open', sector=1)
    b.connect('CP1_IN', 'CP_1', '+x', 'open', sector=1)
    b.connect('CP_1', 'GOAL', '+x', 'open', sector=2)
    b.box_starts.append('B')
    b.tiles['B'].stopper_sides.add(stopper_side)  # type: ignore[arg-type]
    return b


def _push_box_east_in_ivp(nmo_exe: Path, game_dir: Path, nmo_file: Path) -> tuple[float, float]:
    """Drive the Wood ball east from START into the crate on B via headless IVP."""
    from ballance.verify import harness

    base = harness.ensure(Nmo(str(nmo_exe)))
    with tempfile.TemporaryDirectory(prefix='board-ivp-') as tmp:
        work = Path(tmp)
        shutil.copyfile(nmo_file, work / 'Level_01.NMO')
        steer_csv = work / 'steer.csv'
        phys_csv = work / 'physics.csv'
        waypoints = [(-2.5, 0.0), (5.0, 0.0), (12.5, 0.0)]
        steer_str = ';'.join(f'{x:g},{z:g}' for x, z in waypoints)
        env = {**os.environ, 'NMO_DATA_DIR': str(REPO_ROOT / 'data')}
        proc = subprocess.run(
            [
                str(nmo_exe),
                'behavior',
                'run',
                '--physics',
                'ivp',
                '--write',
                str(work),
                '--path',
                str(game_dir),
                '-n',
                '900',
                '--steer',
                f'{steer_str}@320',
                '--steer-object',
                'Ball_Wood,Ball_Stone,Ball_Paper',
                '--steer-log',
                str(steer_csv),
                '--physics-log',
                str(phys_csv),
                str(base),
            ],
            cwd=game_dir,
            env=env,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            check=False,
        )
        if proc.returncode != 0:
            raise RuntimeError(f'IVP run failed (rc={proc.returncode}):\n{proc.stdout[-1500:]}')

        max_ball_x = -999.0
        if steer_csv.is_file():
            with steer_csv.open(encoding='utf-8', newline='') as fh:
                for row in csv.DictReader(fh):
                    max_ball_x = max(max_ball_x, float(row['x']))
        max_box_x = -999.0
        if phys_csv.is_file():
            with phys_csv.open(encoding='utf-8', newline='') as fh:
                for row in csv.DictReader(fh):
                    if str(row.get('name', '')).startswith('P_Box'):
                        max_box_x = max(max_box_x, float(row['m12']))
    return max_ball_x, max_box_x


class RoomBoardSemanticsAndValidationTests(unittest.TestCase):
    def test_stopper_flip_flips_semantics_push_legality(self):
        b_blocked = _make_one_way_stopper_board('+x')
        b_open = _make_one_way_stopper_board('-x')

        sem_blocked = derive_board_semantics(b_blocked)
        sem_open = derive_board_semantics(b_open)

        def _has_push(entries: list[dict], pusher: str, frm: str, to: str) -> bool:
            return any(
                e['pusher_room'] == pusher and e['from_room'] == frm and e['to_room'] == to
                for e in entries
            )

        # Stopper on (B, +x): pushing B->C from A is BLOCKED, pushing B->A from C is LEGAL.
        self.assertFalse(_has_push(sem_blocked['box_pushes'], 'A', 'B', 'C'))
        self.assertTrue(_has_push(sem_blocked['blocked_box_pushes'], 'A', 'B', 'C'))
        self.assertTrue(_has_push(sem_blocked['box_pushes'], 'C', 'B', 'A'))

        # Stopper flipped to (B, -x): pushing B->C from A becomes LEGAL, pushing B->A from C becomes BLOCKED.
        self.assertTrue(_has_push(sem_open['box_pushes'], 'A', 'B', 'C'))
        self.assertFalse(_has_push(sem_open['blocked_box_pushes'], 'A', 'B', 'C'))
        self.assertFalse(_has_push(sem_open['box_pushes'], 'C', 'B', 'A'))
        self.assertTrue(_has_push(sem_open['blocked_box_pushes'], 'C', 'B', 'A'))

    def test_missing_checkpoint_and_unsealed_checkpoint_are_rejected(self):
        b = RoomBoard('NoCP')
        b.add_tile('S', 0.0, 0.0, 0.0, size=TILE)
        b.add_tile('G', TILE, 0.0, 0.0, size=TILE)
        b.connect('S', 'G', '+x', 'open')
        b.set_start('S', '+x')
        b.set_goal('G', '+x')
        with tempfile.TemporaryDirectory() as tmp:
            with self.assertRaisesRegex(ValueError, 'PC_Checkpoints >= 1'):
                compile_board(b, Path(tmp) / 'out', Path(tmp) / 'elem', Path('nmo'))

        b2 = RoomBoard('UnsealedCP')
        b2.add_tile('S', 0.0, 0.0, 0.0, size=TILE)
        b2.add_checkpoint('CP', 12.0, 0.0, 0.0, '+x', sector_before=1, sector_after=2)
        b2.add_tile('G', 24.0, 0.0, 0.0, size=TILE)
        b2.connect('S', 'CP', '+x', 'open')
        # Exit side of CP uses lintel instead of solid open stone road -> must fail!
        b2.connect('CP', 'G', '+x', 'lintel', sector=2)
        b2.set_start('S', '+x')
        b2.set_goal('G', '+x')
        with tempfile.TemporaryDirectory() as tmp:
            with self.assertRaisesRegex(ValueError, 'solid open stone roads on BOTH ends'):
                compile_board(b2, Path(tmp) / 'out', Path(tmp) / 'elem', Path('nmo'))

    def test_overlapping_tiles_rejected_for_z_fighting(self):
        b = RoomBoard('Overlap')
        b.add_tile('T1', 0.0, 0.0, 0.0, size=TILE)
        b.add_tile('T2', 2.0, 0.0, 0.0, size=TILE)
        b.add_checkpoint('CP', 20.0, 0.0, 0.0, '+x', sector_before=1, sector_after=2)
        b.set_start('T1', '+x')
        b.set_goal('T2', '+x')
        with tempfile.TemporaryDirectory() as tmp:
            with self.assertRaisesRegex(RuntimeError, 'Z-fighting'):
                compile_board(b, Path(tmp) / 'out', Path(tmp) / 'elem', Path('nmo'))

    def test_floor_corridor_and_wall_uv_alignment_matches_ballance_textures(self):
        # 1. X-running and Z-running corridors & ramps map Floor_Top_Flat u in [0, 1] ACROSS lane width.
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            fm_x, wm_x = Mesh(), Mesh()
            add_bridge_corridor(fm_x, wm_x, -39.08, 0.0, 1, 0, 5.0, 0.0, width=5.0, walls=True)
            fm_x.write(root / 'fx.obj')
            wm_x.write(root / 'wx.obj')
            top_x = [t for t in read_obj(root / 'fx.obj') if t.material == 'Floor_Top_Flat']
            self.assertEqual(len(top_x), 2)
            for tri in top_x:
                us = [uv[0] for uv in (tri.uvs or ())]
                self.assertTrue(all(u in (0.0, 1.0) for u in us), f'X corridor u must span [0,1]: {us}')
                for pt, uv in zip(tri.points, tri.uvs or ()):
                    expected_u = 0.0 if pt[2] < 0.0 else 1.0
                    self.assertAlmostEqual(uv[0], expected_u, places=5)
            # Wall tops use Floor_Top_Boderless (never misaligned Floor_Top_Flat speckles).
            wall_top_mats = {
                t.material for t in read_obj(root / 'wx.obj') if t.normals and t.normals[0][1] > 0.9
            }
            self.assertEqual(wall_top_mats, {'Floor_Top_Boderless'})

            # Sloped Z-running ramp off the 5u grid (x in [32.5, 37.5]) must map u in [0, 1], NOT [6.5, 7.5]!
            fm_z, wm_z = Mesh(), Mesh()
            add_sloped_corridor(fm_z, wm_z, 35.0, -79.39, 0, -1, 8.0, -2.5, -4.5, width=5.0, walls=True)
            fm_z.write(root / 'fz.obj')
            top_z = [t for t in read_obj(root / 'fz.obj') if t.material == 'Floor_Top_Flat']
            self.assertEqual(len(top_z), 2)
            for tri in top_z:
                us = [uv[0] for uv in (tri.uvs or ())]
                self.assertEqual(set(round(u, 5) for u in us), {0.0, 1.0})

            # 2. Bordered room floors MUST stay zero-subdivision (EXACTLY 2 top triangles per tile)
            #    so IVP AddConcaveSurface never gets extra internal floor edges that snag sliding P_Box crates.
            # 2a. All 4 adjacent-corner orientations MUST emit the EXACT same two triangles
            #     and vertex order as `add_textured_box` so IVP `AddConcaveSurface` ledges are
            #     100% bit-identical to unbordered floors (zero box-snag regressions).
            ref_m = Mesh()
            add_textured_box(ref_m, 0.0, 7.5, -5.0, 0.0, 0.0, 7.5)
            ref_m.write(root / 'room_ref.obj')
            ref_top_pts = [
                [tuple(round(c, 4) for c in p) for p in t.points]
                for t in read_obj(root / 'room_ref.obj')
                if t.normals and t.normals[0][1] > 0.9
            ]
            for sides in ({'-x', '-z'}, {'+x', '+z'}, {'-x', '+z'}, {'+x', '-z'}):
                bm = Mesh()
                add_bordered_floor_box(
                    bm, 0.0, 7.5, -5.0, 0.0, 0.0, 7.5, sides, wall_insets={s: 0.5 for s in sides}
                )
                obj_p = root / f'room_corner_{"".join(sorted(sides))}.obj'
                bm.write(obj_p)
                corner_top = [
                    t for t in read_obj(obj_p) if t.normals and t.normals[0][1] > 0.9
                ]
                self.assertEqual(len(corner_top), 2)
                self.assertEqual({t.material for t in corner_top}, {'Floor_Top_Border'})
                got_top_pts = [
                    [tuple(round(c, 4) for c in p) for p in t.points] for t in corner_top
                ]
                self.assertEqual(got_top_pts, ref_top_pts)
                for tri in corner_top:
                    for uv in tri.uvs or ():
                        self.assertLessEqual(uv[0], 0.98 + 1e-6)
                        self.assertGreaterEqual(uv[0], -0.15)

            # 2b. 2-opposite-side corridor tile: single quad Floor_Top_Flat with u=0/1 at visible walls.
            cm = Mesh()
            add_bordered_floor_box(
                cm, 0.0, 7.5, -5.0, 0.0, 0.0, 7.5, {'-x', '+x'}, wall_insets={'-x': 0.5, '+x': 0.5}
            )
            cm.write(root / 'room_corr.obj')
            corr_top = [
                t for t in read_obj(root / 'room_corr.obj') if t.normals and t.normals[0][1] > 0.9
            ]
            self.assertEqual(len(corr_top), 2)
            self.assertEqual({t.material for t in corr_top}, {'Floor_Top_Flat'})

            # 3. Tall Floor_Side wall (> 5u) stays 1 single quad per side (8 side tris total, zero mid-wall
            #    IVP ledge seams) and clamps u in [0, 0.99] so the brick cornice never wraps mid-wall.
            tm = Mesh()
            add_textured_box(tm, 0.0, 5.0, -12.0, 0.0, 0.0, 5.0, 'Floor_Top_Boderless', 'Floor_Side')
            tm.write(root / 'tall.obj')
            side_tris = [
                t
                for t in read_obj(root / 'tall.obj')
                if t.material == 'Floor_Side' and t.normals and abs(t.normals[0][1]) < 0.1
            ]
            self.assertEqual(len(side_tris), 8)
            for tri in side_tris:
                for uv in tri.uvs or ():
                    self.assertGreaterEqual(uv[0], -1e-6)
                    self.assertLessEqual(uv[0], 0.99 + 1e-6)


class RoomBoardLiveCompileAndIvpTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.nmo = _find_nmo()
        cls.elements = DEFAULT_ELEMENTS if DEFAULT_ELEMENTS.is_dir() else None
        cls.game = DEFAULT_GAME if DEFAULT_GAME.is_dir() else None
        if cls.nmo is None or cls.elements is None:
            raise unittest.SkipTest('requires NMO CLI and BALLANCE_ELEMENTS_DIR')

    def test_split_stopper_chunks_bind_each_stopper_to_exact_native_object(self):
        b = _make_one_way_stopper_board('+x')
        b.tiles['A'].stopper_sides.add('+z')
        with tempfile.TemporaryDirectory() as tmp:
            out_dir = Path(tmp) / 'split_board'
            res = compile_board(
                b,
                out_dir,
                self.elements,
                self.nmo,
                max_mesh_vertices=30,
            )
            self.assertTrue(res['nmo'].is_file())
            sem = json.loads(res['semantics'].read_text(encoding='utf-8'))
            by_id = {s['entity_id']: s['native_objects'] for s in sem['stoppers']}
            self.assertEqual(
                set(by_id.keys()),
                {'board/stopper/A/+z', 'board/stopper/B/+x'},
            )
            # Each stopper box has 24 vertices -> max_mesh_vertices=30 forces 2 distinct chunks!
            self.assertEqual(len(by_id['board/stopper/A/+z']), 1)
            self.assertEqual(len(by_id['board/stopper/B/+x']), 1)
            self.assertNotEqual(by_id['board/stopper/A/+z'], by_id['board/stopper/B/+x'])
            self.assertEqual(
                set(by_id['board/stopper/A/+z'] + by_id['board/stopper/B/+x']),
                {'A01_Stopper_01', 'A01_Stopper_02'},
            )

    def test_rejected_candidate_preserves_existing_nmo_sha256(self):
        b = _make_one_way_stopper_board('-x')
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            target_nmo = root / 'Published.nmo'
            compile_board(b, root / 'ok', self.elements, self.nmo, out_nmo=target_nmo)
            orig_sha = _sha256(target_nmo)

            # Corrupt board so compile_board fails before touching target_nmo
            b_bad = _make_one_way_stopper_board('-x')
            b_bad.checkpoints.clear()
            b_bad.tiles.pop('CP_1')
            with self.assertRaises(Exception):
                compile_board(b_bad, root / 'bad', self.elements, self.nmo, out_nmo=target_nmo)
            self.assertEqual(_sha256(target_nmo), orig_sha)

    def test_stopper_flip_changes_both_semantics_and_live_ivp_box_passage(self):
        if self.game is None:
            self.skipTest('requires BALLANCE_GAME for live IVP check')
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            b_blocked = _make_one_way_stopper_board('+x')
            b_open = _make_one_way_stopper_board('-x')

            res_blocked = compile_board(b_blocked, root / 'blocked', self.elements, self.nmo)
            res_open = compile_board(b_open, root / 'open', self.elements, self.nmo)

            sem_blocked = json.loads(res_blocked['semantics'].read_text(encoding='utf-8'))
            sem_open = json.loads(res_open['semantics'].read_text(encoding='utf-8'))

            self.assertFalse(
                any(
                    p['pusher_room'] == 'A' and p['from_room'] == 'B' and p['to_room'] == 'C'
                    for p in sem_blocked['box_pushes']
                )
            )
            self.assertTrue(
                any(
                    p['pusher_room'] == 'A' and p['from_room'] == 'B' and p['to_room'] == 'C'
                    for p in sem_open['box_pushes']
                )
            )

            _, box_x_blocked = _push_box_east_in_ivp(self.nmo, self.game, res_blocked['nmo'])
            _, box_x_open = _push_box_east_in_ivp(self.nmo, self.game, res_open['nmo'])

            # B spans x=[1.25, 8.75] (center 5.0); C spans x=[8.75, 16.25] (center 12.5).
            # With stopper at (B, +x) (x=8.45..8.75), P_Box (half-width 2.5) cannot pass x~6.1;
            # flipping stopper to (B, -x) lets Wood ball pass through stopper and shove P_Box into C!
            self.assertLess(
                box_x_blocked,
                7.0,
                f'expected stopper on (B,+x) to block P_Box inside B, got box_x={box_x_blocked:.2f}',
            )
            self.assertGreater(
                box_x_open,
                9.5,
                f'expected flipped stopper on (B,-x) to allow P_Box into C, got box_x={box_x_open:.2f}',
            )

    def test_empty_box_pit_triggers_ball_off_instead_of_softlocking(self):
        if self.game is None:
            self.skipTest('requires BALLANCE_GAME for live IVP check')
        from ballance.verify import harness

        b = RoomBoard('EmptyPitDeath', start_ball='Wood')
        b.set_sector(1)
        b.add_tile('START', -13.64, 0.0, 0.0, size=14.78, native_pad='Floor_Start')
        b.add_tile('A', -2.5, 0.0, 0.0, size=TILE, guide_width=6.2)
        b.add_tile('B', -2.5 + TILE + 6.8, 0.0, 0.0, size=TILE, guide_width=6.2)
        bx = -2.5 + TILE + 6.8
        b.add_tile('CP1_IN', bx + TILE / 2.0 + 2.5, 0.0, 0.0, size=5.0, top_mat='Floor_Top_Flat', no_walls=True)
        b.add_checkpoint('CP_1', bx + TILE / 2.0 + 5.0 + 4.92, 0.0, 0.0, '+x', sector_before=1, sector_after=2)
        b.set_sector(2)
        b.add_tile('GOAL', bx + TILE / 2.0 + 5.0 + 9.84 + 2.5, 0.0, 0.0, size=5.0, top_mat='Floor_Top_Flat', no_walls=True)
        b.set_start('START', '+x')
        b.set_goal('GOAL', '+x')
        b.connect('START', 'A', '+x', 'open', sector=1)
        b.connect('A', 'B', '+x', 'box_pit', pit_id='PIT_TEST', pit_capacity=2, sector=1)
        b.connect('B', 'CP1_IN', '+x', 'open', sector=1)
        b.connect('CP1_IN', 'CP_1', '+x', 'open', sector=1)
        b.connect('CP_1', 'GOAL', '+x', 'open', sector=2)

        with tempfile.TemporaryDirectory(prefix='board-pit-death-') as tmp:
            root = Path(tmp)
            res = compile_board(b, root / 'out', self.elements, self.nmo)
            dz = json.loads((root / 'out' / 'death_zones.json').read_text(encoding='utf-8'))
            # Must contain an internal pit kill box spanning y in [-10.58, -2.25] inside PIT_TEST.
            pit_boxes = [
                box for box in dz['boxes'] if abs(box[3] - (-2.25)) < 1e-4 and box[2] <= -10.0
            ]
            self.assertEqual(len(pit_boxes), 1, f'expected 1 internal pit kill box in {dz["boxes"]}')

            base = harness.ensure(Nmo(str(self.nmo)))
            work = root / 'run'
            work.mkdir()
            shutil.copyfile(res['nmo'], work / 'Level_01.NMO')
            env = {**os.environ, 'NMO_DATA_DIR': str(REPO_ROOT / 'data')}
            proc = subprocess.run(
                [
                    str(self.nmo),
                    'behavior',
                    'run',
                    '--physics',
                    'ivp',
                    '--write',
                    str(work),
                    '--path',
                    str(self.game),
                    '-n',
                    '1100',
                    '--steer',
                    f'-2.5,0;{bx:g},0@320',
                    '--steer-object',
                    'Ball_Wood',
                    str(base),
                ],
                cwd=self.game,
                env=env,
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                text=True,
                check=False,
            )
            self.assertEqual(proc.returncode, 0, proc.stdout[-1500:])
            self.assertIn(
                'sends "Ball Off"',
                proc.stdout,
                'falling into an empty box_pit must trigger Ball Off respawn instead of softlocking alive',
            )


if __name__ == '__main__':
    unittest.main()
