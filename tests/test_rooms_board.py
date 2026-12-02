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
from ballance.rooms.board import (
    TILE,
    RoomBoard,
    compile_board,
    derive_board_semantics,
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


if __name__ == '__main__':
    unittest.main()
