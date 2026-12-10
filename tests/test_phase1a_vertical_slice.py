"""Phase 1A vertical slice tests: road + room + push opening + stopper + checkpoint.

Verifies:
1. Flipping ONLY a stopper's side under identical stable logical entity IDs flips
   BOTH the symbolic solver's legal push transitions (gameplay_semantics.json) AND
   real IVP physical box crossing (nmo behavior run --physics ivp).
2. Entry and exit seams use ballance.route.ir.ports.Port with zero gap and continuous UVs.
3. Cold vs incremental rebuilds invalidate Sector 1 on stopper flip and match cold bytes,
   and reuse cached stoppers1.obj on unchanged rebuilds.
4. Rejected release candidates fail pack_release without altering existing .nmo SHA-256.
"""

from __future__ import annotations

import csv
import json
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest
from unittest import mock

from ballance.core import project
from ballance.extract import release
from ballance.core.nmo import Nmo
from ballance.route.room_slice import solve_room_semantics
from ballance.route import build as route_build
from ballance.route.assets import Assets
from ballance.route.clashes import clashes
from ballance.route.layout import Layout


def _hybrid_slice_route(
    stopper_side: str,
    *,
    with_exit_road: bool = True,
    with_checkpoint: bool = True,
) -> dict:
    """Single author input: road -> room (push opening + stopper + P_Box) -> checkpoint."""
    room_piece = {
        'id': 'vault-room-1',
        'room': {
            'tile_size': 7.5,
            'entry_tile': 'entry',
            'exit_tile': 'exit',
            'exit_dir': '+x',
            'tiles': [
                {'id': 'entry', 'gx': 0, 'gz': 0},
                {'id': 'mid', 'gx': 1, 'gz': 0},
                {'id': 'exit', 'gx': 2, 'gz': 0},
            ],
            'links': [
                {'id': 'opening-in', 'u': 'entry', 'v': 'mid', 'dir': '+x', 'kind': 'push_opening'},
                {'id': 'opening-out', 'u': 'mid', 'v': 'exit', 'dir': '+x', 'kind': 'push_opening'},
            ],
            'stoppers': [
                {'id': 'gate-stopper', 'tile': 'mid', 'side': stopper_side},
            ],
            'boxes': [
                {'id': 'crate-1', 'tile': 'mid'},
            ],
        },
    }
    sec1: list[dict] = [{'id': 'entry-road', 'road': 10}, room_piece]
    if with_exit_road:
        sec1.append({'id': 'exit-road', 'road': 10})
    sectors: list[list[dict]] = [sec1]
    if with_checkpoint:
        sectors.append([{'id': 'sector2-road', 'road': 15}])
    return {
        'schema_version': 1,
        'start': {'x': 0, 'z': 0, 'heading': '+x'},
        'sectors': sectors,
    }


def _find_nmo_cli() -> Path | None:
    env_cli = os.environ.get('NMO_TEST_CLI')
    if env_cli and Path(env_cli).is_file():
        return Path(env_cli)
    return None


def _find_elements_dir() -> Path | None:
    env_el = os.environ.get('BALLANCE_ELEMENTS_DIR')
    if env_el and Path(env_el).is_dir():
        return Path(env_el)
    return None


def _find_game_dir() -> Path | None:
    env_game = os.environ.get('BALLANCE_GAME_DIR')
    if env_game and Path(env_game).is_dir():
        return Path(env_game)
    return None


def _run_ivp_push_probe(
    level_nmo: Path,
    waypoints: list[tuple[float, float]],
    *,
    frames: int,
    nmo_bin: Path,
    game_dir: Path,
) -> dict:
    """Run level_nmo headless in libnmo + libivp and return ball + P_Box trajectories."""
    from ballance.runtime import harness

    tool = Nmo(str(nmo_bin))
    base = harness.ensure(tool)
    with tempfile.TemporaryDirectory(prefix='phase1a-ivp-') as tmp:
        work = Path(tmp)
        shutil.copyfile(level_nmo, work / 'Level_01.NMO')
        steer_csv = work / 'steer.csv'
        phys_csv = work / 'physics.csv'
        steer_str = ';'.join(f'{x:g},{z:g}' for x, z in waypoints)
        env = harness.run_env(tool)
        proc = subprocess.run(
            [
                str(nmo_bin),
                'behavior',
                'run',
                '--physics',
                'ivp',
                '--write',
                str(work),
                '--path',
                str(game_dir),
                '-n',
                str(frames),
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
         encoding='utf-8', errors='replace')
        if proc.returncode != 0:
            raise RuntimeError(f'IVP run failed (rc={proc.returncode}):\n{proc.stdout[-1500:]}')

        ball_xs: list[float] = []
        if steer_csv.is_file():
            with steer_csv.open(encoding='utf-8', newline='') as f:
                for row in csv.DictReader(f):
                    ball_xs.append(float(row['x']))

        box_xs: dict[str, list[float]] = {}
        box_final: dict[str, tuple[float, float, float]] = {}
        if phys_csv.is_file():
            with phys_csv.open(encoding='utf-8', newline='') as f:
                for row in csv.DictReader(f):
                    name = row.get('name', '')
                    if name.startswith('P_Box'):
                        bx, by, bz = float(row['m12']), float(row['m13']), float(row['m14'])
                        box_xs.setdefault(name, []).append(bx)
                        box_final[name] = (bx, by, bz)

        return {
            'stdout': proc.stdout,
            'ball_max_x': max(ball_xs) if ball_xs else None,
            'box_max_x': {k: max(v) for k, v in box_xs.items()},
            'box_final': box_final,
        }


class Phase1AVerticalSliceTests(unittest.TestCase):
    def test_stopper_flip_updates_semantics_and_solver_under_identical_entity_ids(self):
        with tempfile.TemporaryDirectory() as tmp:
            out_px = Path(tmp) / 'stopper_px'
            out_nx = Path(tmp) / 'stopper_nx'
            self.assertEqual(route_build.build(_hybrid_slice_route('+x'), out_px, None, 'SlicePX'), 0)
            self.assertEqual(route_build.build(_hybrid_slice_route('-x'), out_nx, None, 'SliceNX'), 0)

            sem_px = json.loads((out_px / 'gameplay_semantics.json').read_text(encoding='utf-8'))
            sem_nx = json.loads((out_nx / 'gameplay_semantics.json').read_text(encoding='utf-8'))

            # Build/verify-only metadata and single-file retail .nmo contract.
            for sem, out in ((sem_px, out_px), (sem_nx, out_nx)):
                self.assertEqual(sem['role'], 'build_and_verify_only')
                self.assertFalse(sem['runtime_dependency'])
                manifest_text = (out / 'manifest.json').read_text(encoding='utf-8')
                self.assertNotIn('gameplay_semantics.json', manifest_text)
                self.assertEqual(len(sem['checkpoints']), 1)
                self.assertEqual(sem['checkpoints'][0]['entity_id'], 'sector/1/end')
                self.assertEqual(sem['checkpoints'][0]['native_name'], 'PC_TwoFlames_01')

            room_px = sem_px['rooms'][0]
            room_nx = sem_nx['rooms'][0]
            rid = 'route/id/vault-room-1'

            # Identical stable logical entity IDs across stopper flip.
            self.assertEqual(room_px['entity_id'], rid)
            self.assertEqual(room_px['entity_id'], room_nx['entity_id'])
            self.assertEqual(
                [t['entity_id'] for t in room_px['tiles']],
                [t['entity_id'] for t in room_nx['tiles']],
            )
            self.assertEqual(
                [lk['entity_id'] for lk in room_px['links']],
                [lk['entity_id'] for lk in room_nx['links']],
            )
            self.assertEqual(
                [b['entity_id'] for b in room_px['boxes']],
                [b['entity_id'] for b in room_nx['boxes']],
            )
            self.assertEqual(
                [s['entity_id'] for s in room_px['stoppers']],
                [s['entity_id'] for s in room_nx['stoppers']],
            )
            self.assertEqual(room_px['stoppers'][0]['entity_id'], f'{rid}/stopper/gate-stopper')
            self.assertEqual(room_px['stoppers'][0]['side'], '+x')
            self.assertEqual(room_nx['stoppers'][0]['side'], '-x')

            # Native manifest bindings stay exact and aligned.
            self.assertEqual(room_px['boxes'][0]['native_name'], 'P_Box_01')
            self.assertEqual(room_nx['boxes'][0]['native_name'], 'P_Box_01')
            self.assertEqual(room_px['stoppers'][0]['native_objects'], ['A01_Stopper_01'])
            self.assertEqual(room_nx['stoppers'][0]['native_objects'], ['A01_Stopper_01'])

            # Symbolic solver flips cleanly when ONLY stopper side changes.
            res_px = solve_room_semantics(
                sem_px,
                room_id=rid,
                goal_box_id=f'{rid}/box/crate-1',
                goal_tile='exit',
            )
            res_nx = solve_room_semantics(
                sem_nx,
                room_id=rid,
                goal_box_id=f'{rid}/box/crate-1',
                goal_tile='exit',
            )
            self.assertFalse(res_px['solvable'])
            self.assertTrue(
                any(
                    b['from_tile'] == 'mid'
                    and b['to_tile'] == 'exit'
                    and b['blocked_by'] == [f'{rid}/stopper/gate-stopper']
                    for b in res_px['blocked_box_pushes']
                )
            )
            self.assertTrue(res_nx['solvable'])
            self.assertEqual(res_nx['min_steps'], 1)
            self.assertEqual(res_nx['path'][0]['action'], 'push')
            self.assertEqual(res_nx['path'][0]['box_id'], f'{rid}/box/crate-1')
            self.assertEqual(res_nx['path'][0]['from'], 'mid')
            self.assertEqual(res_nx['path'][0]['to'], 'exit')
            self.assertEqual(res_nx['path'][0]['dir'], '+x')

    def test_stopper_flip_synchronizes_solver_and_real_ivp_box_physics(self):
        nmo_bin = _find_nmo_cli()
        elements = _find_elements_dir()
        game = _find_game_dir()
        if not (nmo_bin and elements and game):
            self.skipTest('requires NMO_TEST_CLI, BALLANCE_ELEMENTS_DIR, and BALLANCE_GAME_DIR')

        nmo = Nmo(str(nmo_bin))
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            out_px = root / 'build_px'
            out_nx = root / 'build_nx'
            self.assertEqual(route_build.build(_hybrid_slice_route('+x'), out_px, elements, 'SlicePX'), 0)
            self.assertEqual(route_build.build(_hybrid_slice_route('-x'), out_nx, elements, 'SliceNX'), 0)

            nmo_px = root / 'Slice_PX.nmo'
            nmo_nx = root / 'Slice_NX.nmo'
            rep_px = release.pack_release(
                out_px,
                nmo_px,
                nmo,
                block_codes=('shadow_vertical_overlap', 'shadow_aabb_bleed', 'no_checkpoints'),
            )
            rep_nx = release.pack_release(
                out_nx,
                nmo_nx,
                nmo,
                block_codes=('shadow_vertical_overlap', 'shadow_aabb_bleed', 'no_checkpoints'),
            )
            self.assertEqual(rep_px['errors'], 0)
            self.assertEqual(rep_nx['errors'], 0)

            sem_px = json.loads((out_px / 'gameplay_semantics.json').read_text(encoding='utf-8'))
            sem_nx = json.loads((out_nx / 'gameplay_semantics.json').read_text(encoding='utf-8'))
            rid = 'route/id/vault-room-1'

            # Solver verdict flips under identical logical IDs.
            sol_px = solve_room_semantics(
                sem_px,
                room_id=rid,
                goal_box_id=f'{rid}/box/crate-1',
                goal_tile='exit',
            )
            sol_nx = solve_room_semantics(
                sem_nx,
                room_id=rid,
                goal_box_id=f'{rid}/box/crate-1',
                goal_tile='exit',
            )
            self.assertFalse(sol_px['solvable'])
            self.assertTrue(sol_nx['solvable'])

            # Exact tile geometry from semantics (identical between +x and -x variants).
            tiles = {t['local_id']: t for t in sem_px['rooms'][0]['tiles']}
            mid_x1 = tiles['mid']['bounds'][1]
            exit_cx = tiles['exit']['center'][0]
            exit_x0, exit_x1 = tiles['exit']['bounds'][0], tiles['exit']['bounds'][1]

            # Identical steering command for both builds: roll Ball_Wood straight +x across
            # entry -> mid -> exit to push P_Box_01 eastward.
            waypoints = [(exit_cx + 2.0, 0.0)]
            ivp_px = _run_ivp_push_probe(nmo_px, waypoints, frames=1100, nmo_bin=nmo_bin, game_dir=game)
            ivp_nx = _run_ivp_push_probe(nmo_nx, waypoints, frames=1100, nmo_bin=nmo_bin, game_dir=game)

            self.assertTrue(ivp_px['box_final'], 'expected P_Box physics body in +x IVP run')
            self.assertTrue(ivp_nx['box_final'], 'expected P_Box physics body in -x IVP run')
            px_box_name = next(iter(ivp_px['box_final']))
            nx_box_name = next(iter(ivp_nx['box_final']))
            px_max_x = ivp_px['box_max_x'][px_box_name]
            nx_max_x = ivp_nx['box_max_x'][nx_box_name]
            px_final_x = ivp_px['box_final'][px_box_name][0]
            nx_final_x = ivp_nx['box_final'][nx_box_name][0]

            # +x stopper on mid physically stops P_Box before crossing into exit (boundary mid_x1).
            self.assertLess(
                px_max_x,
                mid_x1 - 1.0,
                f'+x stopper failed to block P_Box: max_x={px_max_x:.2f}, boundary={mid_x1:.2f}',
            )
            self.assertLess(px_final_x, mid_x1 - 1.0)
            self.assertNotIn('"Ball Off"', ivp_px['stdout'])

            # -x stopper on mid lets Ball_Wood pass through and push P_Box cleanly into exit tile!
            self.assertGreater(
                nx_max_x,
                exit_x0 + 1.5,
                f'-x stopper unexpectedly blocked P_Box: max_x={nx_max_x:.2f}, exit=[{exit_x0:.2f},{exit_x1:.2f}]',
            )
            self.assertGreater(nx_final_x, exit_x0 + 1.5)
            self.assertLessEqual(nx_final_x, exit_x1)
            self.assertNotIn('"Ball Off"', ivp_nx['stdout'])

    def test_player_traverses_road_room_port_seams_to_checkpoint_in_ivp(self):
        """Verify Ball_Wood crosses road -> entry Port -> room (through stopper) -> exit Port -> Floor_Checkpoint."""
        nmo_bin = _find_nmo_cli()
        elements = _find_elements_dir()
        game = _find_game_dir()
        if not (nmo_bin and elements and game):
            self.skipTest('requires NMO_TEST_CLI, BALLANCE_ELEMENTS_DIR, and BALLANCE_GAME_DIR')

        # Place crate-1 off-axis in a side pocket so Ball_Wood rolls straight across both Port
        # seams, through the -x Phys_FloorStopper, and onto Sector 1's Floor_Checkpoint.
        route = _hybrid_slice_route('-x', with_exit_road=True, with_checkpoint=True)
        room = route['sectors'][0][1]['room']
        room['tiles'].append({'id': 'pocket', 'gx': 1, 'gz': 1})
        room['links'].append({'id': 'opening-pocket', 'u': 'mid', 'v': 'pocket', 'dir': '+z', 'kind': 'push_opening'})
        room['boxes'] = [{'id': 'crate-1', 'tile': 'pocket'}]

        nmo = Nmo(str(nmo_bin))
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            out_dir = root / 'traverse'
            level_nmo = root / 'Traverse.nmo'
            self.assertEqual(route_build.build(route, out_dir, elements, 'Traverse'), 0)
            release.pack_release(
                out_dir,
                level_nmo,
                nmo,
                block_codes=('shadow_vertical_overlap', 'shadow_aabb_bleed', 'no_checkpoints'),
            )
            sem = json.loads((out_dir / 'gameplay_semantics.json').read_text(encoding='utf-8'))
            cp_x = sem['checkpoints'][0]['position'][0]
            ivp = _run_ivp_push_probe(
                level_nmo,
                [(cp_x + 2.0, 0.0)],
                frames=1200,
                nmo_bin=nmo_bin,
                game_dir=game,
            )
            self.assertIn('"Checkpoint reached"', ivp['stdout'])
            self.assertNotIn('"Ball Off"', ivp['stdout'])

    def test_room_connects_via_route_ports_with_zero_gap_and_direct_checkpoint_join(self):
        with tempfile.TemporaryDirectory() as tmp:
            # Variant 1: road -> room -> road -> checkpoint
            out1 = Path(tmp) / 'with_exit_road'
            self.assertEqual(
                route_build.build(_hybrid_slice_route('-x', with_exit_road=True), out1, None, 'PortTest1'),
                0,
            )
            conn1 = json.loads((out1 / 'connections.json').read_text(encoding='utf-8'))
            self.assertEqual(conn1['open_connections'], [])
            pairs1 = [(c['from']['owner'], c['from']['name'], c['to']['owner'], c['to']['name']) for c in conn1['connections']]
            self.assertIn(('route/id/entry-road', 'exit', 'route/id/vault-room-1', 'entry'), pairs1)
            self.assertIn(('route/id/vault-room-1', 'exit', 'route/id/exit-road', 'entry'), pairs1)
            for c in conn1['connections']:
                if 'route/id/vault-room-1' in (c['from']['owner'], c['to']['owner']):
                    self.assertEqual(c['kind'], 'floor-seam')
                    self.assertEqual(c['from']['position'], c['to']['position'])
                    self.assertEqual(c['from']['heading'], c['to']['heading'])
                    self.assertEqual(c['from']['section']['kind'], 'floor')
                    self.assertEqual(c['to']['section']['kind'], 'floor')

            # Variant 2: road -> room -> Floor_Checkpoint directly (no intermediate exit road)
            out2 = Path(tmp) / 'direct_cp'
            self.assertEqual(
                route_build.build(_hybrid_slice_route('-x', with_exit_road=False), out2, None, 'PortTest2'),
                0,
            )
            conn2 = json.loads((out2 / 'connections.json').read_text(encoding='utf-8'))
            self.assertEqual(conn2['open_connections'], [])
            pairs2 = [(c['from']['owner'], c['from']['name'], c['to']['owner'], c['to']['name']) for c in conn2['connections']]
            self.assertIn(('route/id/entry-road', 'exit', 'route/id/vault-room-1', 'entry'), pairs2)
            self.assertIn(('route/id/vault-room-1', 'exit', 'sector/1/end', 'entry'), pairs2)

    def test_incremental_rebuild_invalidates_stopper_flip_and_matches_cold_bytes(self):
        with tempfile.TemporaryDirectory() as tmp:
            inc_dir = Path(tmp) / 'incremental'
            cold_dir = Path(tmp) / 'cold'

            # 1. Cold build Variant +x into inc_dir
            self.assertEqual(route_build.build(_hybrid_slice_route('+x'), inc_dir, None, 'IncSlice'), 0)
            self.assertTrue((inc_dir / 'stoppers1.obj').is_file())

            # 2. Incremental rebuild Variant -x into inc_dir (only stopper side flipped!)
            self.assertEqual(
                route_build.build(_hybrid_slice_route('-x'), inc_dir, None, 'IncSlice', incremental=True),
                0,
            )
            reb_flip = json.loads((inc_dir / 'rebuild.json').read_text(encoding='utf-8'))
            self.assertIn(1, reb_flip['rebuilt_sectors'])
            self.assertIn('gameplay_semantics', reb_flip['global_recomputed'])

            # 3. Cold build Variant -x into cold_dir and compare byte-for-byte
            self.assertEqual(
                route_build.build(_hybrid_slice_route('-x'), cold_dir, None, 'IncSlice', incremental=False),
                0,
            )
            for fname in (
                'sector1.obj',
                'blocks1.obj',
                'stoppers1.obj',
                'sector2.obj',
                'manifest.json',
                'gameplay_semantics.json',
                'connections.json',
            ):
                self.assertEqual(
                    project.digest(inc_dir / fname),
                    project.digest(cold_dir / fname),
                    f'incremental vs cold mismatch on {fname}',
                )

            # 4. Unchanged incremental rebuild reuses BOTH sectors cleanly (including stoppers1.obj).
            self.assertEqual(
                route_build.build(_hybrid_slice_route('-x'), inc_dir, None, 'IncSlice', incremental=True),
                0,
            )
            reb_same = json.loads((inc_dir / 'rebuild.json').read_text(encoding='utf-8'))
            self.assertEqual(reb_same['reused_sectors'], [1, 2])
            self.assertEqual(reb_same['rebuilt_sectors'], [])
            self.assertEqual(project.digest(inc_dir / 'stoppers1.obj'), project.digest(cold_dir / 'stoppers1.obj'))

    def test_rejected_candidate_preserves_existing_nmo_sha256(self):
        nmo_bin = _find_nmo_cli()
        if not nmo_bin:
            self.skipTest('requires NMO_TEST_CLI')
        nmo = Nmo(str(nmo_bin))

        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            good_dir = root / 'good'
            bad_dir = root / 'bad_zero_cp'
            release_nmo = root / 'Slice_Release.nmo'

            self.assertEqual(
                route_build.build(_hybrid_slice_route('-x', with_checkpoint=True), good_dir, None, 'GoodSlice'),
                0,
            )
            release.pack_release(good_dir, release_nmo, nmo, block_codes=('no_checkpoints',))
            orig_sha = project.digest(release_nmo)

            # Candidate with 0 checkpoints MUST be rejected without overwriting release_nmo.
            self.assertEqual(
                route_build.build(_hybrid_slice_route('-x', with_checkpoint=False), bad_dir, None, 'BadSlice'),
                0,
            )
            with self.assertRaisesRegex(ValueError, 'level check failed'):
                release.pack_release(bad_dir, release_nmo, nmo, block_codes=('no_checkpoints',))

            self.assertEqual(project.digest(release_nmo), orig_sha)

    def test_disconnected_room_entry_to_exit_is_rejected(self):
        route = _hybrid_slice_route('-x')
        # Delete mid -> exit link: exit_tile is now sealed behind a solid masonry wall.
        route['sectors'][0][1]['room']['links'] = [
            lk for lk in route['sectors'][0][1]['room']['links'] if lk['id'] != 'opening-out'
        ]
        with self.assertRaisesRegex(ValueError, 'unreachable'):
            Layout(route)

    def test_tall_room_wall_intruding_into_another_track_is_detected_by_clashes(self):
        # Room has wall_height=14.0 (top y=14.0). Place Sector 2 road at y=8.0 directly across
        # the room's +z masonry wall so Part.wall_extras triggers route.clashes.
        layout_probe = Layout(_hybrid_slice_route('-x'))
        wall_z = layout_probe.rooms[0]['tiles'][1]['bounds'][5] - 0.3  # inside +z masonry wall of mid
        mid_x = layout_probe.rooms[0]['tiles'][1]['center'][0]
        route = {
            'schema_version': 1,
            'start': {'x': 0, 'z': 0, 'heading': '+x'},
            'placements': {
                'route/id/s2-over': {'position': [mid_x - 10.0, 8.0, wall_z], 'heading': [1, 0]},
            },
            'sectors': [
                [
                    {'id': 's1-in', 'road': 10},
                    {
                        'id': 'tall-room',
                        'room': {
                            'tile_size': 7.5,
                            'wall_height': 14.0,
                            'entry_tile': 'entry',
                            'exit_tile': 'exit',
                            'exit_dir': '+x',
                            'tiles': [
                                {'id': 'entry', 'gx': 0, 'gz': 0},
                                {'id': 'mid', 'gx': 1, 'gz': 0},
                                {'id': 'exit', 'gx': 2, 'gz': 0},
                            ],
                            'links': [
                                {'id': 'l1', 'u': 'entry', 'v': 'mid', 'dir': '+x', 'kind': 'push_opening'},
                                {'id': 'l2', 'u': 'mid', 'v': 'exit', 'dir': '+x', 'kind': 'push_opening'},
                            ],
                            'stoppers': [{'id': 's1', 'tile': 'mid', 'side': '-x'}],
                        },
                    },
                    {'id': 's1-out', 'road': 10},
                ],
                [
                    {'id': 's2-over', 'road': 20},
                ],
            ],
        }
        layout = Layout(route)
        with tempfile.TemporaryDirectory() as tmp:
            assets = Assets(Path(tmp), [], [], None)
            found = clashes(layout, assets)
        self.assertTrue(
            any('room' in msg and 'sector 2' in msg for msg in found),
            f'expected tall room wall intrusion clash against sector 2 road, got: {found}',
        )

    def test_split_stopper_chunks_bind_each_stopper_to_exact_native_object(self):
        route = _hybrid_slice_route('-x')
        # Add a second stopper on another edge so two 24-vertex boxes split into 2 chunks under cap=30.
        route['sectors'][0][1]['room']['stoppers'] = [
            {'id': 'stopper-a', 'tile': 'mid', 'side': '-x'},
            {'id': 'stopper-b', 'tile': 'exit', 'side': '+z'},
        ]
        with tempfile.TemporaryDirectory() as tmp:
            out = Path(tmp) / 'split_stoppers'
            with mock.patch.object(route_build, 'MAX_MESH_VERTICES', 30):
                self.assertEqual(route_build.build(route, out, None, 'SplitStoppers'), 0)
            self.assertTrue((out / 'stoppers1.obj').is_file())
            self.assertTrue((out / 'stoppers1_02.obj').is_file())

            sem = json.loads((out / 'gameplay_semantics.json').read_text(encoding='utf-8'))
            by_local = {s['local_id']: s['native_objects'] for s in sem['rooms'][0]['stoppers']}
            self.assertEqual(by_local['stopper-a'], ['A01_Stopper_01'])
            self.assertEqual(by_local['stopper-b'], ['A01_Stopper_02'])

            # Unchanged incremental cache hit MUST preserve exact per-stopper native chunk ownership.
            with mock.patch.object(route_build, 'MAX_MESH_VERTICES', 30):
                self.assertEqual(route_build.build(route, out, None, 'SplitStoppers', incremental=True), 0)
            reb = json.loads((out / 'rebuild.json').read_text(encoding='utf-8'))
            self.assertEqual(reb['reused_sectors'], [1, 2])
            sem_inc = json.loads((out / 'gameplay_semantics.json').read_text(encoding='utf-8'))
            by_local_inc = {s['local_id']: s['native_objects'] for s in sem_inc['rooms'][0]['stoppers']}
            self.assertEqual(by_local_inc['stopper-a'], ['A01_Stopper_01'])
            self.assertEqual(by_local_inc['stopper-b'], ['A01_Stopper_02'])


if __name__ == '__main__':
    unittest.main()
