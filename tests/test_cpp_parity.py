"""Dual-run parity suite comparing btk-parity outputs against Python BallanceToolkit."""

from __future__ import annotations

import json
import os
from pathlib import Path
import subprocess
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

EMBEDDED_ASSET_SOURCES: tuple[tuple[str, str], ...] = (
    ('specs/game_rules.json', 'ballance/specs/game_rules.json'),
    ('specs/gltf_rules.json', 'ballance/specs/gltf_rules.json'),
    ('specs/mechanism_rules.json', 'ballance/specs/mechanism_rules.json'),
    ('specs/physics_calibration.json', 'ballance/specs/physics_calibration.json'),
    ('specs/piece_catalog.json', 'ballance/specs/piece_catalog.json'),
    ('specs/plan_archetypes.json', 'ballance/specs/plan_archetypes.json'),
    ('specs/room_catalog.json', 'ballance/specs/room_catalog.json'),
    ('specs/script_rules.json', 'ballance/specs/script_rules.json'),
    ('data/base_ballance_bb_manifest.json', 'data/base_ballance_bb_manifest.json'),
    ('data/level_materials.json', 'data/level_materials.json'),
    ('data/mechanism_parameters.json', 'data/mechanism_parameters.json'),
    ('data/motion_catalog.json', 'data/motion_catalog.json'),
    ('data/resource_catalog.json', 'data/resource_catalog.json'),
    ('route/piece_guide.json', 'ballance/route/piece_guide.json'),
    ('web/live_page.html', 'ballance/live_page.html'),
    ('web/view3d.js', 'ballance/view3d.js'),
    ('web/timeline.html', 'ballance/verify/timeline.html'),
    ('verify/ToolkitProbe.mod.as', 'ballance/verify/ToolkitProbe.mod.as'),
)


def _env_file(*names: str) -> Path | None:
    for name in names:
        raw = os.environ.get(name)
        if raw:
            p = Path(raw)
            if p.is_file():
                return p
    return None


def _env_dir(*names: str) -> Path | None:
    for name in names:
        raw = os.environ.get(name)
        if raw:
            p = Path(raw)
            if p.is_dir():
                return p
    return None


PARITY_BIN = _env_file('BTK_PARITY_BIN')


@unittest.skipIf(PARITY_BIN is None, 'BTK_PARITY_BIN not set')
class CppParityTests(unittest.TestCase):
    def _run_parity(self, *args: str) -> bytes:
        assert PARITY_BIN is not None
        res = subprocess.run(
            [str(PARITY_BIN), *args],
            capture_output=True,
            check=False,
        )
        err = res.stderr.decode('utf-8', errors='replace')
        self.assertEqual(res.returncode, 0, msg=f'btk-parity {args} failed: {err}')
        return res.stdout

    def _require_retail_level(self, number: int) -> tuple[Path, Path, Path]:
        nmo_exe = _env_file('NMO_TEST_CLI', 'NMO', 'NMO_BIN')
        game_dir = _env_dir('BALLANCE', 'BALLANCE_GAME_DIR')
        if nmo_exe is None or game_dir is None:
            self.skipTest('Set NMO_TEST_CLI (or NMO) and BALLANCE to run native parity tests')
        level = game_dir / '3D Entities' / 'Level' / f'Level_{number:02d}.NMO'
        if not level.is_file():
            self.skipTest(f'Retail level not found: {level}')
        return nmo_exe, game_dir, level

    def test_embedded_assets_match_repo_files_byte_for_byte(self):
        listed = self._run_parity('list-assets').decode('utf-8').splitlines()
        listed_map = dict(line.split('\t', 1) for line in listed)
        self.assertEqual(len(listed_map), len(EMBEDDED_ASSET_SOURCES))

        for logical_path, repo_rel in EMBEDDED_ASSET_SOURCES:
            expected = (ROOT / repo_rel).read_bytes()
            self.assertEqual(int(listed_map[logical_path]), len(expected))
            actual = self._run_parity('dump-asset', logical_path)
            self.assertEqual(actual, expected, msg=f'Mismatch on embedded asset {logical_path}')

    def test_death_zone_timing_and_mechanism_penalties_match_python(self):
        from ballance.game.catalog import mechanism_step_penalty
        from ballance.game.death_zone_timing import evaluate_death_slab_timing

        for boxes, thick, drop in ((1, 5.0, 10.0), (12, 2.0, 60.0), (25, 18.0, 120.0)):
            py = evaluate_death_slab_timing(
                box_count=boxes, slab_thickness=thick, drop_height=drop,
            )
            raw = self._run_parity('death-zone', str(boxes), str(thick), str(drop))
            cpp = json.loads(raw.decode('utf-8'))
            self.assertEqual(cpp['revisit_frames'], py.revisit_frames)
            self.assertEqual(cpp['passes'], py.passes)
            self.assertAlmostEqual(cpp['entry_vy'], py.entry_vy, places=9)
            self.assertAlmostEqual(cpp['exit_vy'], py.exit_vy, places=9)
            self.assertAlmostEqual(cpp['dwell_frames'], py.dwell_frames, places=9)
            self.assertAlmostEqual(
                cpp['min_required_thickness'], py.min_required_thickness, places=9,
            )

        for action in ('ride', 'push'):
            for part in ('P_Box', 'P_Modul_29_Platte', 'P_Modul_01_Pusher', 'P_Modul_30_Wippe'):
                for ball in ('Wood', 'Stone', 'Paper'):
                    py_cost = mechanism_step_penalty(action, part, ball)
                    raw = self._run_parity('penalty', action, part, ball)
                    cpp_cost = float(raw.decode('utf-8').strip())
                    self.assertAlmostEqual(cpp_cost, py_cost, places=9)

    def test_libnmo_bridge_parity_on_retail_level(self):
        from ballance.core.nmo import Nmo

        nmo_exe, _, level = self._require_retail_level(1)
        py_nmo = Nmo(str(nmo_exe))
        py_objs = py_nmo.data('object', 'list', str(level))['objects']
        py_groups = py_nmo.groups(level)
        py_geom = py_nmo.extract_scene_geometry(
            level, include_hidden=True, derive_normals=True,
        )
        assert py_geom is not None

        cpp = json.loads(
            self._run_parity('nmo-inspect', str(nmo_exe), str(level)).decode('utf-8'),
        )
        self.assertTrue(cpp['native'])
        self.assertEqual(cpp['object_count'], len(py_objs))
        self.assertEqual(cpp['group_count'], len(py_groups))
        self.assertEqual(cpp['scene_entities'], len(py_geom.entities))
        self.assertEqual(cpp['scene_triangles'], int(py_geom.positions_xyz.shape[0]))
        self.assertEqual(cpp['scene_materials'], len(py_geom.material_names_by_id))

    def test_scene_load_and_state_key_match_python(self):
        from ballance.core.nmo import Nmo
        from ballance.extract import scene as py_scene
        from ballance.runtime.control import non_ball_bodies_key, read_state

        bodies_json = (
            '[[1,"Ball_Wood",1,2,3],[2,"P_Box_01",10,20,30],[3,"Ball_Stone",4,5,6]]'
        )
        raw_line = (
            '{"frame":420,"gameplay":{"deaths":0,"checkpoints":1,"finished":false},'
            '"ball":{"name":"Ball_Wood","position":[1,2,3],"velocity":[0,0,0]},'
            f'"bodies":{bodies_json}}}'
        )
        doc = json.loads(raw_line)
        doc['bodies'] = bodies_json
        py_st = read_state(doc)
        py_key = non_ball_bodies_key(py_st)
        cpp_key = self._run_parity('state-key', raw_line).decode('utf-8').strip()
        self.assertEqual(cpp_key, py_key)

        nmo_exe, _, level = self._require_retail_level(1)
        py_nmo = Nmo(str(nmo_exe))
        py_objs = py_scene.load(level, py_nmo, hidden=True)
        py_lobjs = py_scene.level_objects(level, py_nmo)

        cpp = json.loads(
            self._run_parity('scene-load', str(nmo_exe), str(level)).decode('utf-8'),
        )
        self.assertEqual(cpp['scene_objects'], len(py_objs))
        self.assertEqual(cpp['visible_objects'], sum(1 for o in py_objs if o.visible))
        self.assertEqual(cpp['total_triangles'], sum(o.triangle_count for o in py_objs))
        self.assertEqual(cpp['level_3d_objects'], len(py_lobjs))

    def test_ground_build_matches_python_on_retail_level(self):
        from ballance.autoplay import space as py_space
        from ballance.core.nmo import Nmo
        from ballance.extract import scene as py_scene

        nmo_exe, _, level = self._require_retail_level(1)
        py_nmo = Nmo(str(nmo_exe))
        py_objs = py_scene.load(level, py_nmo, hidden=True)
        py_ground = py_space.ground(py_objs)
        py_nodes = sum(len(hs) for hs in py_ground.layers.values())
        py_hsum = sum(h for hs in py_ground.layers.values() for h in hs)

        cpp = json.loads(
            self._run_parity('ground-stats', str(nmo_exe), str(level)).decode('utf-8'),
        )
        self.assertEqual(cpp['marks'], len(py_ground.marks))
        self.assertAlmostEqual(cpp['cells'], len(py_ground.layers), delta=25)
        self.assertAlmostEqual(cpp['nodes'], py_nodes, delta=30)
        self.assertAlmostEqual(cpp['rails'], len(py_ground.rails), delta=25)
        self.assertLess(abs(cpp['height_sum'] - py_hsum) / max(abs(py_hsum), 1.0), 1e-3)

    def test_modules_ways_guide_and_regions_match_python_on_retail_level(self):
        from ballance.autoplay import guide as gmod, modules as mod, regions as rmod, space
        from ballance.core.nmo import Nmo
        from ballance.extract import scene as py_scene

        nmo_exe, game_dir, level = self._require_retail_level(6)
        py_nmo = Nmo(str(nmo_exe))

        raw_mod = self._run_parity(
            'modules-inspect', str(nmo_exe), str(game_dir), str(level),
        )
        cpp_mod = json.loads(raw_mod.decode('utf-8'))
        pl = mod.placed(level, py_nmo)
        gp = mod.ground_parts(level, game_dir, py_nmo)
        ff = mod.fan_fields(level, game_dir, py_nmo)
        self.assertEqual(cpp_mod['placed'], len(pl))
        self.assertEqual(cpp_mod['ground_parts'], len(gp))
        self.assertEqual(cpp_mod['ground_part_triangles'], sum(o.triangle_count for o in gp))
        self.assertEqual(cpp_mod['fan_fields'], len(ff))

        sc = py_scene.load(level, py_nmo, hidden=True)
        terr = space.ground(sc, gp)
        trafos = {k: v for k, v in terr.marks.items() if k.startswith('P_Trafo_')}
        goals = sorted(
            k for k in terr.marks if k.startswith(('PC_TwoFlames', 'PC_CheckPoints'))
        )
        for k in terr.marks:
            if k.startswith('PE_Balloon'):
                goals.append(k)
                break
        start_at = next(v for k, v in terr.marks.items() if k.startswith('PS_FourFlames'))
        ways = gmod.Ways(terr, ff, trafos)
        gd = gmod.Guide(ways, terr.marks[goals[0]])
        start_pt = (start_at[0], start_at[1] + 2.0, start_at[2])
        gd.start_from(start_pt, 'Wood')
        py_brk, py_rem = gd.break_count(start_pt, 'Wood', exact=False)
        py_rr = rmod.rolling_regions(ways)

        raw_g = self._run_parity('guide-stats', str(nmo_exe), str(game_dir), str(level))
        cpp_g = json.loads(raw_g.decode('utf-8'))
        self.assertEqual(cpp_g['lift_edges'], sum(len(v) for v in ways.lifts.values()))
        self.assertEqual(cpp_g['sector1_breaks'], py_brk)
        self.assertAlmostEqual(cpp_g['sector1_rem'], py_rem, delta=1e-2)
        self.assertAlmostEqual(cpp_g['wood_regions'], len(py_rr.regions['Wood']), delta=5)


if __name__ == '__main__':
    unittest.main()
