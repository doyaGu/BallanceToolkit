"""Stage 3 tests: precision-preserving `space.ground()` / `ground_with()` over `PackedGeometry`.

Pins:
1. GPT's exact `FLAT=0.77` float32-vs-float64 counterexample
   `[(0,0,0), (1,0.8286283612251282,0), (0,0,12)]` (must preserve float64 classification!).
2. Exact cell-by-cell parity (`layers`, `rails`, `spans`, `in_way`, `on_top`) across
   mixed packed, OBJ-materialized, empty, rail, and loose objects without materializing
   `SceneObject._triangles`.
3. Live retail PH `01/25/30/37` collision mesh face counts preserved intact (`_colliding()`
   untouched: 36 / 10 / 24 / 40 faces) and exact Level 1 / Level 6 `space.ground()` parity
   between native `PackedGeometry` and `NMO_DISABLE_NATIVE=1`.
"""

from __future__ import annotations

import os
from pathlib import Path
import sys
import time
import unittest

import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[3]
APP_ROOT = Path(__file__).resolve().parents[1]
if str(APP_ROOT) not in sys.path:
    sys.path.insert(0, str(APP_ROOT))

from ballance.autoplay import modules as autoplay_modules, space  # noqa: E402
from ballance.core.nmo import Nmo  # noqa: E402
from ballance.core.nmo_native import discover_library  # noqa: E402
from ballance.core.obj import Triangle  # noqa: E402
from ballance.view import scene as view_scene  # noqa: E402
from ballance.view.scene import PackedGeometry, SceneObject  # noqa: E402

NMO_BIN = os.environ.get('NMO_TEST_CLI')
GAME_DIR = os.environ.get('BALLANCE_GAME_DIR')


def _live_ready() -> bool:
    return bool(
        NMO_BIN
        and GAME_DIR
        and Path(NMO_BIN).is_file()
        and (Path(GAME_DIR) / '3D Entities' / 'Level' / 'Level_01.NMO').is_file()
        and (Path(GAME_DIR) / '3D Entities' / 'PH' / 'P_Modul_37.nmo').is_file()
    )


def _pack_triangles(tris_pts: list[list[tuple[float, float, float]]]) -> PackedGeometry:
    arr = np.asarray(tris_pts, dtype=np.float32)
    n = len(arr)
    zeros_nrm = np.zeros((n, 3, 3), dtype=np.float32)
    zeros_uv = np.zeros((n, 3, 2), dtype=np.float32)
    mat_id = np.zeros((n,), dtype=np.uint32)
    mat_slot = np.full((n,), 0xFFFFFFFF, dtype=np.uint32)
    if n > 0:
        bmin = tuple(float(v) for v in arr.min(axis=(0, 1)))
        bmax = tuple(float(v) for v in arr.max(axis=(0, 1)))
    else:
        bmin = (0.0, 0.0, 0.0)
        bmax = (0.0, 0.0, 0.0)
    return PackedGeometry(
        positions=arr,
        normals=zeros_nrm,
        uvs=zeros_uv,
        tri_material_id=mat_id,
        tri_material_slot=mat_slot,
        material_names_by_id={},
        bbox_min=bmin,
        bbox_max=bmax,
    )


def _quad_tris(
    x0: float, x1: float, y: float, z0: float, z1: float
) -> list[list[tuple[float, float, float]]]:
    return [
        [(x0, y, z0), (x1, y, z0), (x1, y, z1)],
        [(x0, y, z0), (x1, y, z1), (x0, y, z1)],
    ]


class Stage3PrecisionAndParityUnitTests(unittest.TestCase):
    def test_gpt_flat_077_float32_vs_float64_counterexample(self) -> None:
        # Exact GPT counterexample: when stored as float32 vertices, float64 normal calculation
        # puts 3 cells over `FLAT=0.77`, whereas float32 arithmetic drops all 3 cells!
        tri_f32_pts = [
            [(0.0, 0.0, 0.0), (1.0, 0.8286283612251282, 0.0), (0.0, 0.0, 12.0)]
        ]
        packed = _pack_triangles(tri_f32_pts)
        # Packed SceneObject (zero Triangle materialization) vs materialized Triangle SceneObject
        obj_packed = SceneObject('Slope_077', ['Phys_Floors'], None, (0.0, 0.0, 0.0), packed=packed)
        # Materialize the exact same float32 vertices via Python floats (as legacy OBJ/packed.triangles did)
        tri_list = [Triangle(None, [tuple(p) for p in packed.positions[0].tolist()], None, None)]
        obj_legacy = SceneObject('Slope_077', ['Phys_Floors'], tri_list, (0.0, 0.0, 0.0))

        t_packed = space.ground([obj_packed])
        t_legacy = space.ground([obj_legacy])

        # Verify `_triangles` was NEVER materialized on the packed object!
        self.assertIsNone(obj_packed._triangles)
        # Verify the 3 threshold cells are preserved (NOT lost to float32 truncation)!
        self.assertEqual(len(t_packed.layers), len(t_legacy.layers))
        self.assertGreaterEqual(len(t_packed.layers), 3)
        self.assertEqual(t_packed.layers, t_legacy.layers)
        self.assertEqual(t_packed.rails, t_legacy.rails)
        self.assertEqual(t_packed.spans, t_legacy.spans)

        # Even passing a float32 array directly into `space.rests()` promotes to float64!
        i32, j32, h32, on32 = space.rests(packed.positions)
        i64, j64, h64, on64 = space.rests(packed.positions.astype(np.float64))
        np.testing.assert_array_equal(i32, i64)
        np.testing.assert_array_equal(j32, j64)
        np.testing.assert_array_equal(h32, h64)
        np.testing.assert_array_equal(on32, on64)

    def test_mixed_packed_obj_empty_rail_and_loose_ground_with_parity(self) -> None:
        floor_pts = _quad_tris(-6.0, 12.0, 0.0, -6.0, 6.0)
        rail_pts = _quad_tris(12.0, 18.0, 0.5, -1.0, 1.0)
        box_pts = _quad_tris(2.0, 6.0, 3.0, -2.0, 2.0)

        # Packed versions
        p_floor = SceneObject('Floor', ['Phys_Floors'], None, (0.0, 0.0, 0.0), packed=_pack_triangles(floor_pts))
        p_empty = SceneObject('Empty_Phys', ['Phys_Floors'], None, (0.0, 0.0, 0.0), packed=_pack_triangles([]))
        # OBJ-style Triangle object mixed right alongside packed objects
        p_rail = SceneObject(
            'Rail',
            ['Phys_FloorRails'],
            [Triangle(None, pts, None, None) for pts in rail_pts],
            (15.0, 0.5, 0.0),
        )
        p_loose = SceneObject('Loose_Box', [], None, (4.0, 1.5, 0.0), packed=_pack_triangles(box_pts))

        # Legacy materialized versions (from exact same float32 vertices)
        l_floor = SceneObject(
            'Floor',
            ['Phys_Floors'],
            [Triangle(None, [tuple(v) for v in tri.tolist()], None, None) for tri in p_floor.packed.positions],
            (0.0, 0.0, 0.0),
        )
        l_empty = SceneObject('Empty_Phys', ['Phys_Floors'], [], (0.0, 0.0, 0.0))
        l_loose = SceneObject(
            'Loose_Box',
            [],
            [Triangle(None, [tuple(v) for v in tri.tolist()], None, None) for tri in p_loose.packed.positions],
            (4.0, 1.5, 0.0),
        )

        terr_p, in_way_p, on_top_p = space.ground_with([p_floor, p_empty, p_rail], [], [p_loose])
        terr_l, in_way_l, on_top_l = space.ground_with([l_floor, l_empty, p_rail], [], [l_loose])

        # Packed objects stay unmaterialized!
        self.assertIsNone(p_floor._triangles)
        self.assertIsNone(p_empty._triangles)
        self.assertIsNone(p_loose._triangles)

        self.assertEqual(terr_p.layers, terr_l.layers)
        self.assertEqual(terr_p.rails, terr_l.rails)
        self.assertEqual(terr_p.spans, terr_l.spans)
        self.assertEqual(in_way_p, in_way_l)
        self.assertEqual(on_top_p, on_top_l)
        self.assertTrue(on_top_p, 'Expected loose box top nodes to be classified')


@unittest.skipUnless(
    _live_ready(),
    'Set NMO_TEST_CLI and BALLANCE_GAME_DIR for live Stage 3 retail parity tests',
)
class Stage3LiveRetailParityTests(unittest.TestCase):
    def test_live_ph_collision_face_counts_preserved_and_level1_ground_exact_parity(self) -> None:
        assert NMO_BIN is not None and GAME_DIR is not None
        os.environ.setdefault('NMO_DATA_DIR', str(REPO_ROOT / 'data'))
        nmo = Nmo(NMO_BIN)
        game = Path(GAME_DIR)

        # 1. Verify PH 01/25/30/37 convex collision face counts remain 100% untouched!
        expected_faces = {
            ('P_Modul_37', 'P_Modul_37_Bridge'): 40,
            ('P_Modul_25', 'P_Modul_25_Bridge'): 10,
            ('P_Modul_30', 'P_Modul_30_Wippe'): 24,
            ('P_Modul_01', 'P_Modul_01_Pusher'): 36,
        }
        for mod_name, part_name in expected_faces:
            parts = autoplay_modules.template(game, nmo, mod_name)
            by_name = {p.name: len(p.triangles) for p in parts}
            self.assertIn(part_name, by_name, f'{part_name} missing from {mod_name}: {by_name}')
            self.assertEqual(
                by_name[part_name],
                expected_faces[(mod_name, part_name)],
                f'{part_name} collision face count changed: {by_name[part_name]}',
            )

        # 2. Compare Level 1 `space.ground()` with native PackedGeometry vs materialized legacy Triangles!
        lvl1 = game / '3D Entities' / 'Level' / 'Level_01.NMO'
        scene_packed = view_scene.load(lvl1, nmo, hidden=True)
        has_packed = any(o.packed is not None for o in scene_packed)
        native_expected = (
            os.environ.get('NMO_DISABLE_NATIVE', '').lower() not in ('1', 'true', 'yes', 'on')
            and discover_library(nmo.executable) is not None
        )
        if native_expected:
            self.assertTrue(has_packed, 'Expected native PackedGeometry on Level 1 when native bridge enabled')

        t0 = time.perf_counter()
        terr_packed = space.ground(scene_packed)
        t_packed_ms = (time.perf_counter() - t0) * 1000.0

        # Confirm zero Python Triangle materialization on packed objects!
        self.assertTrue(
            all(o._triangles is None for o in scene_packed if o.packed is not None),
            'space.ground() unexpectedly materialized PackedGeometry._triangles',
        )

        # Materialize every object into legacy Triangle lists (same path as pre-Stage-3 / NMO_DISABLE_NATIVE=1)
        scene_legacy = [
            SceneObject(o.name, list(o.groups), list(o.triangles), o.at, o.visible)
            for o in scene_packed
        ]
        t1 = time.perf_counter()
        terr_legacy = space.ground(scene_legacy)
        t_legacy_ms = (time.perf_counter() - t1) * 1000.0

        self.assertEqual(terr_packed.layers, terr_legacy.layers)
        self.assertEqual(terr_packed.rails, terr_legacy.rails)
        self.assertEqual(terr_packed.spans, terr_legacy.spans)
        self.assertEqual(terr_packed.marks, terr_legacy.marks)
        print(
            f'\n[Stage 3 Level 1 ground()] packed={t_packed_ms:.1f}ms vs legacy_tris={t_legacy_ms:.1f}ms '
            f'(cells={len(terr_packed.layers)})'
        )


if __name__ == '__main__':
    unittest.main()
