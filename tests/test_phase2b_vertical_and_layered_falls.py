"""Phase 2B verification suite: vertical 3D primitives (fan_shaft, bidirectional
helix, switchback, drop_shaft), deck layering, same-Part multi-turn self-clash
& scoped drop_shaft corridor checks, layered support + retail DepthTestCubes
(delay: 1) timing-budgeted anti-skip slabs, cross-layer shadow isolation, and
cross-sector height-change incremental-vs-cold parity."""

from __future__ import annotations

import copy
import json
import os
import shutil
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from ballance.extract import release
from ballance.route import shadow_split
from ballance.core.nmo import Nmo, compose_matrix, place
from ballance.core.obj import Mesh, read_obj, write_box
from ballance.core.shadow import (
    has_intra_vertical_overlap,
    index_upward_triangles,
    tris_bleed_upward,
    xz_tri_intersection,
)
from ballance.route import build as route_build, layout as route_layout
from ballance.route.assets import Assets
from ballance.route.clashes import clashes
from ballance.route.layered_falls import extract_support_layers, plan_layered_death_zones
from ballance.verify.routes import run_route_probe_ivp


def _find_nmo() -> Path | None:
    for key in ('NMO', 'NMO_BIN', 'NMO_TEST_CLI'):
        val = os.environ.get(key)
        if val and Path(val).is_file():
            return Path(val)
    found = shutil.which('nmo')
    return Path(found) if found else None


def _find_dir(*keys: str) -> Path | None:
    for key in keys:
        val = os.environ.get(key)
        if val and Path(val).is_dir():
            return Path(val)
    return None


def _make_three_deck_stacked_route(
    *,
    deck_gap: float = 15.0,
    slab_order: str = 'last',
    extra_box_count: int = 0,
    strict_budget: bool = True,
    guard_upper_blocks: bool = False,
) -> dict:
    """Three vertically stacked decks separated by `deck_gap` (0 / -gap / -2*gap,
    equivalent to +2*gap / +gap / 0):
      - Deck 2 (top, Y=0): s1-entry -> deck2-hub (20x20, open cliffs) -> drop-2-to-1
      - Deck 1 (mid, Y=-gap): wraps directly UNDER deck2-hub via deck1-under (30x30) -> drop-1-to-0
      - Deck 0 (low, Y=-2*gap): wraps directly UNDER deck1-under via deck0-under (30x30) -> CP -> Sector 2 -> Balloon.
    """
    deck2_hub: dict = {'id': 'deck2-hub', 'deck': 2, 'area': [20, 20], 'exit': 'straight'}
    if guard_upper_blocks:
        # Enclose the open left/right edges of deck2-hub with solid 5x5x5 blocks.
        deck2_hub['blocks'] = [
            [7.5, -5.0, 5.0],
            [12.5, -5.0, 5.0],
            [7.5, 5.0, 5.0],
            [12.5, 5.0, 5.0],
        ]
    return {
        'schema_version': 1,
        'name': f'Phase2B_ThreeDeck_{int(deck_gap)}u',
        'start': {'x': 0, 'z': 0, 'heading': '+x'},
        'death_zones': {
            'mode': 'layered',
            'slab_order': slab_order,
            'extra_box_count': extra_box_count,
            'strict_budget': strict_budget,
        },
        'sectors': [
            [
                {'id': 's1-entry', 'deck': 2, 'road': 10},
                deck2_hub,
                {
                    'id': 'drop-2-to-1',
                    'deck': 1,
                    'drop_shaft': {
                        'drop': deck_gap,
                        'lip': 5.0,
                        'gap': 0.0,
                        'landing': [15, 15],
                        'landing_radius': 4.5,
                    },
                    'exit': 'right',
                },
                {'id': 'd1-r1', 'deck': 1, 'road': 5},
                {'id': 'd1-t1', 'deck': 1, 'turn': 'right'},
                {'id': 'd1-r2', 'deck': 1, 'road': 10},
                {'id': 'deck1-under', 'deck': 1, 'area': [30, 30], 'exit': 'straight'},
                {
                    'id': 'drop-1-to-0',
                    'deck': 0,
                    'drop_shaft': {
                        'drop': deck_gap,
                        'lip': 5.0,
                        'gap': 0.0,
                        'landing': [15, 15],
                        'landing_radius': 4.5,
                    },
                    'exit': 'right',
                },
                {'id': 'd0-r1', 'deck': 0, 'road': 5},
                {'id': 'd0-t1', 'deck': 0, 'turn': 'right'},
                {'id': 'd0-r2', 'deck': 0, 'road': 10},
                {'id': 'deck0-under', 'deck': 0, 'area': [30, 30], 'exit': 'straight'},
                {'id': 's1-exit', 'deck': 0, 'road': 15},
            ],
            [
                {'id': 's2-run', 'deck': 0, 'road': 20},
            ],
        ],
    }


def _make_fan_shaft_and_helix_route(*, helix_pitch: float = -15.0, helix_turns: float = 1.0) -> dict:
    """Multi-outlet fan_shaft (Paper ball rises +15u to straight upper exit; bottom
    rise=0 branch leaves left on lower deck) feeding a descending 3D helix back to Y=0."""
    return {
        'schema_version': 1,
        'name': 'Phase2B_FanShaft_Helix',
        'start': {'x': 0, 'z': 0, 'heading': '+x'},
        'death_zones': {'mode': 'layered', 'slab_order': 'first', 'strict_budget': True},
        'sectors': [
            [
                {'id': 's1-in', 'deck': 0, 'road': 10},
                {'id': 's1-paper', 'deck': 0, 'trafo': 'Paper'},
                {'id': 's1-approach', 'deck': 0, 'road': 10},
                {
                    'id': 'main-shaft',
                    'deck': 0,
                    'fan_shaft': {'area': [15, 15], 'rise': 15.0, 'fan_at': [7.5, 0.0]},
                    'exit': 'straight',
                    'branches': [
                        {
                            'id': 'shaft_low_spur',
                            'side': 'left',
                            'rise': 0.0,
                            'deck': 0,
                            'role': 'decoy_deadend',
                            'end_mode': 'deadend',
                            'route': [
                                {'id': 'low-road', 'deck': 0, 'road': 10},
                                {'id': 'low-area', 'deck': 0, 'area': [15, 15]},
                            ],
                        },
                    ],
                },
                {'id': 'upper-lead', 'deck': 1, 'road': 20},
                {
                    'id': 'desc-helix',
                    'deck': 1,
                    'helix': {
                        'radius': 14.0,
                        'turns': helix_turns,
                        'pitch': helix_pitch,
                        'direction': 'right',
                        'surface': 'floor',
                        'width': 5.0,
                        'section': 'v',
                    },
                },
                {'id': 'helix-out', 'deck': 0, 'road': 15},
            ],
            [
                {'id': 's2-wood', 'deck': 0, 'trafo': 'Wood'},
                {'id': 's2-run', 'deck': 0, 'road': 15},
            ],
        ],
    }


def _check_manifest_shadows(out_dir: Path) -> list[str]:
    """Read back emitted Shadow OBJ meshes from manifest.json using the exact
    production ballance.core.shadow predicates and verify zero shared_shadow_mesh,
    zero shadow_vertical_overlap, and zero shadow_aabb_bleed."""
    manifest = json.loads((out_dir / 'manifest.json').read_text(encoding='utf-8'))
    objs = manifest['scenes'][0]['objects']
    shadow_objs = [o for o in objs if 'Shadow' in o.get('groups', ())]
    issues: list[str] = []

    seen_meshes: dict[str, str] = {}
    indexed: list[tuple[str, tuple[float, float, float, float, float, float], list, dict]] = []
    for o in shadow_objs:
        mesh_spec = o.get('mesh')
        if isinstance(mesh_spec, dict) and 'mesh_of' in mesh_spec:
            issues.append(f'shared_shadow_mesh: {o["name"]} shares {mesh_spec["mesh_of"]}')
            continue
        mfile = mesh_spec.get('obj') if isinstance(mesh_spec, dict) else None
        if not mfile:
            continue
        if mfile in seen_meshes:
            issues.append(f'shared_shadow_mesh: {o["name"]} duplicates {seen_meshes[mfile]}')
        seen_meshes[mfile] = o['name']
        mpath = out_dir / mfile
        if not mpath.is_file():
            continue
        tr = o.get('transform', {})
        mat = compose_matrix(
            tr.get('position', [0.0, 0.0, 0.0]),
            tr.get('rotation_euler_deg', [0.0, 0.0, 0.0]),
            tr.get('scale', [1.0, 1.0, 1.0]),
        )
        world_tris = [tuple(place(mat, p) for p in tri.points) for tri in read_obj(mpath)]
        if not world_tris:
            continue
        pts = [p for t in world_tris for p in t]
        wbb = (
            min(p[0] for p in pts),
            max(p[0] for p in pts),
            min(p[1] for p in pts),
            max(p[1] for p in pts),
            min(p[2] for p in pts),
            max(p[2] for p in pts),
        )
        entries, grid, oversized = index_upward_triangles(world_tris)
        if has_intra_vertical_overlap(entries, grid, oversized):
            issues.append(f'shadow_vertical_overlap: {o["name"]} ({mfile})')
        indexed.append((o['name'], wbb, entries))

    for i in range(len(indexed)):
        ni, bi, ei = indexed[i]
        for j in range(i + 1, len(indexed)):
            nj, bj, ej = indexed[j]
            if not shadow_split.aabb_shadow_hazard(bi, bj) and not shadow_split.aabb_shadow_hazard(bj, bi):
                continue
            for (upper_n, upper_bb, upper_e), (lower_n, lower_bb, lower_e) in (
                ((ni, bi, ei), (nj, bj, ej)),
                ((nj, bj, ej), (ni, bi, ei)),
            ):
                if upper_bb[2] > lower_bb[3] + 2.5:
                    continue
                bleed = False
                for utri, ubb in upper_e:
                    for ltri, lbb in lower_e:
                        if ubb[1] <= lbb[0] or lbb[1] <= ubb[0] or ubb[5] <= lbb[4] or lbb[5] <= ubb[4]:
                            continue
                        poly = xz_tri_intersection(utri, ltri)
                        if poly and tris_bleed_upward(poly, utri, ltri, upper_bb[2]):
                            bleed = True
                            break
                    if bleed:
                        break
                if bleed:
                    issues.append(f'shadow_aabb_bleed: {upper_n} over {lower_n}')
    return issues


class Phase2BVerticalUnitAndStructuralTests(unittest.TestCase):
    def test_fan_shaft_multi_outlet_independent_grids_and_validation(self):
        # 1. Valid multi-outlet fan_shaft: low (rise=0 left), mid (rise=6 right), top (rise=12 straight)
        valid = {
            'schema_version': 1,
            'start': {'x': 0, 'z': 0, 'heading': '+x'},
            'sectors': [
                [
                    {'id': 's1-p', 'trafo': 'Paper'},
                    {'id': 's1-r', 'road': 10},
                    {
                        'id': 'shaft1',
                        'fan_shaft': {'area': [15, 15], 'rise': 12.0},
                        'exit': 'straight',
                        'branches': [
                            {
                                'id': 'low_out',
                                'side': 'left',
                                'rise': 0.0,
                                'role': 'decoy_deadend',
                                'route': [{'id': 'l-r', 'road': 10}],
                            },
                            {
                                'id': 'mid_out',
                                'side': 'right',
                                'rise': 6.0,
                                'role': 'decoy_deadend',
                                'ball_kind': 'Paper',
                                'route': [{'id': 'm-r', 'road': 10}],
                            },
                        ],
                    },
                    {'id': 'top-r', 'road': 15},
                ],
                [{'id': 's2-r', 'road': 15}],
            ],
        }
        lay = route_layout.Layout(valid)
        self.assertTrue(lay.has_phase2b_vertical)
        self.assertEqual(len(lay.branch_records), 2)
        by_id = {b['branch_id']: b for b in lay.branch_records}
        self.assertAlmostEqual(by_id['low_out']['entry_pos'][1], 0.0, places=3)
        self.assertAlmostEqual(by_id['mid_out']['entry_pos'][1], 6.0, places=3)
        self.assertIsNotNone(by_id['mid_out']['fan_hover_3d'])
        # Main top exit moved track height up by +12.0u
        top_seg = next(s for s in lay.main_segments if s['entity_id'].endswith('/top-r'))
        self.assertAlmostEqual(top_seg['start_pos'][1], 12.0, places=3)
        self.assertTrue(any(c['kind'] == 'fan_shaft' for c in lay.vertical_corridors))

        # 2. Same-side stacked outlets closer than WALL + CLASH_HEADROOM (9.5u) -> REJECTED!
        bad_overlap = copy.deepcopy(valid)
        bad_overlap['sectors'][0][2]['branches'].append(
            {
                'id': 'too_close',
                'side': 'straight',
                'rise': 8.0,  # Only 4.0u below main straight exit at rise=12.0!
                'role': 'decoy_deadend',
                'route': [{'id': 'tc-r', 'road': 10}],
            }
        )
        with self.assertRaisesRegex(ValueError, 'vertical doorway clearance'):
            route_layout.Layout(bad_overlap)

        # 3. Same-side stacked outlets with >= 9.5u vertical gap (0.0 vs 12.0 on straight) -> ALLOWED!
        ok_stacked = copy.deepcopy(valid)
        ok_stacked['sectors'][0][2]['branches'].append(
            {
                'id': 'under_straight',
                'side': 'straight',
                'rise': 0.0,  # 12.0u below main straight exit at rise=12.0!
                'role': 'decoy_deadend',
                'route': [{'id': 'us-r', 'road': 10}],
            }
        )
        lay_stacked = route_layout.Layout(ok_stacked)
        self.assertEqual(len(lay_stacked.branch_records), 3)

        # 4. Non-Paper ball on rising outlet -> REJECTED!
        bad_ball = copy.deepcopy(valid)
        bad_ball['sectors'][0][2]['branches'][1]['ball_kind'] = 'Stone'
        with self.assertRaisesRegex(ValueError, 'requires Paper ball'):
            route_layout.Layout(bad_ball)

        # 5. Rising `area` with branch omitting explicit `rise` -> REJECTED!
        bad_area = {
            'schema_version': 1,
            'start': {'x': 0, 'z': 0, 'heading': '+x'},
            'sectors': [
                [
                    {'id': 'a-in', 'road': 10},
                    {
                        'id': 'rising-area',
                        'area': [15, 15],
                        'rise': 10.0,
                        'elements': [{'kind': 'P_Modul_18', 'at': [7.5, 0.0]}],
                        'branches': [{'side': 'left', 'route': [{'id': 'b1', 'road': 10}]}],
                    },
                    {'id': 'a-out', 'road': 10},
                ],
                [{'id': 's2-r', 'road': 10}],
            ],
        }
        with self.assertRaisesRegex(ValueError, "explicit 'rise'"):
            route_layout.Layout(bad_area)

    def test_helix_pitch_validation_same_part_self_clash_and_shadow_isolation(self):
        # 1. Per-turn pitch check (NOT total dy!): 2 turns * 7.0u = 14.0u total rise, but pitch=7.0 < 10.2u -> REJECTED!
        bad_pitch = {
            'schema_version': 1,
            'start': {'x': 0, 'z': 0, 'heading': '+x'},
            'sectors': [
                [
                    {'id': 'h-in', 'road': 10},
                    {
                        'id': 'tight-helix',
                        'helix': {
                            'radius': 14.0,
                            'turns': 2.0,
                            'rise': 14.0,  # total dy=14.0 looks big, but pitch=7.0u fails!
                            'direction': 'right',
                            'surface': 'floor',
                        },
                    },
                    {'id': 'h-out', 'road': 15},
                ],
                [{'id': 's2-r', 'road': 15}],
            ],
        }
        with self.assertRaisesRegex(ValueError, 'per-turn pitch'):
            route_layout.Layout(bad_pitch)

        # 2. Same-Part 2-turn self-clash caught by clashes.py even when validate_pitch=False!
        self_clash_route = copy.deepcopy(bad_pitch)
        self_clash_route['sectors'][0][1]['helix']['validate_pitch'] = False
        with tempfile.TemporaryDirectory() as tmp:
            lay = route_layout.Layout(self_clash_route)
            assets = Assets(Path(tmp), [], [], None)
            hits = clashes(lay, assets)
            self.assertTrue(
                any('self-intersects vertically along its own path' in m for m in hits),
                f'expected same-Part 2-turn helix self-clash, got {hits}',
            )

        # 3. Valid 2-turn bidirectional climbing helix (+14u/turn -> +28u total):
        #    - 0 clashes
        #    - Read back Shadow objects from compiled manifest -> 0 shadow overlap & 0 shadow AABB bleed!
        good_2turn = {
            'schema_version': 1,
            'start': {'x': 0, 'z': 0, 'heading': '+x'},
            'death_zones': {'mode': 'layered', 'strict_budget': False},
            'sectors': [
                [
                    {'id': 'h-in', 'road': 10},
                    {
                        'id': 'climb-2turn',
                        'helix': {
                            'radius': 14.0,
                            'turns': 2.0,
                            'pitch': 14.0,
                            'direction': 'right',
                            'surface': 'floor',
                            'width': 5.0,
                            'section': 'v',
                        },
                    },
                    {'id': 'h-out', 'road': 20},
                ],
                [{'id': 's2-r', 'road': 15}],
            ],
        }
        with tempfile.TemporaryDirectory() as tmp:
            out = Path(tmp) / 'helix2'
            self.assertEqual(route_build.build(good_2turn, out, None, 'Helix2Turn'), 0)
            lay_ok = route_layout.Layout(good_2turn)
            assets_ok = Assets(out, [], [], None)
            self.assertEqual(clashes(lay_ok, assets_ok), [])
            shadow_issues = _check_manifest_shadows(out)
            self.assertEqual(shadow_issues, [], f'unexpected shadow issues on 2-turn helix: {shadow_issues}')
            manifest = json.loads((out / 'manifest.json').read_text(encoding='utf-8'))
            shadow_floor_chunks = [
                o['name'] for o in manifest['scenes'][0]['objects']
                if 'Shadow' in o.get('groups', ()) and o['name'].startswith('A01_Floor_')
            ]
            # 2-turn overlapping helix MUST have been split into multiple Shadow floor chunks!
            self.assertGreater(len(shadow_floor_chunks), 1, shadow_floor_chunks)

        # 4. Intruding ceiling/headroom slab inserted into 2-turn helix -> caught by clashes()!
        intruded = copy.deepcopy(good_2turn)
        # Turn back over the top of the 2-turn helix dropping right into its headroom!
        intruded['sectors'][0].append({'id': 't-back1', 'turn': 'right'})
        intruded['sectors'][0].append({'id': 'r-back1', 'road': 10, 'drop': 11.0})
        intruded['sectors'][0].append({'id': 't-back2', 'turn': 'right'})
        intruded['sectors'][0].append({'id': 'intruder-slab', 'road': 35})
        intruded['sectors'][0].append({'id': 't-back3', 'turn': 'right'})
        intruded['sectors'][0].append({'id': 'r-exit', 'road': 15})
        with tempfile.TemporaryDirectory() as tmp:
            lay_int = route_layout.Layout(intruded)
            assets_int = Assets(Path(tmp), [], [], None)
            hits_int = clashes(lay_int, assets_int)
            self.assertTrue(hits_int, 'expected intruding slab in 2-turn helix headroom to be caught by clashes()')

    def test_switchback_stacked_tower_clearance_and_self_clash(self):
        # 1. Valid 3-leg climbing switchback (2 * 7.0 = 14.0u stacked pair clearance >= 10.2u)
        good_sb = {
            'schema_version': 1,
            'start': {'x': 0, 'z': 0, 'heading': '+x'},
            'death_zones': {'mode': 'layered', 'strict_budget': False},
            'sectors': [
                [
                    {'id': 'sb-in', 'road': 10},
                    {
                        'id': 'tower-sb',
                        'switchback': {
                            'legs': 3,
                            'leg_length': 25.0,
                            'leg_rise': 7.0,
                            'turn': 'right',
                            'gap': 5.0,
                            'width': 'narrow',
                        },
                    },
                    {'id': 'sb-out', 'road': 15},
                ],
                [{'id': 's2-r', 'road': 15}],
            ],
        }
        with tempfile.TemporaryDirectory() as tmp:
            out = Path(tmp) / 'sb_good'
            self.assertEqual(route_build.build(good_sb, out, None, 'Switchback3'), 0)
            lay = route_layout.Layout(good_sb)
            self.assertEqual(clashes(lay, Assets(out, [], [], None)), [])
            self.assertEqual(_check_manifest_shadows(out), [])

        # 2. Stacked clearance violation (2 * 4.0 = 8.0u < 10.2u) -> REJECTED!
        tight_sb = copy.deepcopy(good_sb)
        tight_sb['sectors'][0][1]['switchback']['leg_rise'] = 4.0
        with self.assertRaisesRegex(ValueError, 'stacked pair clearance'):
            route_layout.Layout(tight_sb)

        # 3. With validate_clearance=False -> caught by clashes() cross-grid self-clash!
        tight_sb['sectors'][0][1]['switchback']['validate_clearance'] = False
        with tempfile.TemporaryDirectory() as tmp:
            lay_bad = route_layout.Layout(tight_sb)
            hits = clashes(lay_bad, Assets(Path(tmp), [], [], None))
            self.assertTrue(
                any('self-intersects across stacked decks' in m for m in hits),
                f'expected switchback cross-grid self-clash, got {hits}',
            )

    def test_drop_shaft_scoped_passage_catches_intruding_slab(self):
        base = {
            'schema_version': 1,
            'start': {'x': 0, 'z': 0, 'heading': '+x'},
            'sectors': [
                [
                    {'id': 'ds-in', 'road': 10},
                    {
                        'id': 'ds1',
                        'drop_shaft': {
                            'drop': 16.0,
                            'lip': 5.0,
                            'gap': 0.0,
                            'landing': [15, 15],
                            'landing_radius': 4.5,
                        },
                    },
                    {'id': 'ds-out', 'road': 15},
                ],
                [{'id': 's2-r', 'road': 15}],
            ],
        }
        with tempfile.TemporaryDirectory() as tmp:
            lay = route_layout.Layout(base)
            self.assertTrue(any(p['id'].endswith('/ds1:drop_corridor') and p['kind'] == 'landing' for p in lay.passages))
            self.assertEqual(clashes(lay, Assets(Path(tmp), [], [], None)), [])

        # Insert an intruding ceiling slab directly across ds1's drop corridor!
        intruded = copy.deepcopy(base)
        intruded['sectors'][0][0] = {
            'id': 'ds-hub',
            'area': [15, 15],
            'exit': 'straight',
            'branches': [
                {
                    'id': 'roof_intruder',
                    'side': 'left',
                    'role': 'decoy_deadend',
                    'route': [
                        {'id': 'ri-1', 'road': 5, 'drop': 6.0},
                        {'id': 'ri-t1', 'turn': 'right'},
                        {'id': 'ri-2', 'road': 15},
                        {'id': 'ri-t2', 'turn': 'right'},
                        {'id': 'ri-3', 'road': 15},
                    ],
                }
            ],
        }
        with tempfile.TemporaryDirectory() as tmp:
            lay_bad = route_layout.Layout(intruded)
            hits = clashes(lay_bad, Assets(Path(tmp), [], [], None))
            self.assertTrue(
                any('intrudes into drop_shaft' in m for m in hits),
                f'expected drop_shaft corridor intrusion clash, got {hits}',
            )

    def test_layered_falls_no_12_to_16_blind_gap_excludes_stopper_and_enforces_timing_budget(self):
        # 1. Phys_FloorStopper beneath an upper deck MUST NOT be treated as a playable lower support!
        with tempfile.TemporaryDirectory() as tmp:
            d = Path(tmp)
            write_box(d / 'upper.obj', (0.0, 20.0, 10.0, 15.0, 0.0, 20.0))
            write_box(d / 'stopper.obj', (0.0, 20.0, -5.0, 0.0, 0.0, 20.0))
            objs = [
                {'name': 'A01_Floor_Upper', 'mesh': {'obj': 'upper.obj'}, 'groups': ['Phys_Floors', 'Sector_01'], 'transform': {}},
                {'name': 'A01_Stopper_01', 'mesh': {'obj': 'stopper.obj'}, 'groups': ['Phys_FloorStopper', 'Sector_01'], 'transform': {}},
            ]
            layers, _ = extract_support_layers(objs, d)
            self.assertEqual([l.owner for l in layers], ['A01_Floor_Upper'])

        # 2. 15u 3-deck gap (inside old [12, 16) blind zone!):
        #    - Compact box count (extra=0) -> PASSES timing budget & emits inter-layer slabs at tail!
        #    - Excess box count (extra=20) -> REJECTS layout naming both surfaces!
        #    - Adding solid guard walls around upper deck -> decision becomes `enclosed_by_walls`!
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            r_15_ok = _make_three_deck_stacked_route(deck_gap=15.0, slab_order='last', extra_box_count=0)
            self.assertEqual(route_build.build(r_15_ok, root / 'ok15', None, 'Deck15Ok'), 0)
            dz_ok = json.loads((root / 'ok15' / 'death_zones.json').read_text(encoding='utf-8'))
            self.assertEqual(dz_ok['mode'], 'layered')
            self.assertGreater(dz_ok['inter_layer_box_count'], 0)
            intercepted = [d for d in dz_ok['layer_decisions'] if d['decision'] == 'intercepted_by_death_slab']
            self.assertTrue(intercepted, dz_ok['layer_decisions'])
            # Verify ballistic horizontal pad > legacy 4.0u!
            self.assertTrue(all(d['horizontal_escape_pad'] > 10.0 for d in intercepted), intercepted)
            self.assertTrue(all(d['timing_budget']['passes'] for d in intercepted), intercepted)

            # Excess box count pushes M beyond retail delay:1 budget for 15u gap -> MUST REJECT!
            r_15_over = _make_three_deck_stacked_route(deck_gap=15.0, slab_order='last', extra_box_count=20)
            with self.assertRaisesRegex(ValueError, 'timing/clearance check rejected layout'):
                route_build.build(r_15_over, root / 'over15', None, 'Deck15Over')

            # > 16u control (22u gap): thicker inter-layer slab passes even with extra_box_count=12!
            r_22_ok = _make_three_deck_stacked_route(deck_gap=22.0, slab_order='last', extra_box_count=12)
            self.assertEqual(route_build.build(r_22_ok, root / 'ok22', None, 'Deck22Ok'), 0)
            dz_22 = json.loads((root / 'ok22' / 'death_zones.json').read_text(encoding='utf-8'))
            self.assertEqual(dz_22['rejected_count'], 0)

            # Enclosed-by-walls check on standalone synthetic 2-deck fixture with 15u gap & excess M:
            enc_dir = root / 'enclosed'
            enc_dir.mkdir()
            write_box(enc_dir / 'upper.obj', (0.0, 10.0, 10.0, 15.0, 0.0, 10.0))
            write_box(enc_dir / 'lower.obj', (-10.0, 20.0, -5.0, 0.0, -10.0, 20.0))
            # 4 perimeter guard walls rising 5u above upper deck (y=15..20)
            from ballance.rooms.board import add_textured_box

            wm = Mesh()
            for wb in (
                (-1.0, 11.0, 14.0, 20.0, -1.0, 0.5),
                (-1.0, 11.0, 14.0, 20.0, 9.5, 11.0),
                (-1.0, 0.5, 14.0, 20.0, -1.0, 11.0),
                (9.5, 11.0, 14.0, 20.0, -1.0, 11.0),
            ):
                add_textured_box(wm, *wb)
            wm.write(enc_dir / 'blocks1.obj')
            enc_objs = [
                {'name': 'A01_Floor_Top', 'mesh': {'obj': 'upper.obj'}, 'groups': ['Phys_Floors', 'Sector_01'], 'transform': {}},
                {'name': 'A01_Floor_Bot', 'mesh': {'obj': 'lower.obj'}, 'groups': ['Phys_Floors', 'Sector_01'], 'transform': {}},
                {'name': 'A01_Blocks_01', 'mesh': {'obj': 'blocks1.obj'}, 'groups': ['Phys_Floors', 'Sector_01'], 'transform': {}},
            ]
            rep_enc = plan_layered_death_zones(
                enc_objs,
                enc_dir,
                policy={'mode': 'layered', 'extra_box_count': 25, 'strict_budget': True},
            )
            self.assertEqual(rep_enc['rejected_count'], 0)
            self.assertEqual(rep_enc['layer_decisions'][0]['decision'], 'enclosed_by_walls')

    def test_cross_sector_height_change_incremental_matches_cold_build(self):
        r_v1 = _make_three_deck_stacked_route(deck_gap=15.0, slab_order='first')
        r_v2 = _make_three_deck_stacked_route(deck_gap=20.0, slab_order='first')
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            inc = root / 'inc'
            cold = root / 'cold'
            self.assertEqual(route_build.build(r_v1, inc, None, 'HeightParity'), 0)
            self.assertEqual(route_build.build(r_v2, inc, None, 'HeightParity', incremental=True), 0)
            self.assertEqual(route_build.build(r_v2, cold, None, 'HeightParity'), 0)

            self.assertEqual(
                (inc / 'manifest.json').read_text(encoding='utf-8'),
                (cold / 'manifest.json').read_text(encoding='utf-8'),
            )
            self.assertEqual(
                (inc / 'death_zones.json').read_text(encoding='utf-8'),
                (cold / 'death_zones.json').read_text(encoding='utf-8'),
            )
            inc_objs = sorted(p.name for p in inc.glob('*.obj'))
            cold_objs = sorted(p.name for p in cold.glob('*.obj'))
            self.assertEqual(inc_objs, cold_objs)
            for name in inc_objs:
                self.assertEqual((inc / name).read_bytes(), (cold / name).read_bytes(), f'mismatch in {name}')


class Phase2BLiveIvpTests(unittest.TestCase):
    """Live retail Gameplay.nmo + IVP verification for Phase 2B vertical fixtures."""

    @classmethod
    def setUpClass(cls) -> None:
        cls.nmo = _find_nmo()
        cls.elements = _find_dir('BALLANCE_ELEMENTS_DIR')
        cls.game = _find_dir('BALLANCE_GAME_DIR', 'BALLANCE_GAME')
        if cls.nmo is None or cls.elements is None or cls.game is None:
            raise unittest.SkipTest('requires NMO, BALLANCE_ELEMENTS_DIR, and BALLANCE_GAME_DIR')

    def _compile_and_pack(self, route: dict, work_dir: Path, name: str) -> tuple[Path, dict]:
        self.assertEqual(route_build.build(route, work_dir, self.elements, name), 0)
        nmo_out = work_dir / f'{name}.nmo'
        release.pack_release(
            work_dir,
            nmo_out,
            Nmo(str(self.nmo)),
            compress=9,
            check=True,
            strict=False,
            block_codes=('shared_shadow_mesh', 'shadow_vertical_overlap', 'shadow_aabb_bleed'),
        )
        dz = json.loads((work_dir / 'death_zones.json').read_text(encoding='utf-8'))
        return nmo_out, dz

    def test_three_deck_0_15_30_and_22_44_anti_skip_tail_polling_and_shadow_clean_in_live_ivp(self):
        with tempfile.TemporaryDirectory(prefix='phase2b-3deck-') as tmp:
            root = Path(tmp)
            for gap in (15.0, 22.0):
                r = _make_three_deck_stacked_route(deck_gap=gap, slab_order='last')
                work = root / f'gap_{int(gap)}'
                nmo_path, dz = self._compile_and_pack(r, work, f'ThreeDeck_{int(gap)}')

                # 1. Zero cross-layer Shadow overlap / AABB bleed!
                self.assertEqual(_check_manifest_shadows(work), [])
                self.assertGreater(dz['inter_layer_box_count'], 0)
                total_m = dz['total_boxes']

                # 2. Legal run: rolls cleanly along upper deck edge, drops through both
                #    drop_shafts (0 -> -gap -> -2*gap), crosses CP, reaches Balloon with 0 falls!
                route_pts = json.loads((work / 'route_points.json').read_text(encoding='utf-8'))
                tr_legal = run_route_probe_ivp(
                    nmo_path,
                    route_pts,
                    frames=4200,
                    nmo_bin=self.nmo,
                    game_dir=self.game,
                    native_waypoints=True,
                )
                self.assertIsNotNone(tr_legal.finished_frame, f'gap={gap}: legal run failed to finish')
                self.assertEqual(tr_legal.falls, [], f'gap={gap}: legal run suffered unexpected fall(s) {tr_legal.falls}')

                # 3. Adversarial diagonal horizontal-speed launch off deck2-hub's open side cliff
                #    (OUTSIDE drop_shaft!) toward deck1-under (Y=-gap), with inter-layer QuaderNN
                #    at the TAIL of DepthTestCubes, swept across a full iterator period!
                lay = route_layout.Layout(r)
                hub2 = next(s for s in lay.main_segments if s['entity_id'].endswith('/deck2-hub'))
                hub2_mid_x = (hub2['start_pos'][0] + hub2['end_pos'][0]) / 2.0
                hub2_mid_z = (hub2['start_pos'][2] + hub2['end_pos'][2]) / 2.0
                # deck1-under sits to the right side (-z or +z depending on right_of(+x) = (0, 1))
                d1_under = next(s for s in lay.main_segments if s['entity_id'].endswith('/deck1-under'))
                d1_cx = (d1_under['start_pos'][0] + d1_under['end_pos'][0]) / 2.0
                d1_cz = (d1_under['start_pos'][2] + d1_under['end_pos'][2]) / 2.0
                launch_wps = [
                    (hub2_mid_x, hub2_mid_z),
                    (d1_cx, d1_cz),
                ]
                # Sweep start_frame across a complete M+1 iterator period to verify EVERY phase catches!
                sweep_span = min(total_m + 1, 10)
                for offset in range(sweep_span):
                    sf = 320 + offset
                    tr_atk = run_route_probe_ivp(
                        nmo_path,
                        launch_wps,
                        frames=sf + 600,
                        start_frame=sf,
                        nmo_bin=self.nmo,
                        game_dir=self.game,
                    )
                    self.assertTrue(
                        tr_atk.falls,
                        f'gap={gap} start_frame={sf}: diagonal launch off deck2-hub missed Ball Off!',
                    )
                    first_fall = tr_atk.falls[0]
                    # Confirm Ball Off triggered STRICTLY ABOVE deck1-under's floor + ball radius!
                    min_y_before_fall = min(
                        (y for fr, _, x, y, z in tr_atk.ball_trace if fr <= first_fall and x > 12.0),
                        default=0.0,
                    )
                    illegal_lower_ball_y = -gap + 2.5
                    self.assertGreater(
                        min_y_before_fall,
                        illegal_lower_ball_y,
                        f'gap={gap} start_frame={sf}: ball touched illegal lower deck '
                        f'(min_y={min_y_before_fall:.2f} <= {illegal_lower_ball_y:.2f}) before Ball Off!',
                    )

    def test_fan_shaft_multi_outlet_and_descending_helix_in_live_ivp(self):
        with tempfile.TemporaryDirectory(prefix='phase2b-fan-helix-') as tmp:
            root = Path(tmp)
            r = _make_fan_shaft_and_helix_route(helix_pitch=-15.0, helix_turns=1.0)
            work = root / 'fan_helix'
            nmo_path, _ = self._compile_and_pack(r, work, 'FanShaft_Helix')
            self.assertEqual(_check_manifest_shadows(work), [])

            # 1. Main path: Wood -> Paper -> fan_shaft (+15u upward exit) -> descending 1-turn helix (-15u) -> CP -> Wood -> Balloon!
            route_pts = json.loads((work / 'route_points.json').read_text(encoding='utf-8'))
            tr_main = run_route_probe_ivp(
                nmo_path,
                route_pts,
                frames=5000,
                nmo_bin=self.nmo,
                game_dir=self.game,
                native_waypoints=True,
            )
            self.assertIsNotNone(tr_main.finished_frame, f'fan_shaft + helix main path failed to finish (falls={tr_main.falls})')
            self.assertEqual(tr_main.falls, [], f'fan_shaft + helix suffered falls: {tr_main.falls}')
            # Confirm ball actually climbed onto the elevated +15u upper deck after the fan_shaft!
            max_y = max(y for _, _, _, y, _ in tr_main.ball_trace)
            self.assertGreater(max_y, 16.0, f'expected Paper ball to climb >= 16u in fan_shaft, got max_y={max_y:.2f}')

            # 2. Lower outlet (rise=0 left branch) pass-through from the same fan_shaft!
            lay = route_layout.Layout(r)
            low_br = next(b for b in lay.branch_records if b['branch_id'] == 'shaft_low_spur')
            shaft_seg = next(s for s in lay.main_segments if s['entity_id'].endswith('/main-shaft'))
            shaft_mid = (
                (shaft_seg['start_pos'][0] + shaft_seg['end_pos'][0]) / 2.0,
                (shaft_seg['start_pos'][2] + shaft_seg['end_pos'][2]) / 2.0,
            )
            # Skirt cleanly INSIDE the 15x15 shaft base floor around the 5x5 center fan grille
            # to take the rise=0 left outlet as Paper without riding the upward wind column!
            low_end = low_br['exit_pos']
            sx0 = shaft_seg['start_pos'][0]
            sz0 = shaft_seg['start_pos'][2]
            sign_z = 1.0 if low_br['entry_pos'][2] >= sz0 else -1.0
            # Keep straight approach waypoints up to shaft entry so ball never cuts the narrow mouth.
            approach_wps = [
                (float(wp[0]), float(wp[1]))
                for wp in route_pts
                if len(wp) == 2 and float(wp[0]) <= sx0 + 0.1 and abs(float(wp[1]) - sz0) < 0.5
            ]
            low_wps = approach_wps + [
                (sx0 + 2.5, sz0),
                (sx0 + 2.5, sz0 + sign_z * 4.5),
                (low_br['entry_pos'][0], sz0 + sign_z * 5.0),
                (low_br['entry_pos'][0], low_br['entry_pos'][2]),
                (low_end[0], low_end[2] - sign_z * 5.0),
            ]
            tr_low = run_route_probe_ivp(
                nmo_path,
                low_wps,
                frames=2200,
                nmo_bin=self.nmo,
                game_dir=self.game,
            )
            self.assertEqual(tr_low.falls, [], f'fan_shaft rise=0 outlet suffered falls: {tr_low.falls}')
            reached_low = any(
                abs(x - low_end[0]) < 8.0 and abs(z - low_end[2]) < 8.0 and y < 4.0
                for _, _, x, y, z in tr_low.ball_trace
            )
            self.assertTrue(reached_low, 'ball did not reach fan_shaft rise=0 lower branch cleanly')


if __name__ == '__main__':
    unittest.main()
