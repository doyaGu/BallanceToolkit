"""Tests and negative mutation controls for the structural NMO dual-run comparator."""

from __future__ import annotations

import copy
import json
import os
import shutil
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from ballance.core import project as core_project
from ballance.core.nmo import Nmo
from ballance.route import build as route_build
from ballance.verify.compare import (
    _canonical_mesh_signature,
    _canonicalize_behavior_dump,
    compare_nmo,
    compare_snapshots,
    snapshot_nmo,
)


def _find_nmo() -> str | None:
    env_nmo = os.environ.get('NMO')
    if env_nmo and Path(env_nmo).is_file():
        return env_nmo
    found = shutil.which('nmo')
    return found


def _make_mesh_dict(
    verts: list[tuple[tuple[float, float, float], tuple[float, float, float], tuple[float, float]]],
    indices: list[int],
    mat_ids: list[int],
    face_mat_idxs: list[int],
) -> dict:
    return {
        'id': 10,
        'name': 'TestMesh',
        'fields': [
            {
                'name': 'vertices',
                'items': [
                    {
                        'fields': [
                            {'name': 'position', 'value': f'({p[0]}, {p[1]}, {p[2]})'},
                            {'name': 'normal', 'value': f'({n[0]}, {n[1]}, {n[2]})'},
                            {'name': 'uv', 'value': f'({uv[0]}, {uv[1]})'},
                        ]
                    }
                    for p, n, uv in verts
                ],
            },
            {
                'name': 'faces',
                'items': [
                    {'fields': [{'name': 'material_group_idx', 'value': m}]}
                    for m in face_mat_idxs
                ],
            },
            {'name': 'face_vertex_indices', 'items': list(indices)},
            {
                'name': 'material_groups',
                'items': [{'fields': [{'name': 'material', 'value': mid}]} for mid in mat_ids],
            },
        ],
    }


def _pack_from_dir(nmo: Nmo, work_dir: Path, out_nmo: Path, *, compress: int = 9) -> None:
    raw = work_dir / '_raw.nmo'
    nmo.run('patch', 'apply', '--project', str(work_dir / 'manifest.json'), '-o', str(raw))
    nmo.run('convert', 'copy', '--compress', str(compress), '--validate', '-o', str(out_nmo), str(raw))


def _attach_simple_script(
    nmo_exe: str,
    src_nmo: Path,
    dst_nmo: Path,
    *,
    owner_name: str,
    target_name: str,
    position: tuple[float, float, float],
    script_name: str = 'Test_Script',
    add_link: bool = True,
) -> None:
    """Attach a minimal stock Virtools 2.1 Set Position script using nmo patch apply."""
    nmo = Nmo(nmo_exe)
    objs = nmo.data('object', 'list', str(src_nmo))['objects']
    by_name = {o['name']: int(o['id']) for o in objs}
    owner_id = by_name[owner_name]
    target_id = by_name[target_name]

    ops: list[dict] = [
        {'op': 'add_graph', 'behavior_id': owner_id, 'name': script_name},
        {
            'op': 'set_attributes',
            'target_operation': 1,
            'target_handle': 'node',
            'kind': 'behavior',
            'flags': 0x0002 | 0x4000,
            'has_activity': True,
            'activity_flags': 0x0001 | 0x0040,
        },
        {
            'op': 'add_io',
            'behavior_operation': 1,
            'behavior_handle': 'node',
            'kind': 'input',
            'name': 'Start',
        },
        {
            'op': 'add_node',
            'behavior_operation': 1,
            'behavior_handle': 'node',
            'guid': 'E456E78A-456789AA',
            'name': 'Move Node',
        },
        {
            'op': 'set_parameter_value',
            'parameter_operation': 4,
            'parameter_handle': 'target',
            'value': f'object:{target_id}',
        },
        {
            'op': 'set_parameter_value',
            'parameter_operation': 4,
            'parameter_handle': 'input_param:Position',
            'value': f'{position[0]:.4f},{position[1]:.4f},{position[2]:.4f}',
        },
    ]
    if add_link:
        ops.append(
            {
                'op': 'add_behavior_link',
                'parent_operation': 1,
                'parent_handle': 'node',
                'from_operation': 3,
                'from_handle': 'io',
                'to_operation': 4,
                'to_handle': 'input:In',
            }
        )

    with tempfile.TemporaryDirectory() as tmp:
        plan_path = Path(tmp) / 'plan.json'
        plan_path.write_text(
            json.dumps(
                {
                    'version': 2,
                    'input': str(src_nmo),
                    'output': str(dst_nmo),
                    'operations': ops,
                },
                indent=2,
            )
            + '\n',
            encoding='utf-8',
        )
        res = subprocess.run(
            [nmo_exe, 'patch', 'apply', str(plan_path)],
            capture_output=True,
            text=True,
         encoding='utf-8', errors='replace')
        if res.returncode != 0:
            raise RuntimeError(f'nmo patch apply failed: {res.stderr or res.stdout}')


class StructuralComparatorUnitTests(unittest.TestCase):
    def test_canonical_mesh_signature_ignores_vertex_order_but_catches_winding_pos_and_material(self):
        ident = [
            1.0, 0.0, 0.0, 0.0,
            0.0, 1.0, 0.0, 0.0,
            0.0, 0.0, 1.0, 0.0,
            0.0, 0.0, 0.0, 1.0,
        ]
        obj_by_id = {100: ('Floor_Top_Flat', 'CKMaterial'), 101: ('Floor_Wood', 'CKMaterial')}
        v0 = ((0.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0))
        v1 = ((5.0, 0.0, 0.0), (0.0, 1.0, 0.0), (1.0, 0.0))
        v2 = ((0.0, 0.0, 5.0), (0.0, 1.0, 0.0), (0.0, 1.0))

        base = _canonical_mesh_signature(_make_mesh_dict([v0, v1, v2], [0, 1, 2], [100], [0]), ident, obj_by_id)
        # Reordered vertex buffer + cyclic index shift -> identical canonical triangle soup
        reordered = _canonical_mesh_signature(
            _make_mesh_dict([v2, v0, v1], [1, 2, 0], [100], [0]), ident, obj_by_id
        )
        self.assertEqual(base['triangle_soup_sha256'], reordered['triangle_soup_sha256'])

        # Flipped winding (0, 2, 1) -> caught!
        flipped = _canonical_mesh_signature(_make_mesh_dict([v0, v1, v2], [0, 2, 1], [100], [0]), ident, obj_by_id)
        self.assertNotEqual(base['triangle_soup_sha256'], flipped['triangle_soup_sha256'])

        # Vertex shifted by 0.01u -> caught!
        v1_moved = ((5.01, 0.0, 0.0), (0.0, 1.0, 0.0), (1.0, 0.0))
        shifted = _canonical_mesh_signature(_make_mesh_dict([v0, v1_moved, v2], [0, 1, 2], [100], [0]), ident, obj_by_id)
        self.assertNotEqual(base['triangle_soup_sha256'], shifted['triangle_soup_sha256'])

        # Material changed -> caught!
        retextured = _canonical_mesh_signature(_make_mesh_dict([v0, v1, v2], [0, 1, 2], [101], [0]), ident, obj_by_id)
        self.assertNotEqual(base['materials'], retextured['materials'])
        self.assertNotEqual(base['triangle_soup_sha256'], retextured['triangle_soup_sha256'])

    def test_behavior_dump_canonicalizer_ignores_volatile_ids_but_catches_targets_params_and_flows(self):
        dump_a = """
Train_Line1_NS Shuttle [#689] (Script)  io:1/0
  Decoded Values:
    local 0: Time [Time] = 1587.3 ms
    local 7: Target [CK3dEntity] = #223 (Train_Line1_NS)
├── Leg 0 Move [#717] (BB: Set Position)  io:1/1  pIn:3

Execution Flow: Train_Line1_NS Shuttle#689
  Train_Line1_NS Shuttle#689.Start -> Leg 0 Move#717.In  (delay: 1)

Data Flow: Train_Line1_NS Shuttle#689
  Train_Line1_NS Shuttle#689.Target (local = #223 (Train_Line1_NS)) -> Leg 0 Move#717.Target  [CK3dEntity]
"""
        dump_shifted_ids = (
            dump_a.replace('#689', '#991')
            .replace('#717', '#995')
            .replace('#223', '#444')
            .replace('local 7:', 'local 12:')
        )
        self.assertEqual(
            _canonicalize_behavior_dump(dump_a),
            _canonicalize_behavior_dump(dump_shifted_ids),
        )

        # Target rebound -> caught!
        dump_wrong_target = dump_a.replace('(Train_Line1_NS)', '(Train_Express_3F)')
        self.assertNotEqual(
            _canonicalize_behavior_dump(dump_a),
            _canonicalize_behavior_dump(dump_wrong_target),
        )

        # Delay changed -> caught!
        dump_wrong_delay = dump_a.replace('(delay: 1)', '(delay: 2)')
        self.assertNotEqual(
            _canonicalize_behavior_dump(dump_a),
            _canonicalize_behavior_dump(dump_wrong_delay),
        )

        # Parameter changed -> caught!
        dump_wrong_time = dump_a.replace('1587.3 ms', '1500.0 ms')
        self.assertNotEqual(
            _canonicalize_behavior_dump(dump_a),
            _canonicalize_behavior_dump(dump_wrong_time),
        )


class StructuralComparatorLiveNmoMutationTests(unittest.TestCase):
    """End-to-end tests building real Virtools v8 .nmo artifacts and asserting
    100% detection across every structural mutation category."""

    @classmethod
    def setUpClass(cls) -> None:
        cls.nmo_exe = _find_nmo()
        if not cls.nmo_exe:
            raise unittest.SkipTest('nmo CLI not available')
        cls.nmo = Nmo(cls.nmo_exe)

    def _build_base_project(self, work_dir: Path) -> None:
        route = {
            'start': {'heading': '+x'},
            'sectors': [
                [
                    {'road': 15},
                    {
                        'area': [15, 15],
                        'elements': [{'kind': 'P_Extra_Point', 'at': [7.5, 0.0]}],
                    },
                ],
                [
                    {'road': 15},
                ],
            ],
        }
        rc = route_build.build(route, work_dir, None, 'CompareFixture')
        self.assertEqual(rc, 0)

    def test_repack_and_object_reordering_compare_equal(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            proj_a = root / 'a'
            proj_b = root / 'b'
            self._build_base_project(proj_a)
            shutil.copytree(proj_a, proj_b)

            # Reverse scene object order in manifest_b so numeric Virtools IDs shift completely
            mpath = proj_b / 'manifest.json'
            mdoc = json.loads(mpath.read_text(encoding='utf-8'))
            mdoc['scenes'][0]['objects'].reverse()
            mpath.write_text(json.dumps(mdoc, indent=2) + '\n', encoding='utf-8')

            nmo_a = root / 'a.nmo'
            nmo_b = root / 'b.nmo'
            _pack_from_dir(self.nmo, proj_a, nmo_a, compress=9)
            _pack_from_dir(self.nmo, proj_b, nmo_b, compress=1)

            rep = compare_nmo(nmo_a, nmo_b, self.nmo)
            self.assertTrue(rep.equal, rep.format_report())

    def test_negative_mutations_achieve_100_percent_detection(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            base_dir = root / 'base'
            self._build_base_project(base_dir)
            base_nmo = root / 'base.nmo'
            _pack_from_dir(self.nmo, base_dir, base_nmo)
            base_snap = snapshot_nmo(base_nmo, self.nmo)

            def _run_mutation(tag: str, mutator, expected_categories: set[str]) -> None:
                mdir = root / f'mut_{tag}'
                shutil.copytree(base_dir, mdir)
                mutator(mdir)
                mnmo = root / f'mut_{tag}.nmo'
                _pack_from_dir(self.nmo, mdir, mnmo)
                rep = compare_snapshots(
                    base_snap,
                    snapshot_nmo(mnmo, self.nmo),
                    reference_label='base',
                    candidate_label=tag,
                )
                self.assertFalse(rep.equal, f'mutation {tag!r} was NOT detected!')
                seen_cats = {d.category for d in rep.diffs}
                self.assertTrue(
                    expected_categories.issubset(seen_cats),
                    f'mutation {tag!r}: expected categories {expected_categories}, got {seen_cats}\n{rep.format_report()}',
                )

            # 1. Broken group membership (drop A01_Floor_01 from Phys_Floors)
            def _mut_group(d: Path) -> None:
                mp = d / 'manifest.json'
                doc = json.loads(mp.read_text(encoding='utf-8'))
                for obj in doc['scenes'][0]['objects']:
                    if 'Phys_Floors' in obj.get('groups', []):
                        obj['groups'] = [g for g in obj['groups'] if g != 'Phys_Floors']
                        break
                mp.write_text(json.dumps(doc, indent=2) + '\n', encoding='utf-8')

            _run_mutation('drop_group_member', _mut_group, {'group'})

            # 2. Shifted checkpoint transform
            def _mut_checkpoint(d: Path) -> None:
                mp = d / 'manifest.json'
                doc = json.loads(mp.read_text(encoding='utf-8'))
                for obj in doc['scenes'][0]['objects']:
                    if obj['name'] == 'PC_TwoFlames_01':
                        obj['transform']['position'][0] += 0.25
                        break
                mp.write_text(json.dumps(doc, indent=2) + '\n', encoding='utf-8')

            _run_mutation('shift_checkpoint', _mut_checkpoint, {'checkpoint', 'transform'})

            # 3. Shifted element entity transform
            def _mut_transform(d: Path) -> None:
                mp = d / 'manifest.json'
                doc = json.loads(mp.read_text(encoding='utf-8'))
                for obj in doc['scenes'][0]['objects']:
                    if obj['name'].startswith('P_Extra_Point_'):
                        obj['transform']['position'][2] += 0.15
                        break
                mp.write_text(json.dumps(doc, indent=2) + '\n', encoding='utf-8')

            _run_mutation('shift_element', _mut_transform, {'transform'})

            # 4. Flipped visibility on hidden fall zone Quader01
            def _mut_visibility(d: Path) -> None:
                mp = d / 'manifest.json'
                doc = json.loads(mp.read_text(encoding='utf-8'))
                for obj in doc['scenes'][0]['objects']:
                    if obj['name'] == 'Quader01':
                        obj['visible'] = True
                        break
                mp.write_text(json.dumps(doc, indent=2) + '\n', encoding='utf-8')

            _run_mutation('flip_visibility', _mut_visibility, {'visibility'})

            # 5. Perturbed vertex on sector1 floor OBJ mesh
            def _mut_mesh(d: Path) -> None:
                obj_path = next(d.glob('sector1*.obj'))
                lines = obj_path.read_text(encoding='utf-8').splitlines()
                changed = False
                for i, line in enumerate(lines):
                    if line.startswith('v '):
                        parts = line.split()
                        parts[2] = f'{float(parts[2]) + 0.05:.6f}'
                        lines[i] = ' '.join(parts)
                        changed = True
                        break
                self.assertTrue(changed)
                obj_path.write_text('\n'.join(lines) + '\n', encoding='utf-8')

            _run_mutation('perturb_mesh_vertex', _mut_mesh, {'mesh'})

            # 6. Script target / parameter / link mutations on real Virtools scripts
            scripted_a = root / 'scripted_a.nmo'
            scripted_a_reordered = root / 'scripted_a_reordered.nmo'
            scripted_wrong_target = root / 'scripted_wrong_target.nmo'
            scripted_wrong_param = root / 'scripted_wrong_param.nmo'
            scripted_missing_link = root / 'scripted_missing_link.nmo'

            _attach_simple_script(
                self.nmo_exe,
                base_nmo,
                scripted_a,
                owner_name='P_Extra_Point_01',
                target_name='P_Extra_Point_01',
                position=(1.0, 2.0, 3.0),
            )
            # Positive control: attach identical script to an ID-shifted repackaged level -> MUST MATCH!
            reordered_dir = root / 'reordered'
            shutil.copytree(base_dir, reordered_dir)
            mpath = reordered_dir / 'manifest.json'
            mdoc = json.loads(mpath.read_text(encoding='utf-8'))
            mdoc['scenes'][0]['objects'].reverse()
            mpath.write_text(json.dumps(mdoc, indent=2) + '\n', encoding='utf-8')
            reordered_nmo = root / 'reordered.nmo'
            _pack_from_dir(self.nmo, reordered_dir, reordered_nmo)
            _attach_simple_script(
                self.nmo_exe,
                reordered_nmo,
                scripted_a_reordered,
                owner_name='P_Extra_Point_01',
                target_name='P_Extra_Point_01',
                position=(1.0, 2.0, 3.0),
            )
            rep_same_script = compare_nmo(scripted_a, scripted_a_reordered, self.nmo)
            self.assertTrue(rep_same_script.equal, rep_same_script.format_report())

            # Negative control 6a: wrong target object
            _attach_simple_script(
                self.nmo_exe,
                base_nmo,
                scripted_wrong_target,
                owner_name='P_Extra_Point_01',
                target_name='PC_TwoFlames_01',
                position=(1.0, 2.0, 3.0),
            )
            rep_wt = compare_nmo(scripted_a, scripted_wrong_target, self.nmo)
            self.assertFalse(rep_wt.equal)
            self.assertIn('script', {d.category for d in rep_wt.diffs})

            # Negative control 6b: wrong position parameter value
            _attach_simple_script(
                self.nmo_exe,
                base_nmo,
                scripted_wrong_param,
                owner_name='P_Extra_Point_01',
                target_name='P_Extra_Point_01',
                position=(1.0, 2.5, 3.0),
            )
            rep_wp = compare_nmo(scripted_a, scripted_wrong_param, self.nmo)
            self.assertFalse(rep_wp.equal)
            self.assertIn('script', {d.category for d in rep_wp.diffs})

            # Negative control 6c: missing execution link
            _attach_simple_script(
                self.nmo_exe,
                base_nmo,
                scripted_missing_link,
                owner_name='P_Extra_Point_01',
                target_name='P_Extra_Point_01',
                position=(1.0, 2.0, 3.0),
                add_link=False,
            )
            rep_ml = compare_nmo(scripted_a, scripted_missing_link, self.nmo)
            self.assertFalse(rep_ml.equal)
            self.assertIn('script', {d.category for d in rep_ml.diffs})

            # Negative control 6d: script attached to different owner entity
            scripted_wrong_owner = root / 'scripted_wrong_owner.nmo'
            _attach_simple_script(
                self.nmo_exe,
                base_nmo,
                scripted_wrong_owner,
                owner_name='PC_TwoFlames_01',
                target_name='P_Extra_Point_01',
                position=(1.0, 2.0, 3.0),
            )
            rep_wo = compare_nmo(scripted_a, scripted_wrong_owner, self.nmo)
            self.assertFalse(rep_wo.equal)
            self.assertIn('script', {d.category for d in rep_wo.diffs})


if __name__ == '__main__':
    unittest.main()
