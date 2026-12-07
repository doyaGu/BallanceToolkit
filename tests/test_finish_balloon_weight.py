"""Tests for the finish balloon (PE_Balloon) Stone ball overweight constraint."""

from __future__ import annotations

import io
import json
import sys
import tempfile
import unittest
from contextlib import redirect_stderr
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from ballance.core import project
from ballance.core.nmo import Nmo
from ballance.extract.check import LEVEL_CHECK_RULES, LevelCheckContext, Report
from ballance.game.catalog import (
    FINISH_BALLOON_ALLOWED_BALLS,
    FINISH_BALLOON_FORBIDDEN_BALLS,
    FINISH_BALLOON_PREFERRED_BALLS,
    finish_balloon_ball_error,
)
from ballance.plan.compiler import plan_level_graph
from ballance.plan.graph import PlanFailure, load_level_graph
from ballance.rooms.board import RoomBoard, compile_board
from ballance.rooms.semantics import derive_board_semantics
from ballance.route.build import build
from ballance.route.layout import Layout
from ballance.verify.gates import VERIFICATION_GATES
from ballance.verify.play import read_run
from ballance.verify.report import _play_report, summary as verify_summary, verify


def _base_plan_graph() -> dict:
    return {
        'schema_version': 1,
        'name': 'BalloonGuard',
        'start': {'x': 0, 'z': 0, 'heading': '+x', 'ball': 'Wood'},
        'decks': [{'id': 0, 'y': 0.0}],
        'nodes': [
            {'id': 's1_start', 'kind': 'start', 'sector': 1, 'deck': 0, 'order': 0},
            {'id': 's1_cp', 'kind': 'checkpoint', 'sector': 1, 'deck': 0, 'order': 1},
            {'id': 's2_start', 'kind': 'start', 'sector': 2, 'deck': 0, 'order': 0},
            {'id': 's2_goal', 'kind': 'goal', 'sector': 2, 'deck': 0, 'order': 1},
        ],
        'edges': [
            {
                'id': 'e_s1',
                'from': 's1_start',
                'to': 's1_cp',
                'sector': 1,
                'role': 'main',
                'kind': 'road',
                'params': {'length': 15},
            },
            {
                'id': 'e_s2',
                'from': 's2_start',
                'to': 's2_goal',
                'sector': 2,
                'role': 'main',
                'kind': 'road',
                'params': {'length': 15},
            },
        ],
    }


def _run_finish_check_rule(groups: dict[str, list[dict]], sectors: int) -> list[dict]:
    report = Report()
    ctx = LevelCheckContext(
        level=Path('fixture.nmo'),
        nmo=Nmo('unused'),
        report=report,
        file_version=8,
        names_by_class={},
        groups=groups,
        entities_by_id={},
        name_to_ids={},
        mesh_list=[],
        mesh_vertices={},
        shadow_ids=set(),
        sectors=sectors,
    )
    LEVEL_CHECK_RULES.require('finish_balloon_ball')(ctx)
    return report.items


def _write_play_fixture(folder: Path, steer_csv: str, events: list[tuple[int, str]]) -> None:
    (folder / 'route_points.json').write_text('[[0,0],[10,0]]', encoding='utf-8')
    (folder / 'manifest.json').write_text(
        json.dumps({'scenes': [{'objects': []}]}),
        encoding='utf-8',
    )
    (folder / 'run.log').write_text(
        '\n'.join(
            f'[{frame}] Send Message#1 sends "{event}" to All_Gameplay'
            for frame, event in events
        ),
        encoding='utf-8',
    )
    (folder / 'steer.csv').write_text(steer_csv, encoding='utf-8')


class FinishBalloonWeightTests(unittest.TestCase):
    def test_catalog_spec_and_helper(self) -> None:
        self.assertEqual(FINISH_BALLOON_PREFERRED_BALLS, ('Wood',))
        self.assertEqual(FINISH_BALLOON_ALLOWED_BALLS, ('Wood', 'Paper'))
        self.assertEqual(FINISH_BALLOON_FORBIDDEN_BALLS, ('Stone',))
        for raw in ('Stone', 'stone', 'Ball_Stone'):
            msg = finish_balloon_ball_error(raw)
            self.assertIsNotNone(msg)
            self.assertIn('PE_Balloon', msg)
        for raw in ('Wood', 'Ball_Wood', 'Paper', 'Ball_Paper', None, ''):
            self.assertIsNone(finish_balloon_ball_error(raw))

    def test_route_build_rejects_stone_finish_and_allows_wood_and_paper(self) -> None:
        stone_route = {
            'sectors': [[{'road': 10}, {'trafo': 'stone'}, {'road': 10}]],
        }
        with tempfile.TemporaryDirectory() as tmp:
            out = Path(tmp) / 'stone'
            with self.assertRaisesRegex(ValueError, 'PE_Balloon'):
                build(stone_route, out, None, 'StoneEnd')
            self.assertFalse((out / 'manifest.json').exists())

        stonebox_route = {
            'sectors': [[{'road': 20}, {'module': 'P_Modul_34'}, {'road': 20}]],
        }
        with tempfile.TemporaryDirectory() as tmp:
            out = Path(tmp) / 'stonebox'
            with self.assertRaisesRegex(ValueError, 'PE_Balloon'):
                build(stonebox_route, out, None, 'StoneBoxEnd')

        paper_route = {
            'sectors': [
                [{'road': 10}, {'trafo': 'stone'}, {'road': 10}],
                [{'road': 10}, {'trafo': 'paper'}, {'road': 10}],
            ],
        }
        with tempfile.TemporaryDirectory() as tmp:
            out = Path(tmp) / 'paper'
            stderr = io.StringIO()
            with redirect_stderr(stderr):
                self.assertEqual(build(paper_route, out, None, 'PaperEnd'), 0)
            self.assertIn('reaches the balloon as paper', stderr.getvalue())

        wood_route = {
            'sectors': [
                [{'road': 10}, {'trafo': 'stone'}, {'road': 10}],
                [{'road': 10}, {'trafo': 'wood'}, {'road': 10}],
            ],
        }
        with tempfile.TemporaryDirectory() as tmp:
            out = Path(tmp) / 'wood'
            stderr = io.StringIO()
            with redirect_stderr(stderr):
                self.assertEqual(build(wood_route, out, None, 'WoodEnd'), 0)
            self.assertEqual(stderr.getvalue(), '')

    def test_route_branches_optional_visit_and_alt_main(self) -> None:
        optional_route = {
            'schema_version': 1,
            'sectors': [
                [
                    {'road': 10},
                    {
                        'area': [15, 15],
                        'exit': 'straight',
                        'branches': [
                            {
                                'id': 'alcove',
                                'side': 'left',
                                'role': 'optional',
                                'end_mode': 'deadend',
                                'route': [
                                    {'road': 5},
                                    {'trafo': 'stone'},
                                    {'area': [15, 15]},
                                ],
                            }
                        ],
                    },
                    {'road': 10},
                ],
                [{'road': 10}],
            ],
        }
        with tempfile.TemporaryDirectory() as tmp:
            self.assertEqual(build(optional_route, Path(tmp) / 'opt', None, 'OptStone'), 0)

        visit_route = {
            'sectors': [
                [
                    {'road': 10},
                    {
                        'area': [15, 15],
                        'exit': 'straight',
                        'branches': [
                            {
                                'side': 'left',
                                'visit': True,
                                'route': [{'road': 5}, {'trafo': 'stone'}, {'area': [15, 15]}],
                            }
                        ],
                    },
                    {'road': 10},
                ]
            ],
        }
        with tempfile.TemporaryDirectory() as tmp:
            with self.assertRaisesRegex(ValueError, 'PE_Balloon'):
                build(visit_route, Path(tmp) / 'visit', None, 'VisitStone')

        def _alt_main_route(*, tail: list[dict], join_branches: list[dict] | None = None) -> dict:
            join_node: dict = {'name': 'join_hub', 'area': [20, 20], 'exit': 'straight'}
            if join_branches:
                join_node['branches'] = join_branches
            return {
                'schema_version': 1,
                'sectors': [
                    [
                        {'road': 10},
                        {
                            'name': 'split_hub',
                            'area': [20, 20],
                            'exit': 'straight',
                            'branches': [
                                {
                                    'id': 'stone_alt',
                                    'side': 'right',
                                    'role': 'alt_main',
                                    'to': 'join_hub',
                                    'route': [
                                        {'road': 15},
                                        {'turn': 'left'},
                                        {'road': 10},
                                        {'trafo': 'stone'},
                                        {'road': 15},
                                        {'turn': 'left'},
                                        {'road': 15},
                                    ],
                                }
                            ],
                        },
                        {'road': 25},
                        join_node,
                        *tail,
                    ]
                ]
            }

        self.assertTrue(
            any(
                'stone_alt' in msg
                for msg in Layout(_alt_main_route(tail=[{'road': 10}])).finish_balloon_errors()
            )
        )
        # A plain visit reward spur after rejoin carries no trafo and must not mask stone_alt.
        reward_spur = [{'side': 'left', 'visit': True, 'route': [{'road': 10}]}]
        self.assertTrue(
            Layout(
                _alt_main_route(tail=[{'road': 10}], join_branches=reward_spur)
            ).finish_balloon_errors()
        )
        # A wood trafo on the main track after rejoin turns stone_alt back before PE_Balloon.
        self.assertEqual(
            Layout(
                _alt_main_route(tail=[{'road': 5}, {'trafo': 'wood'}, {'road': 10}])
            ).finish_balloon_errors(),
            [],
        )

    def test_planner_rejects_stone_at_goal_spine_and_overrides(self) -> None:
        g_edge = _base_plan_graph()
        g_edge['edges'][1]['ball'] = 'Stone'
        with self.assertRaises(PlanFailure) as ctx:
            load_level_graph(g_edge)
        self.assertEqual(ctx.exception.kind, 'invalid_constraint')

        g_start = _base_plan_graph()
        g_start['start']['ball'] = 'Stone'
        with self.assertRaises(PlanFailure) as ctx:
            load_level_graph(g_start)
        self.assertEqual(ctx.exception.kind, 'invalid_constraint')

        g_trafo = _base_plan_graph()
        g_trafo['nodes'].append(
            {'id': 's1_stone', 'kind': 'trafo', 'trafo': 'Stone', 'sector': 1, 'deck': 0, 'order': 1}
        )
        g_trafo['nodes'][1]['order'] = 2
        with self.assertRaises(PlanFailure) as ctx:
            load_level_graph(g_trafo)
        self.assertEqual(ctx.exception.kind, 'invalid_constraint')

        # Adding a Wood trafo in sector 2 resolves it.
        g_ok = json.loads(json.dumps(g_trafo))
        g_ok['nodes'].append(
            {'id': 's2_wood', 'kind': 'trafo', 'trafo': 'Wood', 'sector': 2, 'deck': 0, 'order': 1}
        )
        g_ok['nodes'][3]['order'] = 2
        g_ok['edges'] = [
            {
                'id': 'e_s1_a',
                'from': 's1_start',
                'to': 's1_stone',
                'sector': 1,
                'role': 'main',
                'kind': 'road',
                'params': {'length': 10},
            },
            {
                'id': 'e_s1_b',
                'from': 's1_stone',
                'to': 's1_cp',
                'sector': 1,
                'role': 'main',
                'kind': 'road',
                'ball': 'Stone',
                'params': {'length': 10},
            },
            {
                'id': 'e_s2_a',
                'from': 's2_start',
                'to': 's2_wood',
                'sector': 2,
                'role': 'main',
                'kind': 'road',
                'ball': 'Stone',
                'params': {'length': 10},
            },
            {
                'id': 'e_s2_b',
                'from': 's2_wood',
                'to': 's2_goal',
                'sector': 2,
                'role': 'main',
                'kind': 'road',
                'ball': 'Wood',
                'params': {'length': 10},
            },
        ]
        planned = plan_level_graph(g_ok)
        self.assertEqual(Layout(planned.route).last_ball, 'Wood')

        # Overriding the final Wood trafo back to Stone must fail Tier-2 verification.
        g_override = json.loads(json.dumps(g_ok))
        g_override['overrides'] = {'s2_wood': {'set': {'trafo': 'Stone'}}}
        with self.assertRaises(PlanFailure) as ctx:
            plan_level_graph(g_override)
        self.assertEqual(ctx.exception.kind, 'invalid_constraint')
        self.assertIn('PE_Balloon', str(ctx.exception))

    def test_rooms_semantics_and_compile_board_guard(self) -> None:
        board = RoomBoard('StoneOnlyRoom', start_ball='Stone')
        board.set_sector(1)
        board.add_tile('START', 0.0, 0.0, 0.0, size=7.5)
        board.add_tile('GOAL', 7.5, 0.0, 0.0, size=7.5)
        board.set_start('START', '+x')
        board.set_goal('GOAL', '+x')
        board.connect('START', 'GOAL', '+x', 'open', sector=1)

        sem = derive_board_semantics(board)
        self.assertEqual(sem['goal_allowed_balls'], ['Wood', 'Paper'])
        self.assertEqual(sem['goal_forbidden_balls'], ['Stone'])
        self.assertEqual(sem['goal_preferred_balls'], ['Wood'])

        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            elements = root / 'elements'
            elements.mkdir()
            out = root / 'out'
            with self.assertRaisesRegex(ValueError, 'PE_Balloon'):
                compile_board(board, out, elements, Path('unused-nmo'))
            self.assertFalse(out.exists())

    def test_level_check_rule_flags_unrecovered_stone_trafo(self) -> None:
        bad = _run_finish_check_rule(
            {
                'PE_Levelende': [{'name': 'PE_Balloon_01'}],
                'Sector_01': [{'name': 'P_Trafo_Stone_01'}],
                'Sector_02': [],
            },
            sectors=2,
        )
        self.assertEqual([item['code'] for item in bad], ['finish_balloon_stone_risk'])
        self.assertEqual(bad[0]['severity'], 'warning')

        recovered_later = _run_finish_check_rule(
            {
                'PE_Levelende': [{'name': 'PE_Balloon_01'}],
                'Sector_01': [{'name': 'P_Trafo_Stone_01'}],
                'Sector_02': [{'name': 'P_Trafo_Wood_01'}],
            },
            sectors=2,
        )
        self.assertEqual(recovered_later, [])

        recovered_same_paper = _run_finish_check_rule(
            {
                'PE_Levelende': [{'name': 'PE_Balloon_01'}],
                'Sector_01': [{'name': 'P_Trafo_Stone_01'}, {'name': 'P_Trafo_Paper_01'}],
            },
            sectors=1,
        )
        self.assertEqual(recovered_same_paper, [])

        no_stone = _run_finish_check_rule(
            {
                'PE_Levelende': [{'name': 'PE_Balloon_01'}],
                'Sector_01': [{'name': 'P_Trafo_Wood_01'}],
            },
            sectors=1,
        )
        self.assertEqual(no_stone, [])

    def test_play_report_and_verify_gate_reject_stone_finish(self) -> None:
        self.assertIn('finish_balloon', VERIFICATION_GATES)
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            _write_play_fixture(
                folder,
                'frame,x,y,z,speed,next,up,down,left,right,object_id,object_name\n'
                '360,0,0,0,0,0,0,0,0,0,10,Ball_Wood\n'
                '500,10,0,0,1,1,0,0,0,0,11,Ball_Stone\n',
                [(500, 'Level_Finish')],
            )
            stone_play = read_run(folder, 1000)
            self.assertEqual(stone_play.finish_ball, 'Stone')
            stone_rep = _play_report(stone_play, folder, 1)
            self.assertEqual(stone_rep['status'], 'failed')
            self.assertEqual(stone_rep['finish_ball'], 'Stone')
            self.assertIn('PE_Balloon', stone_rep['finish_ball_error'])
            lines = verify_summary({'status': 'failed', 'checks': {'play': stone_rep}})
            self.assertTrue(any('PE_Balloon' in line for line in lines))

            for entity, expected in (('Ball_Wood', 'Wood'), ('Ball_Paper', 'Paper')):
                _write_play_fixture(
                    folder,
                    'frame,x,y,z,speed,next,up,down,left,right,object_id,object_name\n'
                    f'360,0,0,0,0,0,0,0,0,0,10,{entity}\n'
                    f'500,10,0,0,1,1,0,0,0,0,10,{entity}\n',
                    [(500, 'Level_Finish')],
                )
                ok_play = read_run(folder, 1000)
                self.assertEqual(ok_play.finish_ball, expected)
                ok_rep = _play_report(ok_play, folder, 1)
                self.assertEqual(ok_rep['status'], 'passed')
                self.assertIsNone(ok_rep['finish_ball_error'])

        # Static verify() gate catches a Stone-ending route snapshot even without --play.
        with tempfile.TemporaryDirectory() as tmp:
            out = Path(tmp) / 'built'
            build({'sectors': [[{'road': 10}], [{'road': 10}]]}, out, None, 'Clean')
            report_ok = verify(out, Nmo('unused'))
            self.assertEqual(report_ok['checks']['finish_balloon']['status'], 'passed')
            self.assertEqual(report_ok['checks']['finish_balloon']['ball'], 'Wood')

            stone_snapshot = {
                'sectors': [[{'road': 10}, {'trafo': 'stone'}, {'road': 10}]],
            }
            (out / project.ROUTE_SNAPSHOT).write_text(
                json.dumps(stone_snapshot),
                encoding='utf-8',
            )
            report_bad = verify(out, Nmo('unused'))
            self.assertEqual(report_bad['checks']['finish_balloon']['status'], 'failed')
            self.assertEqual(report_bad['checks']['finish_balloon']['ball'], 'Stone')
            self.assertEqual(report_bad['status'], 'failed')


if __name__ == '__main__':
    unittest.main()
