"""Unified data-driven CLI entrypoint for the Ballance toolchain (`python3 -m ballance`).

Every subcommand is registered in `CLI_COMMANDS` with consistent global defaults
(`--nmo` -> `$NMO`, `--game` -> `$BALLANCE`, `--json`), uniform exit codes, and
a declarative `pipeline` runner chaining `plan -> build -> pack -> check -> verify`.
"""

from __future__ import annotations

import argparse
import contextlib
import io
import json
import os
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Callable

from .core import project
from .core.nmo import Nmo
from .core.registry import Registry
from .extract.check import LEVEL_CHECK_RULES, check as level_check
from .game.scripts import script_catalog
from .plan import (
    BRANCH_EMITTERS,
    MAIN_EDGE_EMITTERS,
    NODE_EMITTERS,
    PLAN_CATALOG,
    load_calibration,
    plan_level_graph,
    planner_identity,
)
from .rooms import LINK_EMITTERS, ROOM_CATALOG
from .route.adapters.dispatch import PIECE_REGISTRY
from .route.build import build as build_route
from .route.gltf_import import ANCHOR_PREFIXES, GLTF_RULES, ROLE_PREFIXES
from .route.ir.specs import PIECE_CATALOG
from .verify.compare import compare_nmo
from .verify.gates import VERIFICATION_GATES
from .verify.report import summary as verify_summary, verify as verify_level, write as write_report
from .view.diagnostic_export import (
    ALL_DIAGNOSTIC_LAYERS,
    DEFAULT_DIAGNOSTIC_LAYERS,
    DIAGNOSTIC_LAYER_BUILDERS,
    export_diagnostic_glb,
)


@dataclass(frozen=True)
class CliCommand:
    name: str
    help: str
    configure: Callable[[argparse.ArgumentParser], None]
    handler: Callable[[argparse.Namespace], int]


CLI_COMMANDS: Registry[CliCommand] = Registry('ballance_cli_command')


def _resolve_nmo(value: str | None) -> Nmo:
    candidate = value or os.environ.get('NMO') or os.environ.get('NMO_BIN')
    return Nmo(candidate) if candidate else Nmo()


def _resolve_game(value: str | None) -> Path | None:
    candidate = value or os.environ.get('BALLANCE') or os.environ.get('BALLANCE_GAME_DIR')
    return Path(candidate) if candidate else None


def _emit(payload: Any, *, as_json: bool, text_lines: list[str] | None = None) -> None:
    if as_json:
        print(json.dumps(payload, indent=2, ensure_ascii=False))
        return
    if text_lines is not None:
        for line in text_lines:
            print(line)
    else:
        print(json.dumps(payload, indent=2, ensure_ascii=False))


def _configure_catalog(parser: argparse.ArgumentParser) -> None:
    parser.add_argument(
        'section',
        nargs='?',
        default='all',
        choices=('all', 'pieces', 'rooms', 'plan', 'calibration', 'gltf', 'scripts', 'checks', 'gates'),
        help='Declarative catalog section to inspect',
    )
    parser.add_argument('--json', action='store_true', help='Emit machine-readable JSON')


def _run_catalog(args: argparse.Namespace) -> int:
    sections: dict[str, Any] = {
        'pieces': {
            'kinds': list(PIECE_CATALOG.all_kinds()),
            'registered_handlers': list(PIECE_REGISTRY.names()),
            'categories': sorted({s.category for s in PIECE_CATALOG.specs.values()}),
        },
        'rooms': {
            'link_kinds': list(ROOM_CATALOG.link_kinds()),
            'registered_emitters': list(LINK_EMITTERS.names()),
            'chute_kinds': sorted(ROOM_CATALOG.chutes.keys()),
        },
        'plan': {
            'node_kinds': list(PLAN_CATALOG.node_kinds),
            'edge_roles': list(PLAN_CATALOG.edge_roles),
            'edge_kinds': list(PLAN_CATALOG.edge_kinds),
            'branch_archetypes': list(PLAN_CATALOG.branch_archetype_names),
            'registered_node_emitters': list(NODE_EMITTERS.names()),
            'registered_main_edge_emitters': list(MAIN_EDGE_EMITTERS.names()),
            'registered_branch_emitters': list(BRANCH_EMITTERS.names()),
            'identity': planner_identity(),
        },
        'calibration': load_calibration(),
        'gltf': {
            'anchor_prefixes': [prefix for prefix, _ in ANCHOR_PREFIXES],
            'role_prefixes': [item['prefix'] for item in ROLE_PREFIXES],
            'texture_policy': dict(GLTF_RULES['texture_policy']),
            'default_diagnostic_layers': list(DEFAULT_DIAGNOSTIC_LAYERS),
            'all_diagnostic_layers': list(ALL_DIAGNOSTIC_LAYERS),
            'registered_layer_builders': list(DIAGNOSTIC_LAYER_BUILDERS.names()),
        },
        'scripts': script_catalog(),
        'checks': {'rules': list(LEVEL_CHECK_RULES.names())},
        'gates': {'gates': list(VERIFICATION_GATES.names())},
    }
    payload = sections if args.section == 'all' else {args.section: sections[args.section]}
    lines = [
        f'{name}: {len(value) if isinstance(value, (list, dict)) else value}'
        for name, value in payload.items()
    ]
    _emit(payload, as_json=args.json, text_lines=lines if not args.json and args.section == 'all' else None)
    return 0


def _configure_plan(parser: argparse.ArgumentParser) -> None:
    parser.add_argument('graph', type=Path, help='Input level_graph.json path')
    parser.add_argument('-o', '--out', type=Path, help='Output route.json path')
    parser.add_argument('--max-expansions', type=int, default=4000)
    parser.add_argument('--json', action='store_true')


def _run_plan(args: argparse.Namespace) -> int:
    result = plan_level_graph(args.graph, max_expansions=args.max_expansions)
    if args.out is not None:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        project.write_json(args.out, result.route)
    payload = {
        'graph_sha256': result.graph_sha256,
        'planner_meta': result.planner_meta,
        'sectors': len(result.route.get('sectors', [])),
        'routed_corridors': sorted(result.corridors.keys()),
        'out': str(args.out) if args.out else None,
    }
    _emit(
        payload,
        as_json=args.json,
        text_lines=[
            f'planned {payload["sectors"]} sector(s), graph={result.graph_sha256[:12]}'
            + (f' -> {args.out}' if args.out else '')
        ],
    )
    return 0


def _configure_build(parser: argparse.ArgumentParser) -> None:
    parser.add_argument('route', type=Path, help='Input route.json path')
    parser.add_argument('-o', '--out', type=Path, required=True, help='Output project directory')
    parser.add_argument('--name', help='Level name for manifest (default: output folder name)')
    parser.add_argument('--elements', type=Path, help='Extracted native elements directory')
    parser.add_argument('--game', type=Path, help='Ballance installation directory (default: $BALLANCE)')
    parser.add_argument('--nmo', help='Path to nmo CLI (default: $NMO)')
    parser.add_argument('--pack', type=Path, help='Optional release .nmo output path')
    parser.add_argument('--compress', type=int, default=9)
    parser.add_argument('--strict', action='store_true')
    parser.add_argument('--json', action='store_true')


def _invoke_build(
    route_source: dict[str, Any] | Path,
    out_dir: Path,
    elements: Path | None,
    name: str,
    *,
    game: Path | None,
    nmo: Nmo | None,
    quiet_stdout: bool,
) -> Path:
    if quiet_stdout:
        with contextlib.redirect_stdout(io.StringIO()):
            rc = build_route(route_source, out_dir, elements, name, game=game, nmo=nmo)
    else:
        rc = build_route(route_source, out_dir, elements, name, game=game, nmo=nmo)
    if rc != 0:
        raise RuntimeError(f'route build failed with exit code {rc}')
    return out_dir.resolve() / 'manifest.json'


def _run_build(args: argparse.Namespace) -> int:
    game = _resolve_game(str(args.game) if args.game else None)
    nmo = _resolve_nmo(args.nmo) if (args.nmo or args.pack or game) else None
    name = args.name or args.out.name
    manifest = _invoke_build(
        args.route,
        args.out,
        args.elements,
        name,
        game=game,
        nmo=nmo,
        quiet_stdout=args.json,
    )
    payload: dict[str, Any] = {'manifest': str(manifest), 'out': str(args.out.resolve())}
    if args.pack is not None:
        pack_nmo = nmo or _resolve_nmo(args.nmo)
        payload['pack'] = project.pack_release(
            args.out, args.pack, pack_nmo, compress=args.compress, strict=args.strict
        )
    _emit(payload, as_json=args.json, text_lines=[f'built {manifest}'])
    return 0


def _configure_pack(parser: argparse.ArgumentParser) -> None:
    parser.add_argument('folder', type=Path, help='Built level project directory')
    parser.add_argument('-o', '--out', type=Path, required=True, help='Output .nmo file')
    parser.add_argument('--nmo', help='Path to nmo CLI (default: $NMO)')
    parser.add_argument('--compress', type=int, default=9)
    parser.add_argument('--strict', action='store_true')
    parser.add_argument('--no-check', action='store_true')
    parser.add_argument('--block-code', action='append', default=[])
    parser.add_argument('--json', action='store_true')


def _run_pack(args: argparse.Namespace) -> int:
    result = project.pack_release(
        args.folder,
        args.out,
        _resolve_nmo(args.nmo),
        compress=args.compress,
        check=not args.no_check,
        strict=args.strict,
        block_codes=tuple(args.block_code),
    )
    _emit(
        result,
        as_json=args.json,
        text_lines=[
            f'packed {result["output"]} ({result["size_bytes"]} B, '
            f'{result["errors"]} errors, {result["warnings"]} warnings)'
        ],
    )
    return 0


def _configure_check(parser: argparse.ArgumentParser) -> None:
    parser.add_argument('level', type=Path, help='Input .nmo level file')
    parser.add_argument('--nmo', help='Path to nmo CLI (default: $NMO)')
    parser.add_argument('--strict', action='store_true')
    parser.add_argument('--json', action='store_true')


def _run_check(args: argparse.Namespace) -> int:
    report = level_check(args.level, _resolve_nmo(args.nmo))
    errors = report.count('error')
    warnings = report.count('warning')
    notes = report.count('info')
    payload = {
        'level': str(args.level),
        'errors': errors,
        'warnings': warnings,
        'notes': notes,
        'findings': report.items,
    }
    lines = [f'{item["severity"]:7s} {item["code"]}: {item["message"]}' for item in report.items]
    lines.append(f'summary: {errors} errors, {warnings} warnings, {notes} notes')
    _emit(payload, as_json=args.json, text_lines=lines)
    return 1 if (errors or (args.strict and warnings)) else 0


def _configure_verify(parser: argparse.ArgumentParser) -> None:
    parser.add_argument('source', type=Path, help='Built level project directory or .nmo file')
    parser.add_argument('--nmo', help='Path to nmo CLI (default: $NMO)')
    parser.add_argument('--game', type=Path, help='Ballance installation directory (default: $BALLANCE)')
    parser.add_argument('--play', type=int, default=None, help='Simulate N frames in IVP')
    parser.add_argument('--sector', type=int, default=1)
    parser.add_argument('--strict', action='store_true')
    parser.add_argument('-o', '--out', type=Path, help='Write verification JSON report')
    parser.add_argument('--json', action='store_true')


def _run_verify(args: argparse.Namespace) -> int:
    report = verify_level(
        args.source,
        _resolve_nmo(args.nmo),
        frames=args.play,
        game=_resolve_game(str(args.game) if args.game else None),
        sector=args.sector,
        strict=args.strict,
    )
    if args.out is not None:
        write_report(report, args.out)
    _emit(report, as_json=args.json, text_lines=verify_summary(report))
    return 0 if report['status'] == 'passed' else 1


def _configure_compare(parser: argparse.ArgumentParser) -> None:
    parser.add_argument('expected', type=Path, help='Reference .nmo file')
    parser.add_argument('actual', type=Path, help='Candidate .nmo file')
    parser.add_argument('--nmo', help='Path to nmo CLI (default: $NMO)')
    parser.add_argument('--json', action='store_true')


def _run_compare(args: argparse.Namespace) -> int:
    report = compare_nmo(args.expected, args.actual, _resolve_nmo(args.nmo))
    payload = report.to_dict()
    lines = [
        f'compare: {"MATCH" if report.match else "DIFF"} ({len(report.diffs)} diff(s))',
        *[f'  [{d.category}] {d.target}: {d.message}' for d in report.diffs[:30]],
    ]
    _emit(payload, as_json=args.json, text_lines=lines)
    return 0 if report.match else 1


def _configure_export_scene(parser: argparse.ArgumentParser) -> None:
    parser.add_argument('source', type=Path, help='Built level project directory or .nmo file')
    parser.add_argument('-o', '--out', type=Path, required=True, help='Output .glb path')
    parser.add_argument(
        '--layers',
        help=(
            'Comma-separated diagnostic layers to emit '
            f'(default: {",".join(DEFAULT_DIAGNOSTIC_LAYERS)}; valid: {",".join(ALL_DIAGNOSTIC_LAYERS)})'
        ),
    )
    parser.add_argument(
        '--no-layers',
        action='store_true',
        help='Emit only base level geometry from nmo scene export (no diagnostic overlays)',
    )
    parser.add_argument(
        '--trace',
        type=Path,
        default=None,
        help='Optional ball trajectory CSV; DIAG_Trace is ONLY emitted when --trace is supplied',
    )
    parser.add_argument('--nmo', help='Path to nmo CLI (default: $NMO)')
    parser.add_argument('--json', action='store_true')


def _run_export_scene(args: argparse.Namespace) -> int:
    if args.no_layers:
        selected_layers: list[str] | None = []
    elif args.layers is not None:
        selected_layers = [tok.strip() for tok in args.layers.split(',') if tok.strip()]
    else:
        selected_layers = None
    result = export_diagnostic_glb(
        args.source,
        args.out,
        _resolve_nmo(args.nmo),
        layers=selected_layers,
        trace=args.trace,
    )
    _emit(
        result,
        as_json=args.json,
        text_lines=[
            f'exported {result["output"]} ({result["size_bytes"]} B, '
            f'layers={result["layers_emitted"]}, trace={result["trace_included"]})'
        ],
    )
    return 0


def _configure_pipeline(parser: argparse.ArgumentParser) -> None:
    parser.add_argument('manifest', type=Path, help='Declarative level pipeline JSON file')
    parser.add_argument('--nmo', help='Override nmo CLI path')
    parser.add_argument('--game', type=Path, help='Override Ballance game dir')
    parser.add_argument('--json', action='store_true')


def _run_pipeline(args: argparse.Namespace) -> int:
    """Execute a declarative JSON pipeline (`graph` -> `route` -> `build` -> `pack` -> `verify`)."""
    spec = json.loads(args.manifest.read_text(encoding='utf-8'))
    base_dir = args.manifest.resolve().parent
    out_dir = (base_dir / spec['out']).resolve()
    out_dir.mkdir(parents=True, exist_ok=True)
    game = _resolve_game(str(args.game) if args.game else spec.get('game'))
    nmo_arg = args.nmo or spec.get('nmo')
    elements = (base_dir / spec['elements']).resolve() if spec.get('elements') else None

    stages: dict[str, Any] = {}
    if 'graph' in spec:
        graph_path = (base_dir / spec['graph']).resolve()
        planned = plan_level_graph(graph_path, max_expansions=int(spec.get('max_expansions', 4000)))
        route_data = planned.route
        route_out = out_dir / 'planned_route.json'
        project.write_json(route_out, route_data)
        stages['plan'] = {'graph_sha256': planned.graph_sha256, 'route': str(route_out)}
    elif 'route' in spec:
        route_data = json.loads((base_dir / spec['route']).resolve().read_text(encoding='utf-8'))
    else:
        raise ValueError('pipeline manifest requires either "graph" or "route"')

    build_dir = out_dir / 'project'
    level_name = str(spec.get('name') or out_dir.name)
    nmo = _resolve_nmo(nmo_arg) if (nmo_arg or spec.get('pack') or spec.get('verify')) else None
    manifest_path = _invoke_build(
        route_data,
        build_dir,
        elements,
        level_name,
        game=game,
        nmo=nmo,
        quiet_stdout=args.json,
    )
    stages['build'] = {'manifest': str(manifest_path), 'dir': str(build_dir)}

    if spec.get('pack'):
        pack_cfg = spec['pack'] if isinstance(spec['pack'], dict) else {}
        pack_out = (out_dir / pack_cfg.get('out', 'Level_01.NMO')).resolve()
        stages['pack'] = project.pack_release(
            build_dir,
            pack_out,
            nmo or _resolve_nmo(nmo_arg),
            compress=int(pack_cfg.get('compress', 9)),
            strict=bool(pack_cfg.get('strict', False)),
            block_codes=tuple(pack_cfg.get('block_codes', ())),
        )

    status = 'passed'
    if spec.get('verify'):
        vcfg = spec['verify'] if isinstance(spec['verify'], dict) else {}
        report = verify_level(
            build_dir,
            nmo or _resolve_nmo(nmo_arg),
            frames=vcfg.get('play'),
            game=game,
            sector=int(vcfg.get('sector', 1)),
            strict=bool(vcfg.get('strict', False)),
        )
        stages['verify'] = {'status': report['status']}
        if report['status'] != 'passed':
            status = report['status']

    payload = {'status': status, 'stages': stages}
    _emit(payload, as_json=args.json, text_lines=[f'pipeline: {status} ({", ".join(stages)})'])
    return 0 if status == 'passed' else 1


for _cmd in (
    CliCommand('catalog', 'Inspect declarative toolchain specs and registries', _configure_catalog, _run_catalog),
    CliCommand('plan', 'Compile level_graph.json into standard route.json', _configure_plan, _run_plan),
    CliCommand('build', 'Compile route.json into a Ballance project folder', _configure_build, _run_build),
    CliCommand('pack', 'Atomically pack and check a project folder into .nmo', _configure_pack, _run_pack),
    CliCommand('check', 'Run static Virtools/Ballance checks on an .nmo file', _configure_check, _run_check),
    CliCommand('verify', 'Run declarative verification gates on a level', _configure_verify, _run_verify),
    CliCommand('compare', 'Structurally compare two .nmo level files', _configure_compare, _run_compare),
    CliCommand(
        'export-scene',
        'Export a level to GLB via nmo scene export with toggleable diagnostic layers',
        _configure_export_scene,
        _run_export_scene,
    ),
    CliCommand('pipeline', 'Execute a declarative JSON build/verify pipeline', _configure_pipeline, _run_pipeline),
):
    CLI_COMMANDS.register(_cmd.name, _cmd)


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog='python3 -m ballance',
        description='Unified data-driven Ballance map toolchain CLI.',
    )
    subparsers = parser.add_subparsers(dest='command', required=True)
    for name, command in CLI_COMMANDS.items():
        sub = subparsers.add_parser(name, help=command.help)
        command.configure(sub)
        sub.set_defaults(_handler=command.handler)
    return parser


def main(argv: list[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    try:
        return int(args._handler(args))
    except Exception as exc:
        print(f'error: {exc}', file=sys.stderr)
        return 2
