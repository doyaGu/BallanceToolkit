"""A reproducible verification report driven by the `VERIFICATION_GATES` registry.

Geometry findings stay visible for human review; no map-specific exceptions
or hard-coded test counts turn them into passes. A caller can make them
blocking with strict=True. Unperformed checks are explicitly skipped.
"""

from __future__ import annotations

from dataclasses import asdict
import json
from pathlib import Path
import subprocess
from typing import Any

from ..core import evidence, project
from ..core.nmo import Nmo
from ..extract.check import check as level_check
from ..game.catalog import (
    FINISH_BALLOON_ALLOWED_BALLS,
    FINISH_BALLOON_FORBIDDEN_BALLS,
    FINISH_BALLOON_PREFERRED_BALLS,
    finish_balloon_ball_error,
)
from ..route import motions
from ..route.assets import Assets
from ..route.layout import Layout
from ..route.motion_stops import prepare as prepare_motion_stops
from ..extract.scene import load
from ..extract.surfaces import inspect_surfaces
from ..route.progression import analyze_progression
from .camera_occlusion import analyze_camera_occlusion
from .clearance import check as clearance_check
from .gameplay import inspect as gameplay_check
from .gates import (
    VERIFICATION_GATES,
    VerificationGate,
    VerifyContext,
    default_summary_formatter,
    to_gate_results,
)
from .geometry import check as geometry_check
from .landings import inspect as landing_check
from .motion_trace import inspect as motion_trace
from .motions import check as motion_check
from .play import FRAME_MS, Play, play, steer_from
from .resources import check as resource_check, dependency_paths
from ..route.scenery_check import check as scenery_check

__all__ = ['VERIFICATION_GATES', 'summary', 'to_gate_results', 'verify', 'write']


def _play_report(result: Play, folder: Path, sector: int) -> dict:
    finish = result.finished
    checkpoints = [
        frame
        for frame, event in result.events
        if event == 'Checkpoint reached'
        and frame >= steer_from(sector)
        and (finish is None or frame < finish)
    ]
    sectors_path = folder / 'route_sectors.json'
    expected = (
        len(json.loads(sectors_path.read_text(encoding='utf-8'))) - sector
        if sectors_path.is_file()
        else None
    )
    death_path = folder / 'death_zones.json'
    death = {'status': 'skipped', 'reason': 'No generated death-zone bounds.'}
    if death_path.is_file():
        boxes = json.loads(death_path.read_text(encoding='utf-8'))['boxes']
        near = [
            frame
            for frame, point in result.trace
            if any(
                all(box[k] - 4 <= v <= box[k + 1] + 4 for k, v in zip((0, 2, 4), point))
                for box in boxes
            )
        ]
        death = {
            'status': 'review' if near else 'passed',
            'count': len(boxes),
            'envelope_radius': 4,
            'intersecting_frames': near,
        }
    finish_ball_error = finish_balloon_ball_error(result.finish_ball)
    passed = (
        finish is not None
        and not result.falls
        and not result.departure_falls
        and finish_ball_error is None
        and (expected is None or len(checkpoints) == expected)
    )
    return {
        'status': 'passed' if passed else 'failed',
        'sector': sector,
        'requested_frames': result.frames,
        'finished_frame': finish,
        'finish_ball': result.finish_ball,
        'finish_ball_error': finish_ball_error,
        'simulated_seconds': round(finish * float(FRAME_MS) / 1000, 3)
        if finish is not None
        else None,
        'falls_before_finish': result.falls,
        'falls_during_departure': result.departure_falls,
        'checkpoints': checkpoints,
        'setup_checkpoints': [
            frame
            for frame, event in result.events
            if event == 'Checkpoint reached' and frame < steer_from(sector)
        ],
        'expected_checkpoints': expected,
        'stalls': [asdict(s) for s in result.stalls],
        'rewards': result.rewards,
        'missed_rewards': len(result.missed),
        'trace_samples': len(result.trace),
        'trace_height_range': [
            min(p[1] for _, p in result.trace),
            max(p[1] for _, p in result.trace),
        ],
        'death_zones': death,
    }


# --- Built-in declarative gate runners & summary formatters ------------------


def _gate_build(ctx: VerifyContext) -> dict | None:
    return project.inspect(ctx.source) if ctx.source.is_dir() else None


def _fmt_build(check: dict[str, Any]) -> tuple[str, list[str]]:
    detail = str(check.get('error') or check.get('reason') or '')
    detail = f'{len(check["missing"])} missing, {len(check["changed"])} changed' + (
        f'; {detail}' if detail else ''
    )
    if check.get('native_assets') is False:
        detail += '; stand-in assets need native validation'
    extra = [f'  {key}: {value}' for key in ('missing', 'changed', 'tool_changes', 'warnings') for value in check.get(key, [])]
    return detail, extra


def _gate_resources(ctx: VerifyContext) -> dict | None:
    return resource_check(ctx.source, ctx.game) if ctx.source.is_dir() else None


def _fmt_resources(check: dict[str, Any]) -> tuple[str, list[str]]:
    if 'count' not in check:
        return default_summary_formatter(check)
    detail = (
        f'{check["count"]} descriptions, {check["instances"]} instances, '
        f'{len(check["findings"])} resource findings'
    )
    extra = [
        f'  {f.get("resource") or f.get("object") or f.get("file") or f["kind"]}: '
        f'{f.get("reason", f.get("file", f["kind"]))}'
        for f in check['findings']
    ]
    return detail, extra


def _gate_level(ctx: VerifyContext) -> dict | None:
    if not ctx.source.is_file():
        return None
    lvl_report = level_check(ctx.source, ctx.nmo)
    lvl_errors = lvl_report.count('error')
    lvl_warnings = lvl_report.count('warning')
    return {
        'status': 'failed'
        if (lvl_errors or (ctx.strict and lvl_warnings))
        else 'review'
        if lvl_warnings
        else 'passed',
        'errors': lvl_errors,
        'warnings': lvl_warnings,
        'findings': lvl_report.items,
    }


def _fmt_level(check: dict[str, Any]) -> tuple[str, list[str]]:
    if 'findings' not in check:
        return default_summary_formatter(check)
    detail = f'{check["errors"]} errors, {check["warnings"]} warnings'
    extra = [
        f'  {item["severity"]}: {item["code"]} — {item["message"]}'
        for item in check['findings']
        if item['severity'] in ('error', 'warning')
    ]
    return detail, extra


def _gate_geometry(ctx: VerifyContext) -> dict:
    findings = geometry_check(ctx.scene)
    return {
        'status': ('failed' if ctx.strict else 'review') if findings else 'passed',
        'findings': [asdict(f) for f in findings],
    }


def _fmt_geometry(check: dict[str, Any]) -> tuple[str, list[str]]:
    detail = f'{len(check["findings"])} findings'
    extra = [
        f'  {item["kind"]} at {tuple(round(v, 1) for v in item["where"])}: {item["what"]}'
        for item in check['findings']
    ]
    return detail, extra


def _gate_design(ctx: VerifyContext) -> dict | None:
    if ctx.route_path is None or not ctx.route_path.is_file():
        return None
    route = json.loads(ctx.route_path.read_text(encoding='utf-8'))
    checks = {}
    props = route.get('props', [])
    if 'surface_checks' in route or any(p.get('shadow') in ('deck', 'layered') for p in props):
        checks['surfaces'] = inspect_surfaces(
            ctx.scene, route.get('surface_checks', {'receivers': []}), props=props
        )
    if 'progression' in route:
        checks['progression'] = analyze_progression(
            route['progression'], sectors=len(ctx.layout.sectors)
        )
    if not checks:
        return None
    failures = [k for k, v in checks.items() if v['status'] != 'passed']
    status = 'passed'
    if failures:
        status = (
            'review'
            if not ctx.strict and all(checks[k]['status'] == 'review' for k in failures)
            else 'failed'
        )
    return dict(status=status, reason=', '.join(failures or checks), **checks)


def _gate_connections(ctx: VerifyContext) -> dict:
    if ctx.layout is None:
        return {'status': 'skipped', 'reason': 'No builder route snapshot.'}
    connections = ctx.layout.connection_report()
    return {
        'status': 'failed' if connections.get('open_connections') else 'passed',
        'open_connections': connections.get('open_connections', []),
        'count': len(connections['connections']),
        'transitions': len(connections['transitions']),
        'scope': connections['scope'],
    }


def _fmt_connections(check: dict[str, Any]) -> tuple[str, list[str]]:
    if 'count' not in check:
        return default_summary_formatter(check)
    return f'{check["count"]} joints, {check["transitions"]} authored transitions', []


def _gate_finish_balloon(ctx: VerifyContext) -> dict:
    if ctx.layout is None:
        return {'status': 'skipped', 'reason': 'No builder route snapshot.'}
    errors = ctx.layout.finish_balloon_errors()
    ball = ctx.layout.last_ball
    return {
        'status': 'failed' if errors else 'passed',
        'ball': ball,
        'preferred': ball in FINISH_BALLOON_PREFERRED_BALLS,
        'allowed_balls': list(FINISH_BALLOON_ALLOWED_BALLS),
        'forbidden_balls': list(FINISH_BALLOON_FORBIDDEN_BALLS),
        'findings': errors,
    }


def _fmt_finish_balloon(check: dict[str, Any]) -> tuple[str, list[str]]:
    if 'ball' not in check:
        return default_summary_formatter(check)
    detail = f'arrival ball {check["ball"]}'
    if check['findings']:
        detail += f', {len(check["findings"])} error(s)'
    elif not check.get('preferred', True):
        detail += ' (non-wood; allowed)'
    return detail, [f'  {msg}' for msg in check['findings']]


def _gate_scenery(ctx: VerifyContext) -> dict:
    if ctx.layout is None:
        return {'status': 'skipped', 'reason': 'No builder route snapshot.'}
    spatial_path = ctx.source / 'spatial_constraints.json'
    spatial = (
        json.loads(spatial_path.read_text(encoding='utf-8')) if spatial_path.is_file() else None
    )
    scenery = scenery_check(
        ctx.scene, ctx.layout, spatial['attachments'] if spatial and spatial['native_assets'] else None
    )
    placement_path = ctx.source / 'scenery_placement.json'
    placements = (
        json.loads(placement_path.read_text(encoding='utf-8'))
        if placement_path.is_file()
        else []
    )
    return {
        'status': 'failed'
        if scenery
        else 'review'
        if any(p['action'] == 'omitted' for p in placements)
        else 'passed',
        'findings': scenery,
        'placements': placements,
        'attachment_checks': len(spatial['attachments'])
        if spatial and spatial['native_assets']
        else None,
        'scope': spatial['scope']
        if spatial
        else 'Legacy clearance checks; no attachment record.',
    }


def _fmt_scenery(check: dict[str, Any]) -> tuple[str, list[str]]:
    if 'findings' not in check:
        return default_summary_formatter(check)
    detail = (
        f'{len(check["findings"])} spatial/attachment findings, '
        f'{len(check["placements"])} placement changes'
    )
    if check.get('attachment_checks') is not None:
        detail += f', {check["attachment_checks"]} attachment assemblies'
    extra = [
        f'  {item["object"]}: {item["kind"]} at sector {item["sector"]}, '
        f'piece {item["piece"]}' + (f' — {item["rule"]}' if item.get('rule') else '')
        for item in check['findings']
    ]
    return detail, extra


def _gate_mechanisms(ctx: VerifyContext) -> dict:
    if ctx.layout is None:
        return {'status': 'skipped', 'reason': 'No builder route snapshot.'}
    return motion_check(ctx.layout, ctx.assets, ctx.game)


def _fmt_mechanisms(check: dict[str, Any]) -> tuple[str, list[str]]:
    if 'findings' not in check:
        return default_summary_formatter(check)
    detail = (
        f'{check["modeled"]} modeled, {len(check["unsupported"])} unsupported, '
        f'{len(check.get("unbounded_motion", []))} unbounded bodies, '
        f'{len(check["findings"])} conservative contacts, '
        f'{len(check["expected_interactions"])} declared interactions'
    )
    extra = [
        f'  {f["mechanism"]} [{f["phase"]}]: {f["rule"]} '
        f'against {f["contact"]["owner"]} ({f["contact"]["kind"]})'
        for f in check['findings']
    ]
    return detail, extra


def _gate_clearance(ctx: VerifyContext) -> dict:
    if ctx.layout is None:
        return {'status': 'skipped', 'reason': 'No builder route snapshot.'}
    return clearance_check(ctx.scene, ctx.layout)


def _gate_play(ctx: VerifyContext) -> dict:
    if ctx.frames is None:
        return {'status': 'skipped', 'reason': 'Not requested.'}
    checks = ctx.checks
    if (
        checks.get('design', {}).get('status') == 'failed'
        or checks.get('connections', {}).get('status') == 'failed'
        or checks['build']['status'] == 'failed'
        or checks.get('resources', {}).get('status') == 'failed'
        or checks.get('mechanisms', {}).get('template_mismatches')
    ):
        return {
            'status': 'skipped',
            'reason': 'Build inputs or native resources changed; refresh and rebuild first.',
        }
    try:
        result = _play_report(play(ctx.source, ctx.frames, ctx.nmo, ctx.game, ctx.sector), ctx.source, ctx.sector)
    except (OSError, RuntimeError, ValueError, subprocess.SubprocessError) as error:
        return {'status': 'failed', 'error': str(error)}
    ctx.play_succeeded = True
    return result


def _fmt_play(check: dict[str, Any]) -> tuple[str, list[str]]:
    if 'finished_frame' not in check:
        return default_summary_formatter(check)
    departure_falls = check.get('falls_during_departure') or []
    extra_parts = []
    if check.get('finish_ball'):
        extra_parts.append(f'ball {check["finish_ball"]}')
    if departure_falls:
        extra_parts.append(f'{len(departure_falls)} departure falls')
    extra = (', ' + ', '.join(extra_parts)) if extra_parts else ''
    lines = [f'  {check["finish_ball_error"]}'] if check.get('finish_ball_error') else []
    return (
        f'finish {check["finished_frame"]}, {len(check["checkpoints"])} checkpoints, '
        f'{len(check["falls_before_finish"])} falls{extra}, '
        f'{check["missed_rewards"]} rewards not reached',
        lines,
    )


def _gate_gameplay(ctx: VerifyContext) -> dict:
    if not ctx.play_succeeded:
        return {'status': 'skipped', 'reason': 'No new gameplay trace requested.'}
    contract_path = ctx.source / 'gameplay_contracts.json'
    if not contract_path.is_file():
        return {'status': 'skipped', 'reason': 'No new gameplay trace requested.'}
    try:
        return gameplay_check(
            ctx.source,
            json.loads(contract_path.read_text(encoding='utf-8')),
            ctx.sector,
            ctx.checks['play']['finished_frame'],
        )
    except (OSError, RuntimeError, ValueError, KeyError) as error:
        return {'status': 'failed', 'error': str(error)}


def _fmt_gameplay(check: dict[str, Any]) -> tuple[str, list[str]]:
    if 'contracts' not in check:
        return default_summary_formatter(check)
    detail = ', '.join(
        f'{sum(c["status"] == status for c in check["contracts"])} {status}'
        for status in ('passed', 'failed', 'skipped')
    )
    extra = [f'  {c["id"]}: {c["reason"]}' for c in check['contracts'] if c['status'] == 'failed']
    return detail, extra


def _gate_mechanism_motion(ctx: VerifyContext) -> dict:
    if not ctx.play_succeeded or ctx.layout is None:
        return {'status': 'skipped', 'reason': 'No new gameplay trace requested.'}
    try:
        result = motion_trace(
            ctx.source / 'physics.csv', ctx.layout, ctx.checks['play']['finished_frame']
        )
        if (ctx.source / 'physics.csv').is_file():
            result['trace_sha256'] = project.digest(ctx.source / 'physics.csv')
        return result
    except (OSError, RuntimeError, ValueError, KeyError) as error:
        return {'status': 'failed', 'error': str(error)}


def _fmt_mechanism_motion(check: dict[str, Any]) -> tuple[str, list[str]]:
    if 'observed_instances' not in check:
        return default_summary_formatter(check)
    return (
        f'{check["observed_instances"]} observed, '
        f'{len(check["envelope_escapes"])} envelope escapes, '
        f'{len(check["contacts"])} conservative pose contacts',
        [],
    )


def _gate_landings(ctx: VerifyContext) -> dict:
    if not ctx.play_succeeded or ctx.layout is None:
        return {'status': 'skipped', 'reason': 'No new gameplay trace requested.'}
    try:
        return landing_check(
            ctx.source, ctx.layout, ctx.sector, ctx.checks['play']['finished_frame']
        )
    except (OSError, RuntimeError, ValueError, KeyError) as error:
        return {'status': 'failed', 'error': str(error)}


def _gate_camera_occlusion(ctx: VerifyContext) -> dict:
    return analyze_camera_occlusion(ctx.scene, layout=ctx.layout, strict=ctx.strict)


def _fmt_camera_occlusion(check: dict[str, Any]) -> tuple[str, list[str]]:
    if 'samples_tested' not in check:
        return default_summary_formatter(check)
    per_dir = check.get('per_direction', {})
    dir_summary = ', '.join(
        f'{d}:{info["occluded_samples"]}/{info["samples"]}' for d, info in per_dir.items()
    )
    detail = (
        f'{check["samples_tested"]} samples, {check["occluded_samples"]} occluded, '
        f'{check["blind_spots"]} 4-way blind spots, '
        f'{check.get("forced_switches", 0)} forced switches, '
        f'{check.get("lookahead_blocked_samples", 0)} lookahead blocked, '
        f'{check.get("head_on_only_samples", 0)} head-on only'
        + (f' ({dir_summary})' if dir_summary else '')
    )
    extra = [
        f'  {f["kind"]} at {tuple(f["position"])} ({f["label"]}): '
        f'blocked={f["occluded_directions"]}, clear={f["clear_directions"]}'
        for f in check.get('findings', [])[:8]
    ]
    for fs in check.get('forced_switch_findings', [])[:4]:
        extra.append(
            f'  forced_switch [{fs["chain_id"]}] -> {tuple(fs["position"])}: '
            f'{fs["from_clear_directions"]} -> {fs["to_clear_directions"]} '
            f'(blocked by {fs["blocking_occluders"]})'
        )
    for sug in check.get('suggestions', [])[:3]:
        if sug.get('recommended_actions'):
            extra.append(f'  suggestion ({sug["occluder"]}): {sug["recommended_actions"][0]}')
    return detail, extra


def _register_builtin_gates() -> None:
    builtin = (
        VerificationGate('build', 'source', _gate_build, _fmt_build, 'Build provenance integrity'),
        VerificationGate('resources', 'source', _gate_resources, _fmt_resources, 'Native resource hash check'),
        VerificationGate('level', 'source', _gate_level, _fmt_level, 'Virtools/Ballance NMO static checks'),
        VerificationGate('geometry', 'scene', _gate_geometry, _fmt_geometry, 'Mesh holes and open walls'),
        VerificationGate(
            'design', 'route', _gate_design, default_summary_formatter, 'Surface and progress',
        ),
        VerificationGate('connections', 'route', _gate_connections, _fmt_connections, 'Route port seam connections'),
        VerificationGate(
            'finish_balloon',
            'route',
            _gate_finish_balloon,
            _fmt_finish_balloon,
            'Finish balloon ball weight constraint',
        ),
        VerificationGate('scenery', 'route', _gate_scenery, _fmt_scenery, 'Scenery clearance and attachments'),
        VerificationGate('mechanisms', 'route', _gate_mechanisms, _fmt_mechanisms, 'Mechanism sweep envelopes'),
        VerificationGate('clearance', 'route', _gate_clearance, default_summary_formatter, 'Track spatial clearance'),
        VerificationGate(
            'camera_occlusion',
            'route',
            _gate_camera_occlusion,
            _fmt_camera_occlusion,
            'Independent 4-way overhead camera occlusion analysis',
        ),
        VerificationGate('play', 'play', _gate_play, _fmt_play, 'Headless IVP play run'),
        VerificationGate('gameplay', 'post_play', _gate_gameplay, _fmt_gameplay, 'Authored gameplay contracts'),
        VerificationGate('mechanism_motion', 'post_play', _gate_mechanism_motion, _fmt_mechanism_motion, 'Observed mechanism trace envelopes'),
        VerificationGate('landings', 'post_play', _gate_landings, default_summary_formatter, 'Observed ball landing clearances'),
    )
    for gate in builtin:
        if gate.gate_id not in VERIFICATION_GATES:
            VERIFICATION_GATES.register(gate.gate_id, gate)


_register_builtin_gates()


def _run_phase(ctx: VerifyContext, phase: str) -> None:
    for gate in VERIFICATION_GATES.values():
        if gate.phase != phase:
            continue
        result = gate.run(ctx)
        if result is not None:
            ctx.checks[gate.gate_id] = result


def verify(
    source: Path,
    nmo: Nmo,
    *,
    frames: int | None = None,
    game: Path | None = None,
    sector: int = 1,
    strict: bool = False,
) -> dict:
    """Run registered verification gates by phase; return a JSON-safe report."""
    source = source.resolve()
    if sector < 1 or (frames is not None and frames <= 0):
        raise ValueError('frames and sector must be positive')
    if frames is not None and (not source.is_dir() or game is None):
        raise ValueError('--play needs a built level folder and --game')

    provenance = evidence.capture(
        source,
        'verification',
        {
            'frames': frames,
            'sector': sector,
            'strict': strict,
            'frame_ms': FRAME_MS if frames is not None else None,
            'window': False,
            'game': str(game.resolve()) if game else None,
        },
        ([Path(nmo.executable)] if Path(nmo.executable).is_file() else [])
        + [
            p
            for p in [*motions.template_paths(game), *dependency_paths(source, game)]
            if p.is_file()
        ],
    )

    ctx = VerifyContext(
        source=source,
        nmo=nmo,
        frames=frames,
        game=game,
        sector=sector,
        strict=strict,
    )
    _run_phase(ctx, 'source')

    ctx.scene = load(source, nmo, hidden=True)
    _run_phase(ctx, 'scene')

    route_path = source / project.ROUTE_SNAPSHOT
    ctx.route_path = route_path
    if source.is_dir() and route_path.is_file():
        ctx.layout = Layout(json.loads(route_path.read_text(encoding='utf-8')))
        ctx.assets = Assets.existing(source)
        prepare_motion_stops(ctx.layout, ctx.assets)
    _run_phase(ctx, 'route')

    _run_phase(ctx, 'play')
    _run_phase(ctx, 'post_play')

    checks = ctx.checks
    statuses = [c['status'] for c in checks.values()]
    played = checks['play']
    reasons = [
        f'{name} needs a look ({check.get("reason") or check["status"]})'
        for name, check in checks.items()
        if check['status'] in ('review', 'unavailable')
    ]
    if played.get('missed_rewards', 0) > 0:
        reasons.append(f'the play missed {played["missed_rewards"]} rewards')
    if played.get('death_zones', {}).get('status') == 'review':
        reasons.append('a death zone needs a look')
    if checks.get('build', {}).get('warnings'):
        reasons.append(f'the build warned: {"; ".join(map(str, checks["build"]["warnings"]))}')
    if checks.get('build', {}).get('native_assets') is False:
        reasons.append("built without the game's meshes (set the game, or `ballance doctor --fix`)")
    status = 'failed' if 'failed' in statuses else 'review' if reasons else 'passed'
    return {
        'schema_version': 1,
        'source': str(source),
        'status': status,
        'review_reasons': reasons,
        'checks': checks,
        'evidence': provenance,
        'limits': [
            'Geometry findings need inspection; original levels can contain intentional openings.',
            'Scenery uses conservative mesh bounds, rail/ball sweeps and a '
            '150-unit native balloon departure corridor.',
            'The departure corridor covers the visible standard balloon '
            'finish; it does not model UFO endings or unlimited flight.',
            'Gameplay uses the libnmo IVP harness; it is not a manual difficulty or visual review.',
            'Evidence tracks generator sources and CLI; full game resource '
            'dependency discovery is not yet implemented.',
            'Reward checks measure proximity, not score changes.',
            'Death-zone checks use a conservative four-unit envelope around '
            'sampled ball positions.',
        ],
    }


def write(report: dict, path: Path) -> None:
    project.write_json(path, report)
    if 'evidence' in report:
        evidence.attach(path, report['evidence'])
    else:
        Path(str(path) + '.evidence.json').unlink(missing_ok=True)


def summary(report: dict) -> list[str]:
    lines: list[str] = []
    for name, check in report['checks'].items():
        gate = VERIFICATION_GATES.get(name)
        formatter = gate.format_summary if gate is not None else default_summary_formatter
        detail, extra_lines = formatter(check)
        lines.extend(extra_lines)
        lines.append(f'{name}: {check["status"]} — {detail}')
    lines.append(f'verification: {report["status"]}')
    lines.extend(f'  review: {reason}' for reason in report.get('review_reasons', ()))
    return lines
