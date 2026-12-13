"""Declarative visual script library, registries, and NMO attachment orchestrator.

Compiles declarative visual animation scripts (`shuttle`, `waypoints`, `bob`,
`rotate`) and physical ball-carrying elevators (`physics_elevator`) into pure
Stock Virtools 2.1 CKBehavior graphs attached directly to a single release
`.nmo` file via `nmo patch apply`. Zero custom DLLs, zero BML, zero sidecars.
"""

from __future__ import annotations

import json
import math
import tempfile
from pathlib import Path
from typing import Any

from .behavior_graph import (
    SCRIPT_TOPMOST_FLAGS,
    START_ACTIVATE_RESET,
    BehaviorPlan,
    ScriptContext,
    bb_guid,
    default_script_name,
    resolve_target,
    script_rules,
    vec3_str,
    vec3_tuple,
)
from .elevator_script import compile_elevator_schedule, elevator_timing, emit_physics_elevator
from .latch import emit_latch, latch_schedule
from .nmo import Nmo
from .registry import Registry
from .types import Vec3, v_len, v_lerp, v_sub, v_unit

__all__ = [
    'SCRIPT_EMITTERS',
    'SCRIPT_SCHEDULERS',
    'SCRIPT_TOPMOST_FLAGS',
    'START_ACTIVATE_RESET',
    'VISUAL_SCRIPT_KINDS',
    'BehaviorPlan',
    'ScriptContext',
    'attach_scripts',
    'bob_legs',
    'compile_keyframe_schedule',
    'default_script_name',
    'elevator_timing',
    'emit_bob',
    'emit_physics_elevator',
    'emit_rotate',
    'emit_shuttle',
    'emit_waypoints',
    'evaluate_position_at',
    'resolve_waypoint_legs',
    'script_rules',
    'shuttle_legs',
]

SCRIPT_EMITTERS = Registry('script_emitter')
SCRIPT_SCHEDULERS = Registry('script_scheduler')
VISUAL_SCRIPT_KINDS: frozenset[str] = frozenset(script_rules()['visual_archetypes'].keys())

SCRIPT_EMITTERS.register('latch', emit_latch)
SCRIPT_SCHEDULERS.register('latch', latch_schedule)
SCRIPT_EMITTERS.register('physics_elevator', emit_physics_elevator)
SCRIPT_SCHEDULERS.register('physics_elevator', compile_elevator_schedule)


def shuttle_legs(
    p_start: Vec3 | list[float],
    p_station: Vec3 | list[float],
    p_end: Vec3 | list[float],
    cruise_speed: float = 28.0,
    accel_dist: float = 18.0,
    station_dwell_ms: float = 3200.0,
    end_dwell_ms: float = 1600.0,
) -> list[dict[str, Any]]:
    """Build smooth accel/cruise/brake shuttle legs: start -> station -> end -> station -> start."""
    a0 = vec3_tuple(p_start, 'start')
    st = vec3_tuple(p_station, 'station')
    b0 = vec3_tuple(p_end, 'end')
    if cruise_speed <= 0:
        raise ValueError('shuttle cruise_speed must be positive')
    if accel_dist < 0:
        raise ValueError('shuttle accel_dist must be non-negative')

    def _segment(a: Vec3, b: Vec3, dwell_ms: float) -> list[dict[str, Any]]:
        d = v_len(v_sub(b, a))
        if d < 1e-3:
            return []
        ramp = min(accel_dist, d * 0.30)
        p_acc = v_lerp(a, b, ramp / d)
        p_brk = v_lerp(a, b, (d - ramp) / d)
        mid_d = max(0.0, d - 2.0 * ramp)
        ramp_ms = max(400.0, (ramp / (cruise_speed * 0.45)) * 1000.0)
        cruise_ms = max(300.0, (mid_d / cruise_speed) * 1000.0)
        out: list[dict[str, Any]] = [{'start': list(a), 'end': list(p_acc), 'ms': ramp_ms}]
        if mid_d > 1.0:
            out.append({'start': list(p_acc), 'end': list(p_brk), 'ms': cruise_ms})
            out.append({'start': list(p_brk), 'end': list(b), 'ms': ramp_ms, 'dwell_ms': dwell_ms})
        else:
            out.append({'start': list(p_acc), 'end': list(b), 'ms': ramp_ms, 'dwell_ms': dwell_ms})
        return out

    legs: list[dict[str, Any]] = []
    legs.extend(_segment(a0, st, station_dwell_ms))
    legs.extend(_segment(st, b0, end_dwell_ms))
    legs.extend(_segment(b0, st, station_dwell_ms))
    legs.extend(_segment(st, a0, end_dwell_ms))
    return legs


def bob_legs(
    center: Vec3 | list[float],
    axis: Vec3 | list[float] = (0.0, 1.0, 0.0),
    amplitude: float = 1.5,
    period_ms: float = 4000.0,
    segments: int = 8,
    dwell_ms: float = 0.0,
) -> list[dict[str, Any]]:
    """Build smooth piecewise-cosine oscillation legs around center along axis."""
    c = vec3_tuple(center, 'center')
    ax = vec3_tuple(axis, 'axis')
    if v_len(ax) <= 1e-6:
        raise ValueError('bob axis must be non-zero')
    ux, uy, uz = v_unit(ax)
    if period_ms <= 0:
        raise ValueError('bob period_ms must be positive')
    segs = max(4, int(segments))
    if segs % 2 != 0:
        segs += 1
    seg_ms = float(period_ms) / segs
    half = segs // 2

    def _pt(i: int) -> list[float]:
        offset = float(amplitude) * math.sin(2.0 * math.pi * i / segs)
        return [c[0] + ux * offset, c[1] + uy * offset, c[2] + uz * offset]

    legs: list[dict[str, Any]] = []
    for i in range(segs):
        leg: dict[str, Any] = {'start': _pt(i), 'end': _pt(i + 1), 'ms': seg_ms}
        if dwell_ms > 0 and ((i + 1) == half // 2 or (i + 1) == half + half // 2):
            leg['dwell_ms'] = float(dwell_ms)
        legs.append(leg)
    return legs


def resolve_waypoint_legs(spec: dict[str, Any]) -> list[dict[str, Any]]:
    """Normalize a waypoints spec (explicit legs or points + speed) into leg dicts."""
    if 'legs' in spec and spec['legs'] is not None:
        raw_legs = spec['legs']
        if not isinstance(raw_legs, list) or not raw_legs:
            raise ValueError('waypoints legs must be a non-empty list')
        out: list[dict[str, Any]] = []
        for idx, leg in enumerate(raw_legs):
            if not isinstance(leg, dict):
                raise ValueError(f'waypoints leg[{idx}] must be an object')
            start = list(vec3_tuple(leg['start'], f'legs[{idx}].start'))
            end = list(vec3_tuple(leg['end'], f'legs[{idx}].end'))
            ms = float(leg['ms'])
            if ms <= 0:
                raise ValueError(f'waypoints legs[{idx}].ms must be positive')
            item: dict[str, Any] = {'start': start, 'end': end, 'ms': ms}
            dwell = float(leg.get('dwell_ms', 0.0))
            if dwell > 0:
                item['dwell_ms'] = dwell
            out.append(item)
        return out

    pts = spec.get('points')
    if not isinstance(pts, list) or len(pts) < 2:
        raise ValueError('waypoints requires either legs or at least 2 points')
    parsed = [vec3_tuple(p, f'points[{i}]') for i, p in enumerate(pts)]
    defaults = script_rules()['visual_archetypes']['waypoints']['defaults']
    speed = float(spec.get('speed', defaults['speed']))
    leg_ms_override = spec.get('leg_ms')
    dwell = float(spec.get('dwell_ms', defaults['dwell_ms']))
    closed = bool(spec.get('closed', defaults['closed']))
    ping_pong = bool(spec.get('ping_pong', defaults['ping_pong']))
    if speed <= 0:
        raise ValueError('waypoints speed must be positive')

    sequence = list(parsed)
    if ping_pong and len(parsed) >= 2:
        sequence.extend(reversed(parsed[:-1]))
    elif closed and v_len(v_sub(parsed[-1], parsed[0])) > 1e-3:
        sequence.append(parsed[0])

    legs: list[dict[str, Any]] = []
    for a, b in zip(sequence, sequence[1:]):
        dist = v_len(v_sub(b, a))
        if dist <= 1e-6:
            continue
        ms = (
            float(leg_ms_override)
            if leg_ms_override is not None
            else max(100.0, (dist / speed) * 1000.0)
        )
        item = {'start': list(a), 'end': list(b), 'ms': ms}
        if dwell > 0:
            item['dwell_ms'] = dwell
        legs.append(item)
    if not legs:
        raise ValueError('waypoints points produced no non-zero movement legs')
    return legs


def _resolve_shuttle_legs(spec: dict[str, Any], defaults: dict[str, Any]) -> list[dict[str, Any]]:
    if spec.get('legs'):
        return resolve_waypoint_legs({'legs': spec['legs']})
    return shuttle_legs(
        spec['start'],
        spec['station'],
        spec['end'],
        cruise_speed=float(spec.get('cruise_speed', defaults['cruise_speed'])),
        accel_dist=float(spec.get('accel_dist', defaults['accel_dist'])),
        station_dwell_ms=float(spec.get('station_dwell_ms', defaults['station_dwell_ms'])),
        end_dwell_ms=float(spec.get('end_dwell_ms', defaults['end_dwell_ms'])),
    )


def _resolve_bob_legs(spec: dict[str, Any], defaults: dict[str, Any]) -> list[dict[str, Any]]:
    target_name = str(spec.get('target') or '')
    center = spec.get('center', spec.get('origin'))
    if center is None:
        raise ValueError(f'bob script for {target_name!r} requires center (or origin)')
    return bob_legs(
        center,
        axis=spec.get('axis', defaults['axis']),
        amplitude=float(spec.get('amplitude', defaults['amplitude'])),
        period_ms=float(spec.get('period_ms', defaults['period_ms'])),
        segments=int(spec.get('segments', defaults['segments'])),
        dwell_ms=float(spec.get('dwell_ms', defaults['dwell_ms'])),
    )


_POSITION_LEG_RESOLVERS = {
    'shuttle': _resolve_shuttle_legs,
    'waypoints': lambda spec, _defaults: resolve_waypoint_legs(spec),
    'bob': _resolve_bob_legs,
}


def _resolve_position_script(spec: dict[str, Any]) -> tuple[list[dict[str, Any]], float, bool]:
    """Single source of truth for leg resolution, initial_delay_ms, and loop."""
    kind = str(spec['kind'])
    resolver = _POSITION_LEG_RESOLVERS.get(kind)
    if resolver is None:
        raise ValueError(f'unsupported position script kind {kind!r}')
    defaults = script_rules()['visual_archetypes'][kind]['defaults']
    legs = resolver(spec, defaults)
    return (
        legs,
        float(spec.get('initial_delay_ms', defaults['initial_delay_ms'])),
        bool(spec.get('loop', defaults['loop'])),
    )


def _resolve_rotate_script(spec: dict[str, Any]) -> tuple[Vec3, float, float, float, bool]:
    """Single source of truth for rotate axis, angle_deg, period_ms, initial_delay_ms, and loop."""
    defaults = script_rules()['visual_archetypes']['rotate']['defaults']
    axis = vec3_tuple(spec.get('axis', defaults['axis']), 'rotate.axis')
    if v_len(axis) <= 1e-6:
        raise ValueError('rotate axis must be non-zero')
    unit_axis = v_unit(axis)
    if 'deg_per_sec' in spec and spec['deg_per_sec'] is not None:
        dps = float(spec['deg_per_sec'])
        if abs(dps) <= 1e-6:
            raise ValueError('rotate deg_per_sec must be non-zero')
        angle_deg = 360.0 if dps > 0 else -360.0
        period_ms = (360.0 / abs(dps)) * 1000.0
    else:
        angle_deg = float(spec.get('angle_deg', defaults['angle_deg']))
        period_ms = float(spec.get('period_ms', defaults['period_ms']))
    if period_ms <= 0:
        raise ValueError('rotate period_ms must be positive')
    initial_delay_ms = float(spec.get('initial_delay_ms', defaults['initial_delay_ms']))
    loop = bool(spec.get('loop', defaults['loop']))
    return unit_axis, angle_deg, period_ms, initial_delay_ms, loop


def _emit_position_legs_script(
    plan: BehaviorPlan,
    owner_id: int,
    target_id: int,
    script_name: str,
    legs: list[dict[str, Any]],
    *,
    initial_delay_ms: float = 0.0,
    loop: bool = True,
) -> None:
    if not legs:
        raise ValueError(f'{script_name}: at least one leg is required')

    lin_prog = bb_guid('Linear Progression')
    interp_vec = bb_guid('Interpolator Vector')
    set_pos = bb_guid('Set Position')
    delayer = bb_guid('Delayer')

    script = plan.graph(owner_id, script_name)
    plan.set_activity(script, START_ACTIVATE_RESET)
    entry = plan.add_io(script, 'input', 'Start')
    plan.set_io_active(entry, True)

    first_leg_in: tuple[int, str] | None = None
    prev_out: tuple[int, str] = entry

    if initial_delay_ms > 0:
        init_pos = plan.node(
            script,
            set_pos,
            'Init Pos',
            {'Position': vec3_str(legs[0]['start'])},
        )
        plan.value((init_pos, 'target'), f'object:{target_id}')
        init_wait = plan.node(
            script,
            delayer,
            'Phase Offset',
            {'Time to Wait': f'{float(initial_delay_ms):.1f}'},
        )
        plan.link(script, prev_out, (init_pos, 'input:In'))
        plan.link(script, (init_pos, 'output:Out'), (init_wait, 'input:In'))
        prev_out = (init_wait, 'output:Out')

    for i, leg in enumerate(legs):
        p0 = vec3_str(leg['start'])
        p1 = vec3_str(leg['end'])
        dur = float(leg['ms'])
        dwell = float(leg.get('dwell_ms', 0.0))

        prog = plan.node(
            script,
            lin_prog,
            f'Leg {i} Prog',
            {'Time': f'{dur:.1f}', 'A': '0.0', 'B': '1.0'},
        )
        plan.value((prog, 'local_param:Time Based'), True)

        interp = plan.node(
            script,
            interp_vec,
            f'Leg {i} Interp',
            {'A': p0, 'B': p1},
        )
        plan.wire((prog, 'output_param:Progression'), (interp, 'input_param:Value'))

        setpos = plan.node(script, set_pos, f'Leg {i} Move')
        plan.value((setpos, 'target'), f'object:{target_id}')
        plan.wire((interp, 'output_param:C'), (setpos, 'input_param:Position'))

        plan.link(script, (prog, 'output:Loop Out'), (interp, 'input:In'))
        plan.link(script, (interp, 'output:Out'), (setpos, 'input:In'))
        plan.link(script, (setpos, 'output:Out'), (prog, 'input:Loop In'), delay=1)

        if first_leg_in is None:
            first_leg_in = (prog, 'input:In')
        plan.link(script, prev_out, (prog, 'input:In'))

        leg_out = (prog, 'output:Out')
        if dwell > 0:
            snap = plan.node(
                script,
                set_pos,
                f'Leg {i} Snap',
                {'Position': p1},
            )
            plan.value((snap, 'target'), f'object:{target_id}')
            wait = plan.node(
                script,
                delayer,
                f'Leg {i} Dwell',
                {'Time to Wait': f'{dwell:.1f}'},
            )
            plan.link(script, leg_out, (snap, 'input:In'))
            plan.link(script, (snap, 'output:Out'), (wait, 'input:In'))
            leg_out = (wait, 'output:Out')
        elif not loop and i == len(legs) - 1:
            snap = plan.node(
                script,
                set_pos,
                f'Leg {i} Snap',
                {'Position': p1},
            )
            plan.value((snap, 'target'), f'object:{target_id}')
            plan.link(script, leg_out, (snap, 'input:In'))
            leg_out = (snap, 'output:Out')

        prev_out = leg_out

    if loop:
        assert first_leg_in is not None
        plan.link(script, prev_out, first_leg_in, delay=1)


def _emit_position_archetype(
    plan: BehaviorPlan,
    owner_id: int,
    spec: dict[str, Any],
    context: ScriptContext,
) -> None:
    target_name = str(spec['target'])
    target_id = resolve_target(context.objects_by_name, target_name)
    legs, initial_delay_ms, loop = _resolve_position_script(spec)
    _emit_position_legs_script(
        plan,
        owner_id=owner_id,
        target_id=target_id,
        script_name=default_script_name(spec),
        legs=legs,
        initial_delay_ms=initial_delay_ms,
        loop=loop,
    )


def _compile_position_schedule(spec: dict[str, Any]) -> dict[str, Any]:
    kind = str(spec['kind'])
    target = str(spec.get('target') or '')
    legs, initial_delay_ms, loop = _resolve_position_script(spec)
    keyframes: list[dict[str, Any]] = []
    t_ms = 0.0
    if initial_delay_ms > 0:
        keyframes.append({'time_ms': 0.0, 'position': list(legs[0]['start']), 'phase': 'delay'})
        t_ms = initial_delay_ms
    keyframes.append({'time_ms': t_ms, 'position': list(legs[0]['start']), 'phase': 'leg_0_start'})
    cycle_ms = 0.0
    for i, leg in enumerate(legs):
        dur = float(leg['ms'])
        t_ms += dur
        cycle_ms += dur
        keyframes.append({'time_ms': t_ms, 'position': list(leg['end']), 'phase': f'leg_{i}_end'})
        dwell = float(leg.get('dwell_ms', 0.0))
        if dwell > 0:
            t_ms += dwell
            cycle_ms += dwell
            keyframes.append(
                {'time_ms': t_ms, 'position': list(leg['end']), 'phase': f'leg_{i}_dwell_end'}
            )
    return {
        'id': str(spec.get('id') or default_script_name(spec)),
        'kind': kind,
        'target': target,
        'initial_delay_ms': initial_delay_ms,
        'loop': loop,
        'cycle_ms': cycle_ms,
        'legs': legs,
        'keyframes': keyframes,
    }


@SCRIPT_EMITTERS.decorator('shuttle')
def emit_shuttle(
    plan: BehaviorPlan, owner_id: int, spec: dict[str, Any], context: ScriptContext
) -> None:
    _emit_position_archetype(plan, owner_id, spec, context)


@SCRIPT_EMITTERS.decorator('waypoints')
def emit_waypoints(
    plan: BehaviorPlan, owner_id: int, spec: dict[str, Any], context: ScriptContext
) -> None:
    _emit_position_archetype(plan, owner_id, spec, context)


@SCRIPT_EMITTERS.decorator('bob')
def emit_bob(
    plan: BehaviorPlan, owner_id: int, spec: dict[str, Any], context: ScriptContext
) -> None:
    _emit_position_archetype(plan, owner_id, spec, context)


for _pos_kind in ('shuttle', 'waypoints', 'bob'):
    SCRIPT_SCHEDULERS.register(_pos_kind, _compile_position_schedule)


@SCRIPT_EMITTERS.decorator('rotate')
def emit_rotate(
    plan: BehaviorPlan,
    owner_id: int,
    spec: dict[str, Any],
    context: ScriptContext,
) -> None:
    target_name = str(spec['target'])
    target_id = resolve_target(context.objects_by_name, target_name)
    unit_axis, angle_deg, period_ms, initial_delay_ms, loop = _resolve_rotate_script(spec)

    lin_prog = bb_guid('Linear Progression')
    rotate_bb = bb_guid('Rotate')
    delayer = bb_guid('Delayer')

    script = plan.graph(owner_id, default_script_name(spec))
    plan.set_activity(script, START_ACTIVATE_RESET)
    entry = plan.add_io(script, 'input', 'Start')
    plan.set_io_active(entry, True)

    prev_out = entry
    if initial_delay_ms > 0:
        wait = plan.node(
            script,
            delayer,
            'Phase Offset',
            {'Time to Wait': f'{initial_delay_ms:.1f}'},
        )
        plan.link(script, prev_out, (wait, 'input:In'))
        prev_out = (wait, 'output:Out')

    radians_total = math.radians(angle_deg)
    prog = plan.node(
        script,
        lin_prog,
        'Angle Prog',
        {'Time': f'{period_ms:.1f}', 'A': '0.0', 'B': f'{radians_total:.6f}'},
    )
    plan.value((prog, 'local_param:Time Based'), True)

    rot_step = plan.node(
        script,
        rotate_bb,
        'Rotate Step',
        {'Axis Of Rotation': vec3_str(unit_axis), 'Hierarchy': True},
    )
    plan.value((rot_step, 'target'), f'object:{target_id}')
    plan.wire((prog, 'output_param:Delta'), (rot_step, 'input_param:Angle Of Rotation'))

    rot_fin = plan.node(
        script,
        rotate_bb,
        'Rotate Finish',
        {'Axis Of Rotation': vec3_str(unit_axis), 'Hierarchy': True},
    )
    plan.value((rot_fin, 'target'), f'object:{target_id}')
    plan.wire((prog, 'output_param:Delta'), (rot_fin, 'input_param:Angle Of Rotation'))

    plan.link(script, prev_out, (prog, 'input:In'))
    plan.link(script, (prog, 'output:Loop Out'), (rot_step, 'input:In'))
    plan.link(script, (rot_step, 'output:Out'), (prog, 'input:Loop In'), delay=1)
    plan.link(script, (prog, 'output:Out'), (rot_fin, 'input:In'))
    if loop:
        plan.link(script, (rot_fin, 'output:Out'), (prog, 'input:In'), delay=1)


@SCRIPT_SCHEDULERS.decorator('rotate')
def _compile_rotate_schedule(spec: dict[str, Any]) -> dict[str, Any]:
    target = str(spec.get('target') or '')
    unit_axis, angle_deg, period_ms, initial_delay_ms, loop = _resolve_rotate_script(spec)
    keyframes = [
        {'time_ms': initial_delay_ms + period_ms * frac, 'angle_deg': angle_deg * frac}
        for frac in (0.0, 0.25, 0.5, 0.75, 1.0)
    ]
    return {
        'id': str(spec.get('id') or default_script_name(spec)),
        'kind': 'rotate',
        'target': target,
        'axis': list(unit_axis),
        'angle_deg': angle_deg,
        'period_ms': period_ms,
        'initial_delay_ms': initial_delay_ms,
        'loop': loop,
        'cycle_ms': period_ms,
        'keyframes': keyframes,
    }


def compile_keyframe_schedule(spec: dict[str, Any]) -> dict[str, Any]:
    """Compute an analytical keyframe schedule for a registered script spec."""
    kind = str(spec['kind'])
    if kind not in SCRIPT_SCHEDULERS:
        raise ValueError(f'unsupported script kind {kind!r}')
    return SCRIPT_SCHEDULERS.get(kind)(spec)


def evaluate_position_at(
    schedule: dict[str, Any], time_ms: float, *, frame_ms: float | None = None
) -> Vec3:
    """Evaluate expected 3D position for a leg-based visual script schedule at time_ms.

    When `frame_ms` is given, models Virtools `Linear Progression` (`current > max_count`
    with 1-frame loop-close delay) and `Delayer` discrete-frame quantization.
    """
    legs = schedule.get('legs')
    if not legs:
        raise ValueError(f'schedule {schedule.get("id")!r} has no position legs')
    delay = float(schedule.get('initial_delay_ms', 0.0))
    if frame_ms is not None and frame_ms > 0 and delay > 0:
        delay = max(0, math.ceil(delay / frame_ms) - 1) * frame_ms
    if time_ms <= delay:
        return vec3_tuple(legs[0]['start'], 'leg[0].start')
    t = time_ms - delay

    def _leg_span(leg: dict[str, Any]) -> tuple[float, float, float]:
        dur = float(leg['ms'])
        dwell = float(leg.get('dwell_ms', 0.0))
        if frame_ms is None or frame_ms <= 0:
            return dur, dur, dwell
        step_span = math.floor(dur / frame_ms) * frame_ms
        dwell_span = max(0, math.ceil(dwell / frame_ms) - 1) * frame_ms if dwell > 0 else 0.0
        return dur, step_span, dwell_span

    spans = [_leg_span(leg) for leg in legs]
    loop_gap = frame_ms if (frame_ms is not None and frame_ms > 0 and schedule.get('loop', True)) else 0.0
    cycle_ms = sum(step_span + dwell_span for _, step_span, dwell_span in spans) + loop_gap
    if cycle_ms <= 0:
        return vec3_tuple(legs[-1]['end'], 'leg[-1].end')
    if schedule.get('loop', True):
        t = t % cycle_ms
    elif t >= cycle_ms:
        return vec3_tuple(legs[-1]['end'], 'leg[-1].end')

    elapsed = 0.0
    tick_offset = frame_ms if (frame_ms is not None and frame_ms > 0) else 0.0
    for leg, (raw_dur, step_span, dwell_span) in zip(legs, spans):
        if t < elapsed + step_span or (step_span == 0 and t <= elapsed):
            frac = max(0.0, min(1.0, (t - elapsed + tick_offset) / raw_dur))
            return v_lerp(
                vec3_tuple(leg['start'], 'leg.start'),
                vec3_tuple(leg['end'], 'leg.end'),
                frac,
            )
        elapsed += step_span
        if dwell_span > 0:
            if t < elapsed + dwell_span:
                return vec3_tuple(leg['end'], 'leg.end')
            elapsed += dwell_span
    return vec3_tuple(legs[-1]['end'], 'leg[-1].end')


def attach_scripts(
    nmo_in: Path,
    nmo_out: Path,
    scripts_doc: dict[str, Any],
    nmo: Nmo,
) -> None:
    """Attach all declarative Stock-BB scripts in scripts_doc directly into nmo_out."""
    entries = list(scripts_doc.get('scripts', []))
    if not entries:
        if nmo_in.resolve() != nmo_out.resolve():
            nmo_out.write_bytes(nmo_in.read_bytes())
        return

    seen_script_names: set[str] = set()
    for entry in entries:
        sname = default_script_name(entry)
        if sname in seen_script_names:
            raise ValueError(f'duplicate script_name {sname!r} in scripts_doc')
        seen_script_names.add(sname)

    dispatcher_name = str(scripts_doc.get('dispatcher_name') or 'Script_Dispatcher')
    mesh_targets: set[str] = set()
    for entry in entries:
        if entry.get('kind') == 'latch':
            mesh_targets.update(
                m['target']
                for m in latch_schedule(entry)['moves']
                if m.get('solid') in ('before', 'after')
            )
        if entry.get('kind') == 'physics_elevator':
            if entry.get('platform'):
                mesh_targets.add(str(entry['platform']))
            if entry.get('anchor'):
                mesh_targets.add(str(entry['anchor']))

    with tempfile.TemporaryDirectory(prefix='.nmo-scripts-') as tmp:
        tmp_dir = Path(tmp)
        step2 = tmp_dir / 'step2_flags.nmo'
        native_prep = nmo.create_object_with_fields(
            nmo_in,
            step2,
            'CKBeObject',
            dispatcher_name,
            [
                ('has_single_activity', 'true'),
                ('single_activity_flags', str(START_ACTIVATE_RESET)),
            ],
            mesh_targets=mesh_targets or None,
        )
        if native_prep is not None:
            dispatcher_id, by_name, meshes_by_object = native_prep
        else:
            step0 = tmp_dir / 'step0_dispatcher.nmo'
            step1 = tmp_dir / 'step1_has_act.nmo'
            nmo.run(
                'object',
                'create',
                '--class',
                'CKBeObject',
                '--name',
                dispatcher_name,
                str(nmo_in),
                '-o',
                str(step0),
            )
            nmo.run(
                'object',
                'set-field',
                '--name',
                dispatcher_name,
                'has_single_activity',
                'true',
                str(step0),
                '-o',
                str(step1),
            )
            nmo.run(
                'object',
                'set-field',
                '--name',
                dispatcher_name,
                'single_activity_flags',
                str(START_ACTIVATE_RESET),
                str(step1),
                '-o',
                str(step2),
            )

            objects = nmo.data('object', 'list', str(step2))['objects']
            dispatcher_id = next(
                o['id']
                for o in objects
                if o.get('class_name') == 'CKBeObject' and o.get('name') == dispatcher_name
            )
            by_name = {
                o['name']: o['id']
                for o in objects
                if o.get('class_name') == 'CK3dObject' and o.get('name')
            }
            meshes_by_object = {}
            if mesh_targets:
                for obj in nmo.data('object', 'export', '--class', 'CK3dObject', str(step2))[
                    'objects'
                ]:
                    name = obj.get('name')
                    if not name:
                        continue
                    for field in obj.get('fields', []):
                        if field.get('name') == 'current_mesh' and field.get('value'):
                            meshes_by_object[name] = int(field['value'])
                            break

        plan = BehaviorPlan()
        for idx, entry in enumerate(entries):
            kind = str(entry.get('kind') or '')
            if kind not in SCRIPT_EMITTERS:
                raise ValueError(
                    f'unknown script kind {kind!r}; supported: {", ".join(SCRIPT_EMITTERS.names())}'
                )
            emitter = SCRIPT_EMITTERS.get(kind)
            emitter(
                plan,
                dispatcher_id,
                entry,
                ScriptContext(
                    objects_by_name=by_name,
                    meshes_by_object=meshes_by_object,
                    index=idx,
                    dispatcher_name=dispatcher_name,
                ),
            )

        plan_payload = {
            'version': 2,
            'input': str(step2),
            'output': str(nmo_out),
            'operations': plan.ops,
        }
        if not nmo.apply_edit_plan(step2, nmo_out, plan_payload):
            plan_path = tmp_dir / 'scripts_plan.json'
            plan_path.write_text(json.dumps(plan_payload, indent=1), encoding='utf-8')
            nmo.run('patch', 'apply', str(plan_path))
