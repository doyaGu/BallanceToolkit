"""Pure-Stock-BB physical ball-carrying elevator timing, emitter, and schedule.

Emits a two-script Virtools 2.1 state machine (`<name> Cycle` + `<name> Controller`)
using only retail Stock BBs (`Physicalize`, `Set Physics Slider`, `SetPhysicsForce`,
`Physics WakeUp`, `Delayer`, `Send Message`, `Wait Message`, `Activate Script`,
`Deactivate Script`, `Set Position`, `Set Orientation`, `Get Cell`,
`Binary Switch`, `Switch On Parameter`, `Identity`, `Get Object By Name`, `Equal`).
Supports mid-ride `"Ball Off"` reset/respawn recovery and `"Checkpoint reached"`
sector activation handoff inside a single release `.nmo` file.
"""

from __future__ import annotations

import math
from typing import Any

from .behavior_graph import (
    START_ACTIVATE_RESET,
    BehaviorPlan,
    ScriptContext,
    bb_guid,
    default_script_name,
    op_guid,
    resolve_target,
    script_rules,
    type_guid,
    vec3_str,
    vec3_tuple,
)


def elevator_timing(spec: dict[str, Any]) -> dict[str, float]:
    """Compute calibrated phase timings and physics parameters for a physics_elevator."""
    defaults = script_rules()['physics_elevator_defaults']
    rise = float(spec['rise'])
    if rise <= 0:
        raise ValueError('physics_elevator rise must be positive')
    mass = float(spec.get('mass', defaults['platform_mass']))
    if mass <= 0:
        raise ValueError('physics_elevator mass must be positive')
    up_force = float(
        spec.get('up_force', defaults['up_force'] * (mass / float(defaults['platform_mass'])))
    )
    bottom_dwell_ms = float(spec.get('bottom_dwell_ms', defaults['bottom_dwell_ms']))
    top_dwell_ms = float(spec.get('top_dwell_ms', defaults['top_dwell_ms']))
    ascent_ms = float(
        spec.get(
            'ascent_ms',
            max(600.0, (rise / float(defaults['nominal_ascent_speed'])) * 1000.0 + 400.0),
        )
    )
    descent_ms = float(
        spec.get(
            'descent_ms',
            max(600.0, (rise / float(defaults['nominal_descent_speed'])) * 1000.0 + 400.0),
        )
    )
    initial_delay_ms = float(spec.get('initial_delay_ms', defaults['initial_delay_ms']))
    return {
        'rise': rise,
        'mass': mass,
        'friction': float(spec.get('friction', defaults['platform_friction'])),
        'elasticity': float(spec.get('elasticity', defaults['platform_elasticity'])),
        'linear_damping': float(spec.get('linear_damping', defaults['linear_damping'])),
        'rot_damping': float(spec.get('rot_damping', defaults['rot_damping'])),
        'up_force': up_force,
        'bottom_dwell_ms': bottom_dwell_ms,
        'ascent_ms': ascent_ms,
        'top_dwell_ms': top_dwell_ms,
        'up_hold_ms': ascent_ms + top_dwell_ms,
        'descent_ms': descent_ms,
        'initial_delay_ms': initial_delay_ms,
        'cycle_ms': bottom_dwell_ms + ascent_ms + top_dwell_ms + descent_ms,
    }


def emit_physics_elevator(
    plan: BehaviorPlan,
    owner_id: int,
    spec: dict[str, Any],
    context: ScriptContext,
) -> None:
    """Emit a pure-Stock-BB physical elevator with Ball Off & sector-switch reset."""
    by_name = context.objects_by_name
    meshes_by_obj = context.meshes_by_object
    seq_index = context.index
    defaults = script_rules()['physics_elevator_defaults']
    lifecycle = defaults['lifecycle']

    plat_name = str(spec['platform'])
    anc_name = str(spec['anchor'])
    ax0_name = str(spec['axis_start'])
    ax1_name = str(spec['axis_end'])

    plat_id = resolve_target(by_name, plat_name, 'platform')
    anc_id = resolve_target(by_name, anc_name, 'anchor')
    ax0_id = resolve_target(by_name, ax0_name, 'axis_start')
    ax1_id = resolve_target(by_name, ax1_name, 'axis_end')

    plat_mesh_id = meshes_by_obj.get(plat_name)
    anc_mesh_id = meshes_by_obj.get(anc_name)
    if not plat_mesh_id or not anc_mesh_id:
        raise ValueError(
            f'physics_elevator {plat_name!r} and {anc_name!r} must have valid CKMesh references'
        )

    params = elevator_timing(spec)
    rise = params['rise']
    rest_pos = vec3_tuple(spec['rest_position'], 'rest_position')
    yaw_rad = math.radians(float(spec.get('yaw', 0.0)))
    rest_dir = (math.sin(yaw_rad), 0.0, math.cos(yaw_rad))
    rest_up = (0.0, 1.0, 0.0)
    sector = spec.get('sector')
    if sector is not None:
        sector = int(sector)
        if sector < 0:
            raise ValueError('physics_elevator sector must be >= 0 or null')
        if sector == 0:
            sector = None

    script_base = default_script_name(spec)
    cycle_name = f'{script_base} Cycle'
    ctrl_name = f'{script_base} Controller'
    msg_up = f'Elev_Up_{seq_index}'
    msg_dn = f'Elev_Down_{seq_index}'

    # --- Script 1: Pure timing Cycle (NOT auto-active; zero physics BBs) ---
    cycle = plan.graph(owner_id, cycle_name)
    plan.set_activity(cycle, 0)
    c_entry = plan.add_io(cycle, 'input', 'Start')
    plan.set_io_active(c_entry, True)

    delayer_bb = bb_guid('Delayer')
    send_msg_bb = bb_guid('Send Message')

    c_prev = c_entry
    if params['initial_delay_ms'] > 0:
        d_init = plan.node(
            cycle,
            delayer_bb,
            'Initial Delay',
            {'Time to Wait': f'{params["initial_delay_ms"]:.1f}'},
        )
        plan.link(cycle, c_prev, (d_init, 'input:In'))
        c_prev = (d_init, 'output:Out')

    d_bot = plan.node(
        cycle,
        delayer_bb,
        'Bottom Dwell',
        {'Time to Wait': f'{max(100.0, params["bottom_dwell_ms"]):.1f}'},
    )
    send_up = plan.node(cycle, send_msg_bb, 'Cmd Up', {'Dest': f'object:{owner_id}'})
    plan.value((send_up, 'input_param:Message'), msg_up, message=True)
    plan.value((send_up, 'target'), f'object:{owner_id}')

    d_up_top = plan.node(
        cycle,
        delayer_bb,
        'Ascend And Top Dwell',
        {'Time to Wait': f'{params["up_hold_ms"]:.1f}'},
    )
    send_dn = plan.node(cycle, send_msg_bb, 'Cmd Down', {'Dest': f'object:{owner_id}'})
    plan.value((send_dn, 'input_param:Message'), msg_dn, message=True)
    plan.value((send_dn, 'target'), f'object:{owner_id}')

    d_dn = plan.node(
        cycle,
        delayer_bb,
        'Descend',
        {'Time to Wait': f'{params["descent_ms"]:.1f}'},
    )

    plan.link(cycle, c_prev, (d_bot, 'input:In'))
    plan.link(cycle, (d_bot, 'output:Out'), (send_up, 'input:In'))
    plan.link(cycle, (send_up, 'output:Out'), (d_up_top, 'input:In'))
    plan.link(cycle, (d_up_top, 'output:Out'), (send_dn, 'input:In'))
    plan.link(cycle, (send_dn, 'output:Out'), (d_dn, 'input:In'))
    plan.link(cycle, (d_dn, 'output:Out'), (d_bot, 'input:In'), delay=1)

    # --- Script 2: Auto-active Controller (owns physics bodies, slider, force & resets) ---
    ctrl = plan.graph(owner_id, ctrl_name)
    plan.set_activity(ctrl, START_ACTIVATE_RESET)
    entry = plan.add_io(ctrl, 'input', 'Start')
    plan.set_io_active(entry, True)

    all_gp = plan.by_name(ctrl, str(lifecycle['gameplay_group']), type_guid('BeObject'))
    cycle_ref = plan.by_name(ctrl, cycle_name, type_guid('Script'))

    phys_anc = plan.node(
        ctrl,
        bb_guid('Physicalize'),
        'Phys Anchor',
        {
            'Fixed ?': True,
            'Friction': '0.5',
            'Elasticity': '0.0',
            'Mass': '1.0',
            'Start Frozen': False,
            'Enable Collision': False,
            'Automatic Calculate Mass Center': True,
            'Linear Speed Dampening': '0.1',
            'Rot Speed Dampening': '0.1',
            'Collision Surface': f'{anc_name}_Surf',
            'Convex': f'object:{anc_mesh_id}',
        },
    )
    plan.value((phys_anc, 'target'), f'object:{anc_id}')

    phys_plat = plan.node(
        ctrl,
        bb_guid('Physicalize'),
        'Phys Platform',
        {
            'Fixed ?': False,
            'Friction': f'{params["friction"]:.4f}',
            'Elasticity': f'{params["elasticity"]:.4f}',
            'Mass': f'{params["mass"]:.4f}',
            'Start Frozen': False,
            'Enable Collision': True,
            'Automatic Calculate Mass Center': True,
            'Linear Speed Dampening': f'{params["linear_damping"]:.4f}',
            'Rot Speed Dampening': f'{params["rot_damping"]:.4f}',
            'Collision Surface': f'{plat_name}_Surf',
            'Convex': f'object:{plat_mesh_id}',
        },
    )
    plan.value((phys_plat, 'target'), f'object:{plat_id}')

    # IVP slider sign: positive limit moves along -axis; Axis0->Axis1 = +Y => [-rise, 0.0] lifts [y0, y0+rise].
    slider = plan.node(
        ctrl,
        bb_guid('Set Physics Slider'),
        'Elev Slider',
        {
            'Object2': f'object:{anc_id}',
            'Axis first Point': f'object:{ax0_id}',
            'Axis second Point': f'object:{ax1_id}',
            'Limitations (meter)': True,
            'Lower Limit': f'{-rise:.4f}',
            'Upper Limit': '0.0',
        },
    )
    plan.value((slider, 'target'), f'object:{plat_id}')

    up_force = plan.node(
        ctrl,
        bb_guid('SetPhysicsForce'),
        'Elev Up Force',
        {
            'Position': '0,0,0',
            'Pos Referential': f'object:{plat_id}',
            'Direction': '0,1,0',
            'Force Value': f'{params["up_force"]:.4f}',
        },
    )
    plan.value((up_force, 'target'), f'object:{plat_id}')

    wake = plan.node(ctrl, bb_guid('Physics WakeUp'), 'Wake Platform')
    plan.value((wake, 'target'), f'object:{plat_id}')

    stop_cycle = plan.node(ctrl, bb_guid('Deactivate Script'), 'Stop Cycle')
    plan.wire(cycle_ref, (stop_cycle, 'input_param:Script'))

    start_cycle = plan.node(ctrl, bb_guid('Activate Script'), 'Start Cycle', {'Reset ?': True})
    plan.wire(cycle_ref, (start_cycle, 'input_param:Script'))

    reset_pos = plan.node(
        ctrl,
        bb_guid('Set Position'),
        'Reset Pos',
        {'Position': vec3_str(rest_pos)},
    )
    plan.value((reset_pos, 'target'), f'object:{plat_id}')

    reset_ori = plan.node(
        ctrl,
        bb_guid('Set Orientation'),
        'Reset Ori',
        {'Dir': vec3_str(rest_dir), 'Up': vec3_str(rest_up)},
    )
    plan.value((reset_ori, 'target'), f'object:{plat_id}')

    # Mode flag (Float): 1.0 = sync & start (if sector matches), 0.0 = park at rest pose.
    mode_var = plan.local(ctrl, type_guid('Float'), 'Sync Mode', '0.0')
    set_sync = plan.node(ctrl, bb_guid('Identity'), 'Set Mode Sync', {'pIn 0': '1.0'})
    plan.wire((set_sync, 'output_param:pOut 0'), mode_var)
    set_park = plan.node(ctrl, bb_guid('Identity'), 'Set Mode Park', {'pIn 0': '0.0'})
    plan.wire((set_park, 'output_param:pOut 0'), mode_var)

    mode_sw = plan.node(
        ctrl,
        bb_guid('Switch On Parameter'),
        'Check Sync Mode',
        {'Pin 1': '1.0'},
    )
    plan.wire(mode_var, (mode_sw, 'input_param:Test'))

    # Waiters on All_Gameplay and owner dispatcher
    wait_msg_bb = bb_guid('Wait Message')

    w_boot = plan.node(ctrl, wait_msg_bb, 'Wait Boot Or Respawn')
    plan.value((w_boot, 'input_param:Message'), str(lifecycle['boot_message']), message=True)
    plan.wire(all_gp, (w_boot, 'target'))

    w_death = plan.node(ctrl, wait_msg_bb, 'Wait Ball Off')
    plan.value((w_death, 'input_param:Message'), str(lifecycle['death_message']), message=True)
    plan.wire(all_gp, (w_death, 'target'))

    w_cp = plan.node(ctrl, wait_msg_bb, 'Wait Checkpoint')
    plan.value(
        (w_cp, 'input_param:Message'), str(lifecycle['sector_change_message']), message=True
    )
    plan.wire(all_gp, (w_cp, 'target'))

    stop_waiters = []
    for stop_msg in lifecycle['stop_messages']:
        w_stop = plan.node(ctrl, wait_msg_bb, f'Wait {stop_msg}')
        plan.value((w_stop, 'input_param:Message'), str(stop_msg), message=True)
        plan.wire(all_gp, (w_stop, 'target'))
        stop_waiters.append(w_stop)

    # Phase command listeners: deliberately NOT armed at Entry or while parked!
    # Stopped via Wait Message.Stop during Teardown and armed with delay=1 only on Start
    # so any in-flight Elev_Up/Elev_Down from a torn-down cycle can never queue a stale force.
    w_up = plan.node(ctrl, wait_msg_bb, 'Wait Up')
    plan.value((w_up, 'input_param:Message'), msg_up, message=True)
    plan.value((w_up, 'target'), f'object:{owner_id}')

    w_dn = plan.node(ctrl, wait_msg_bb, 'Wait Down')
    plan.value((w_dn, 'input_param:Message'), msg_dn, message=True)
    plan.value((w_dn, 'target'), f'object:{owner_id}')

    # Entry arms lifecycle watchers only (w_up/w_dn stay disarmed until Start).
    plan.link(ctrl, entry, (w_boot, 'input:In'))
    plan.link(ctrl, entry, (w_death, 'input:In'))
    plan.link(ctrl, entry, (w_cp, 'input:In'))
    for w_stop in stop_waiters:
        plan.link(ctrl, entry, (w_stop, 'input:In'))

    # Up / Down force toggles (never touch slider/physicalize!)
    plan.link(ctrl, (w_up, 'output:Out'), (up_force, 'input:Create'))
    plan.link(ctrl, (w_up, 'output:Out'), (w_up, 'input:In'), delay=1)
    plan.link(ctrl, (up_force, 'output:Out1'), (wake, 'input:In'))

    plan.link(ctrl, (w_dn, 'output:Out'), (up_force, 'input:Shutdown'))
    plan.link(ctrl, (w_dn, 'output:Out'), (wake, 'input:In'))
    plan.link(ctrl, (w_dn, 'output:Out'), (w_dn, 'input:In'), delay=1)

    # Lifecycle triggers -> Mode -> Teardown -> Optional Start
    # 1. Boot / Respawn ("Counter active", one-shot; re-armed by Ball Off!)
    plan.link(ctrl, (w_boot, 'output:Out'), (set_sync, 'input:In'))
    # 2. Checkpoint reached (re-armed; delay 1 frame after activate Sektor writes IngameParameter[0,1])
    plan.link(ctrl, (w_cp, 'output:Out'), (set_sync, 'input:In'), delay=1)
    plan.link(ctrl, (w_cp, 'output:Out'), (w_cp, 'input:In'), delay=1)
    # 3. Ball Off -> Park immediately at rest pose + re-arm Wait Boot/Respawn + re-arm Wait Ball Off
    plan.link(ctrl, (w_death, 'output:Out'), (set_park, 'input:In'))
    plan.link(ctrl, (w_death, 'output:Out'), (w_boot, 'input:In'), delay=2)
    plan.link(ctrl, (w_death, 'output:Out'), (w_death, 'input:In'), delay=1)
    # 4. Stop messages -> Park cleanly
    for w_stop in stop_waiters:
        plan.link(ctrl, (w_stop, 'output:Out'), (set_park, 'input:In'))

    # Shared Teardown sequence (stops cycle & phase waiters, removes force & slider, unphysicalizes, snaps pose)
    plan.link(ctrl, (set_sync, 'output:Out'), (stop_cycle, 'input:In'))
    plan.link(ctrl, (set_park, 'output:Out'), (stop_cycle, 'input:In'))
    plan.link(ctrl, (stop_cycle, 'output:Out'), (w_up, 'input:Stop'))
    plan.link(ctrl, (stop_cycle, 'output:Out'), (w_dn, 'input:Stop'))
    plan.link(ctrl, (stop_cycle, 'output:Out'), (up_force, 'input:Shutdown'))
    plan.link(ctrl, (stop_cycle, 'output:Out'), (slider, 'input:Shutdown'))
    plan.link(ctrl, (slider, 'output:Out2'), (phys_plat, 'input:Unphysicalize'))
    plan.link(ctrl, (phys_plat, 'output:Out2'), (phys_anc, 'input:Unphysicalize'))
    plan.link(ctrl, (phys_anc, 'output:Out2'), (reset_pos, 'input:In'))
    plan.link(ctrl, (reset_pos, 'output:Out'), (reset_ori, 'input:In'))
    plan.link(ctrl, (reset_ori, 'output:Out'), (mode_sw, 'input:In'))

    # If Sync mode (Out 1), check sector eligibility then start
    if sector is not None:
        ingame_arr = plan.by_name(ctrl, str(lifecycle['sector_array']), type_guid('Array'))
        get_sec = plan.node(
            ctrl,
            bb_guid('Get Cell'),
            'Read Active Sector',
            {
                'Row Index': int(lifecycle['sector_row']),
                'Column Index': int(lifecycle['sector_column']),
            },
        )
        plan.wire(ingame_arr, (get_sec, 'target'))
        sec_const = plan.local(ctrl, type_guid('Integer'), 'Target Sector', sector)
        is_sec = plan.operation(
            ctrl,
            op_guid('Equal'),
            type_guid('Boolean'),
            f'Is Sector {sector}',
            (get_sec, 'output_param:Cell Value'),
            sec_const,
        )
        sec_sw = plan.node(ctrl, bb_guid('Binary Switch'), 'Sector Match')
        plan.wire(is_sec, (sec_sw, 'input_param:Condition'))

        plan.link(ctrl, (mode_sw, 'output:Out 1'), (get_sec, 'input:In'))
        plan.link(ctrl, (get_sec, 'output:Found'), (sec_sw, 'input:In'))
        start_trigger: tuple[int, str] = (sec_sw, 'output:True')
    else:
        start_trigger = (mode_sw, 'output:Out 1')

    plan.link(ctrl, start_trigger, (phys_anc, 'input:Physicalize'))
    plan.link(ctrl, (phys_anc, 'output:Out1'), (phys_plat, 'input:Physicalize'))
    plan.link(ctrl, (phys_plat, 'output:Out1'), (slider, 'input:Create'))
    plan.link(ctrl, (slider, 'output:Out1'), (start_cycle, 'input:In'))
    plan.link(ctrl, (slider, 'output:Out1'), (w_up, 'input:In'), delay=1)
    plan.link(ctrl, (slider, 'output:Out1'), (w_dn, 'input:In'), delay=1)


def compile_elevator_schedule(spec: dict[str, Any]) -> dict[str, Any]:
    """Build the analytical phase schedule for a physics_elevator script spec."""
    params = elevator_timing(spec)
    target = str(spec.get('target') or spec.get('platform') or '')
    rest = list(vec3_tuple(spec['rest_position'], 'rest_position'))
    top = [rest[0], rest[1] + params['rise'], rest[2]]
    t0 = params['initial_delay_ms']
    t1 = t0 + params['bottom_dwell_ms']
    t2 = t1 + params['ascent_ms']
    t3 = t2 + params['top_dwell_ms']
    t4 = t3 + params['descent_ms']
    return {
        'id': str(spec.get('id') or default_script_name(spec)),
        'kind': 'physics_elevator',
        'target': target,
        'sector': spec.get('sector'),
        'rest_position': rest,
        'top_position': top,
        'rise': params['rise'],
        'timing': params,
        'keyframes': [
            {'time_ms': t0, 'position': rest, 'phase': 'bottom_dwell_start'},
            {'time_ms': t1, 'position': rest, 'phase': 'ascent_start'},
            {'time_ms': t2, 'position': top, 'phase': 'top_dwell_start'},
            {'time_ms': t3, 'position': top, 'phase': 'descent_start'},
            {'time_ms': t4, 'position': rest, 'phase': 'cycle_end'},
        ],
    }
