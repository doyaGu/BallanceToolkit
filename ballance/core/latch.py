"""One-shot locks made of stock proximity tests, graph links and fixed convex bodies."""

from .behavior_graph import (
    START_ACTIVATE_RESET,
    bb_guid,
    default_script_name,
    op_guid,
    resolve_target,
    type_guid,
    vec3_str,
)
from .geometry import number, vector


def latch_schedule(spec):
    """The time of activation is deliberately unknown until the simulation runs."""
    allowed = {'kind', 'id', 'script_name', 'mode', 'sensors', 'moves', 'duration_ms', 'sector'}
    if set(spec) - allowed or not isinstance(spec.get('id'), str) or not spec['id'].strip():
        raise ValueError(
            'latch needs an id, sensors and moves; unknown fields: ' + str(set(spec) - allowed)
        )
    mode = spec.get('mode', 'all')
    sensors = spec.get('sensors')
    moves = spec.get('moves')
    if mode not in ('any', 'all', 'sequence', 'collect'):
        raise ValueError('latch mode must be any, all, sequence or collect')
    limit = 5 if mode == 'collect' else 32
    if not isinstance(sensors, list) or not 1 <= len(sensors) <= limit:
        raise ValueError(f'{mode} requires 1..{limit} sensors')
    sector = spec.get('sector', 1)
    if type(sector) is not int or sector < 1:
        raise ValueError('Invalid latch sector')
    for sensor in sensors:
        if not isinstance(sensor, dict) or set(sensor) != {'body', 'socket', 'radius'}:
            raise ValueError('Each sensor requires body, socket and radius')
        if (
            not all(isinstance(sensor[k], str) and sensor[k] for k in ('body', 'socket'))
            or sensor['body'] == sensor['socket']
            or number(sensor['radius'], 'radius') <= 0
        ):
            raise ValueError('Sensor needs distinct entities and a positive radius')
    if not isinstance(moves, list) or not moves:
        raise ValueError('A latch needs at least one move')
    seen = set()
    for move in moves:
        if not isinstance(move, dict) or set(move) - {'target', 'from', 'to', 'solid'}:
            raise ValueError('Moves accept target, from, to, solid')
        target = move.get('target')
        if not isinstance(target, str) or not target or target in seen:
            raise ValueError('Latch targets must be unique names')
        seen.add(target)
        if move.get('solid', 'never') not in ('never', 'before', 'after'):
            raise ValueError('solid must be before, after or never')
        for key in ('from', 'to'):
            vector(move.get(key), key)
    duration = number(spec.get('duration_ms', 1000), 'duration_ms')
    if duration <= 0:
        raise ValueError('duration_ms must be positive')
    return dict(
        kind='latch',
        id=spec['id'],
        script_name=default_script_name(spec),
        sector=sector,
        mode=mode,
        sensors=sensors,
        moves=moves,
        duration_ms=duration,
    )


def emit_latch(plan, owner, spec, context):
    schedule = latch_schedule(spec)
    graph = plan.graph(owner, schedule['script_name'])
    plan.set_activity(graph, START_ACTIVATE_RESET)
    start = plan.add_io(graph, 'input', 'Start')
    plan.set_io_active(start, True)

    def ref(name):
        return f'object:{resolve_target(context.objects_by_name, name)}'

    def node(kind, label, **args):
        return plan.node(graph, bb_guid(kind), label, args)

    def link(src, dst, pin='In', delay=0):
        plan.link(graph, src, (dst, 'input:' + pin), delay=delay)

    def event(label):
        name = spec['id'] + '_' + label
        send = node('Send Message', name, Dest=f'object:{owner}')
        plan.value((send, 'target'), f'object:{owner}')
        plan.value((send, 'input_param:Message'), name, message=True)
        return send

    def collider(name):
        mesh = resolve_target(context.meshes_by_object, name, 'collider mesh')
        bb = node(
            'Physicalize',
            'Lock ' + name,
            **{
                'Fixed ?': True,
                'Friction': '0.8',
                'Elasticity': '0.0',
                'Mass': '150',
                'Start Frozen': False,
                'Enable Collision': True,
                'Automatic Calculate Mass Center': True,
                'Linear Speed Dampening': '0.1',
                'Rot Speed Dampening': '0.1',
                'Collision Surface': name + '_Surface',
                'Convex': f'object:{mesh}',
            },
        )
        plan.value((bb, 'target'), ref(name))
        return bb

    engaged = event('Engaged')
    final = (engaged, 'output:Out')
    for move in schedule['moves']:
        if move.get('solid') == 'before':
            gate = collider(move['target'])
            link(start, gate, 'Physicalize')
            start = (gate, 'output:Out1')
            link(final, gate, 'Unphysicalize')
            final = (gate, 'output:Out2')

    cell = node('Get Cell', 'Read sector', **{'Row Index': 0, 'Column Index': 1})
    plan.wire(plan.by_name(graph, 'IngameParameter', type_guid('Array')), (cell, 'target'))
    switch = node('Binary Switch', 'Sector active')
    active = plan.operation(
        graph,
        op_guid('Equal'),
        type_guid('Boolean'),
        'Current',
        (cell, 'output_param:Cell Value'),
        plan.local(graph, type_guid('Integer'), 'Sector', schedule['sector']),
    )
    plan.wire(active, (switch, 'input_param:Condition'))
    link(start, cell, delay=75)
    link((cell, 'output:Found'), switch)
    link((switch, 'output:False'), cell, delay=10)

    # Only one control token circulates. For collect, the current graph node encodes
    # which sockets have fired. A held sensor can never count twice.
    sensors = schedule['sensors']
    mode = schedule['mode']
    full = (1 << len(sensors)) - 1
    masks = range(full) if mode == 'collect' else [(1 << i) - 1 for i in range(len(sensors))]
    tests = {}
    for mask in masks:
        remaining = [i for i in range(len(sensors)) if not mask & (1 << i)]
        for i in remaining if mode == 'collect' else remaining[:1]:
            sensor = sensors[i]
            check = node(
                'Proximity',
                f'Sense {mask}:{i}',
                **{
                    'Object B': ref(sensor['socket']),
                    'Distance': str(float(sensor['radius'])),
                    'Barycenter': False,
                },
            )
            body = sensor['body']
            if body in ('Ball_Wood', 'Ball_Paper', 'Ball_Stone'):
                player = plan.operation(
                    graph,
                    op_guid('Convert'),
                    type_guid('3D Entity'),
                    'Player',
                    plan.local(graph, type_guid('String'), 'Ball', body),
                )
                plan.wire(player, (check, 'input_param:Object A'))
            else:
                plan.value((check, 'input_param:Object A'), ref(body))
            tests[mask, i] = check

    def first(mask):
        return next(tests[mask, i] for i in range(len(sensors)) if (mask, i) in tests)

    link((switch, 'output:True'), first(0))
    for (mask, i), check in tests.items():
        advanced = mask | (1 << i)
        hit = engaged if mode == 'any' or advanced == full else first(advanced)
        if mode == 'all':
            miss = first(0)
        elif mode == 'any':
            miss = first(advanced) if advanced != full else first(0)
        elif mode == 'collect':
            miss = next(
                (tests[mask, j] for j in range(i + 1, len(sensors)) if (mask, j) in tests),
                first(mask),
            )
        else:
            miss = check
        for pin in ('Out Range', 'Exit Range'):
            link((check, 'output:' + pin), miss, delay=1)
        for pin in ('In Range', 'Enter Range'):
            link((check, 'output:' + pin), hit)

    timer = node('Linear Progression', 'Move', Time=str(schedule['duration_ms']), A='0.0', B='1.0')
    plan.value((timer, 'local_param:Time Based'), True)
    link(final, timer)
    tick = (timer, 'output:Loop Out')
    final = (timer, 'output:Out')
    for move in schedule['moves']:
        name = move['target']
        end = vec3_str(move['to'])
        tween = node('Interpolator Vector', 'Travel ' + name, A=vec3_str(move['from']), B=end)
        plan.wire((timer, 'output_param:Progression'), (tween, 'input_param:Value'))
        link(tick, tween)
        pos = node('Set Position', 'Translate ' + name)
        plan.wire((tween, 'output_param:C'), (pos, 'input_param:Position'))
        plan.value((pos, 'target'), ref(name))
        link((tween, 'output:Out'), pos)
        tick = (pos, 'output:Out')
        seat = node('Set Position', 'Dock ' + name, Position=end)
        plan.value((seat, 'target'), ref(name))
        link(final, seat)
        final = (seat, 'output:Out')
    link(tick, timer, 'Loop In', delay=1)
    for move in schedule['moves']:
        if move.get('solid') == 'after':
            deck = collider(move['target'])
            link(final, deck, 'Physicalize')
            final = (deck, 'output:Out1')
    link(final, event('Locked'))
