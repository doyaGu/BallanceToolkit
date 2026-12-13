"""Check an authored puzzle graph independently of physical sector activation.

Edges represent traversal, interaction or respawn. A region may be revisited in
another state. Only explicit edges change state. Reaching a finish ends the run.
"""

from collections import defaultdict, deque


def _ids(values, label):
    if (
        not isinstance(values, list)
        or not all(isinstance(s, str) and s.strip() for s in values)
        or len(values) != len(set(values))
    ):
        raise ValueError(f'{label} must be a list of unique names')
    return frozenset(values)


def analyze_progression(spec, *, sectors=None, limit=50000):
    if not isinstance(spec, dict) or set(spec) - {
        'regions',
        'start',
        'finish',
        'flags',
        'initial',
        'edges',
    }:
        raise ValueError('progression accepts regions, start, finish, flags, initial and edges')
    regions = spec.get('regions')
    if not isinstance(regions, dict) or not regions:
        raise ValueError('regions maps each region name to its sector')
    _ids(list(regions), 'regions')
    if any(
        type(s) is not int or s < 1 or (sectors is not None and s > sectors)
        for s in regions.values()
    ):
        raise ValueError('Each region needs a valid sector number')
    start = spec.get('start')
    finish = _ids(spec.get('finish'), 'finish')
    if not isinstance(start, str) or start not in regions or not finish or finish - set(regions):
        raise ValueError('start and finish must be declared regions')
    flags = _ids(spec.get('flags', []), 'flags')
    initial = _ids(spec.get('initial', []), 'initial')
    if initial - flags:
        raise ValueError('Unknown initial flags')
    edges = spec.get('edges')
    if not isinstance(edges, list) or not edges:
        raise ValueError('progression needs edges')
    adjacency = defaultdict(list)
    names = set()
    for edge in edges:
        if not isinstance(edge, dict) or set(edge) - {
            'id',
            'from',
            'to',
            'needs',
            'excludes',
            'set',
            'clear',
            'both',
        }:
            raise ValueError('Edge accepts id, from, to, needs, excludes, set, clear and both')
        name, src, dst = (edge.get(k) for k in ('id', 'from', 'to'))
        if not all(isinstance(v, str) and v.strip() for v in (name, src, dst)) or name in names:
            raise ValueError('Every edge needs a unique id, from and to')
        if src not in regions or dst not in regions or type(edge.get('both', False)) is not bool:
            raise ValueError(f'{name}: invalid region or both flag')
        names.add(name)
        need, block, add, remove = (
            _ids(edge.get(k, []), k) for k in ('needs', 'excludes', 'set', 'clear')
        )
        if (need | block | add | remove) - flags or need & block or add & remove:
            raise ValueError(f'{name}: unknown or contradictory flags')
        for a, b in [(src, dst)] + ([(dst, src)] if edge.get('both') else []):
            adjacency[a].append((name, b, need, block, add, remove))

    root = (start, initial)
    parents = {root: None}
    queue = deque([root])
    reverse = defaultdict(list)
    goals = []
    used = set()
    transitions = 0
    while queue:
        node = queue.popleft()
        region, state = node
        if region in finish:
            goals.append(node)
            continue
        for name, dst, need, block, add, remove in adjacency[region]:
            if not need <= state or block & state:
                continue
            child = (dst, (state - remove) | add)
            if child not in parents:
                if len(parents) >= limit:
                    return dict(
                        status='unavailable', states=len(parents), reason='State budget exhausted'
                    )
                parents[child] = (node, name)
                queue.append(child)
            reverse[child].append(node)
            transitions += 1
            used.add(name)
    good = set(goals)
    queue.extend(goals)
    while queue:
        for parent in reverse[queue.popleft()]:
            if parent not in good:
                good.add(parent)
                queue.append(parent)

    def witness(node):
        path = []
        while parents[node]:
            node, name = parents[node]
            path.append(name)
        return path[::-1]

    traps = [n for n in parents if n not in good]
    missing = sorted(set(regions) - {r for r, _ in parents})
    return dict(
        status='failed' if traps or missing or used != names else 'passed',
        scope='Declared transitions only. Does not prove geometry, physics or respawn behavior.',
        states=len(parents),
        transitions=transitions,
        finishes=len(goals),
        shortest=witness(goals[0]) if goals else None,
        unreachable_regions=missing,
        unreachable_edges=sorted(names - used),
        trapped_states=len(traps),
        examples=[
            dict(region=r, sector=regions[r], flags=sorted(s), path=witness((r, s)))
            for r, s in traps[:5]
        ],
    )
