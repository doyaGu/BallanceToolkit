"""Compare a live control session with the Level 1/6 last-PSI reference traces."""

from __future__ import annotations

import csv
import filecmp
import hashlib
import json
import struct
from contextlib import ExitStack, closing
from pathlib import Path
from tempfile import TemporaryDirectory
from zipfile import ZipFile

from ..autoplay.sim import Probe, Sim
from ..core.nmo import Nmo

FIXTURES = Path(__file__).resolve().parents[2] / 'tests/fixtures/checkpoint'
HEADER = struct.Struct('<7I')
BODY = struct.Struct('<4I13d')
BODY_BITS = struct.Struct('<4I13Q')
INDEX = struct.Struct('<I')
BODY_FIELDS = (
    'entity',
    'present',
    'movement',
    'fixed',
    'px',
    'py',
    'pz',
    'qx',
    'qy',
    'qz',
    'qw',
    'vx',
    'vy',
    'vz',
    'wx',
    'wy',
    'wz',
)
HEADER_FIELDS = ('frame', 'keys', 'ball', 'deaths', 'checkpoints', 'finished', 'count')
DIAG_FIELDS = (
    'engine_time_bits',
    'ivp_has_env',
    'ivp_time_bits',
    'ivp_next_psi_time_bits',
    'ivp_movement_check_countdown',
    'camera_matrix_bits',
    'engine_random_state',
    'next_engine_id',
    'live_objects',
    'pending_messages',
    'pending_message_hash',
    'received_messages',
    'received_message_hash',
    'delayed_links',
    'delayed_link_hash',
    'waits',
    'wait_hash',
    'active_scripts',
    'active_behaviors',
    'joint_count',
    'ivp_joint_count',
    'liquid_count',
)
DIAG_HEX_FIELDS = frozenset(
    {
        'engine_time_bits',
        'ivp_time_bits',
        'ivp_next_psi_time_bits',
        'pending_message_hash',
        'received_message_hash',
        'delayed_link_hash',
        'wait_hash',
    }
)


def check_artifact(path: Path, digest: str) -> None:
    sha = hashlib.sha256()
    with path.open('rb') as source:
        for chunk in iter(lambda: source.read(1 << 20), b''):
            sha.update(chunk)
    measured = sha.hexdigest()
    if measured != digest:
        raise ValueError(f'{path.name}: expected SHA-256 {digest}, got {measured}')


def read_frames(source):
    """Reconstruct all bodies, including unchanged slots, in the archived sparse trace."""
    slots = []
    while raw := source.read(HEADER.size):
        if len(raw) != HEADER.size:
            raise ValueError('truncated reference frame header')
        header = HEADER.unpack(raw)
        count = header[-1]
        slots = slots[:count] + [None] * max(0, count - len(slots))
        while True:
            raw = source.read(INDEX.size)
            if len(raw) != INDEX.size:
                raise ValueError(f'frame {header[0]}: truncated slot index')
            (index,) = INDEX.unpack(raw)
            if index == 0xFFFFFFFF:
                break
            if index >= count:
                raise ValueError(f'frame {header[0]}: slot {index} outside body table')
            row = source.read(BODY.size)
            if len(row) != BODY.size:
                raise ValueError(f'frame {header[0]}: truncated body {index}')
            slots[index] = row
        if None in slots:
            raise ValueError(f'frame {header[0]}: missing body')
        rows = {INDEX.unpack_from(row)[0]: row for row in slots}
        if len(rows) != count:
            raise ValueError(f'frame {header[0]}: duplicate entity')
        yield header, rows


def observation(snapshot):
    play = snapshot['gameplay']
    if 'ivp_bits' in snapshot:
        bodies = snapshot['ivp_bits']
        packer = BODY_BITS
    else:
        bodies = snapshot['ivp']
        packer = BODY
    observed = (
        snapshot['frame'],
        snapshot['keys'],
        snapshot.get('ball', {}).get('id', 0),
        play['deaths'],
        play['checkpoints'],
        play['finished'],
        len(bodies),
    )
    actual = {row[0]: packer.pack(*row) for row in bodies}
    if len(actual) != len(bodies):
        raise ValueError(f'frame {observed[0]}: duplicate live entity')
    return observed, actual


def observation_digest(snapshot):
    header, rows = observation(snapshot)
    digest = hashlib.sha256(HEADER.pack(*header))
    for entity in sorted(rows):
        digest.update(rows[entity])
    return digest.hexdigest()


def compare(snapshot, header, expected, *, skip_keys=False):
    frame = header[0]
    observed, actual = observation(snapshot)
    # Compare physics first so a changed input reports the affected body and component.
    if expected.keys() != actual.keys():
        missing = sorted(expected.keys() - actual.keys())
        added = sorted(actual.keys() - expected.keys())
        raise ValueError(f'frame {frame}: body membership: missing={missing}, added={added}')
    if actual != expected:
        for entity in sorted(expected):
            left, right = expected[entity], actual[entity]
            if left == right:
                continue
            offset = 0
            for i, field in enumerate(BODY_FIELDS):
                size = 4 if i < 4 else 8
                a, b = left[offset : offset + size], right[offset : offset + size]
                if a != b:
                    raise ValueError(
                        f'frame {frame}, entity {entity}, {field}: '
                        f'expected 0x{a[::-1].hex()}, got 0x{b[::-1].hex()}'
                    )
                offset += size
    for field, a, b in zip(HEADER_FIELDS, header, observed):
        if skip_keys and field == 'keys':
            continue
        if a != b:
            raise ValueError(f'frame {frame}, {field}: expected {a}, got {b}')


def compare_snapshots(actual, expected, *, context='', skip_keys=False):
    """Compare two live snapshots, pinpointing the first body/field or diagnostic difference."""
    prefix = f'{context}: ' if context else ''
    exp_header, exp_rows = observation(expected)
    try:
        compare(actual, exp_header, exp_rows, skip_keys=skip_keys)
    except ValueError as error:
        raise ValueError(f'{prefix}{error}') from error
    frame = exp_header[0]
    exp_diag = expected.get('diag')
    act_diag = actual.get('diag')
    if exp_diag is not None and act_diag is not None:
        for field in DIAG_FIELDS:
            a, b = exp_diag.get(field), act_diag.get(field)
            if a == b:
                continue
            if field == 'camera_matrix_bits' and isinstance(a, list) and isinstance(b, list):
                if len(a) == len(b):
                    for idx, (va, vb) in enumerate(zip(a, b)):
                        if va != vb:
                            raise ValueError(
                                f'{prefix}frame {frame}, diag.camera_matrix_bits[{idx}]: '
                                f'expected 0x{va:08x}, got 0x{vb:08x}'
                            )
            if field in DIAG_HEX_FIELDS and isinstance(a, int) and isinstance(b, int):
                raise ValueError(
                    f'{prefix}frame {frame}, diag.{field}: expected 0x{a:016x}, got 0x{b:016x}'
                )
            raise ValueError(f'{prefix}frame {frame}, diag.{field}: expected {a!r}, got {b!r}')
        extra = sorted((exp_diag.keys() | act_diag.keys()) - set(DIAG_FIELDS))
        for field in extra:
            if exp_diag.get(field) != act_diag.get(field):
                raise ValueError(
                    f'{prefix}frame {frame}, diag.{field}: '
                    f'expected {exp_diag.get(field)!r}, got {act_diag.get(field)!r}'
                )
    ignore = {'probe_backend', 'ivp', 'ivp_bits', 'diag'}
    if skip_keys:
        ignore.add('keys')
    for field in sorted((expected.keys() | actual.keys()) - ignore):
        if expected.get(field) != actual.get(field):
            raise ValueError(
                f'{prefix}frame {frame}, {field}: '
                f'expected {expected.get(field)!r}, got {actual.get(field)!r}'
            )


def replay(
    nmo: Nmo,
    game: Path,
    work: Path,
    archive: ZipFile,
    route: str,
    split: int | None,
    perturb: int | None = None,
    *,
    region: bool = False,
) -> dict:
    tape = archive.read(f'{route}/input-keys.bin')
    if any(key > 15 for key in tape):
        raise ValueError(f'{route}: invalid arrow key mask')
    if split is not None and not 0 <= split < len(tape):
        raise ValueError('fork frame must precede the last frame')
    if perturb is not None and not 1 <= perturb <= len(tape):
        raise ValueError('changed input frame must be on the tape')
    level, _, sector = route.removeprefix('level-').partition('-s')
    ivp_cmd = 'ivp-state 2' if split is not None else 'ivp-state 1'
    with ExitStack() as stack:
        sim = stack.enter_context(
            closing(Sim.open(nmo, game, int(level), work, int(sector or 1), region=region))
        )
        ref = stack.enter_context(archive.open(f'{route}/A/frames.bin'))
        copy = None
        count = 0
        for frame, (header, rows) in enumerate(read_frames(ref)):
            if frame > len(tape) or header[0] != frame:
                raise ValueError(f'{route}: unexpected reference frame {header[0]} at {frame}')
            keys = tape[frame - 1] if frame else 0
            if header[1] != keys:
                raise ValueError(f'{route}: tape disagrees with reference at frame {frame}')
            perturbed = frame == perturb
            if perturbed:
                keys ^= 8
            command = f'step 1 {keys}' if frame else ivp_cmd
            sim.send(command)
            if copy:
                copy.send(command)
            sim_snap = sim.receive_snapshot()
            compare(sim_snap, header, rows, skip_keys=perturbed)
            if copy:
                copy_snap = copy.receive_snapshot()
                compare(copy_snap, header, rows, skip_keys=perturbed)
                compare_snapshots(copy_snap, sim_snap, context=f'{route} fork')
            if frame == split:
                copy = stack.enter_context(closing(sim.fork()))
                copy.send(ivp_cmd)
                copy_snap = copy.receive_snapshot()
                compare(copy_snap, header, rows, skip_keys=perturbed)
                compare_snapshots(copy_snap, sim_snap, context=f'{route} fork')
            count += 1
        if count != len(tape) + 1:
            raise ValueError(f'{route}: expected {len(tape) + 1} snapshots, read {count}')
    return {'route': route, 'frames': count - 1, 'fork_at': split, 'first_difference': None}


def check_node(sim, node, commands, *, ivp_mode=1):
    for command in commands:
        sim.run(command)
    sim.send(f'ivp-state {ivp_mode}')
    doc = sim.receive_snapshot()
    actual = doc['frame'], len(doc.get('ivp_bits', doc.get('ivp', ()))), observation_digest(doc)
    expected = int(node['frame']), int(node['bodies']), node['state_sha256']
    if actual != expected:
        raise ValueError(
            f'level {node["level"]}, sector {node["sector"]}, node {node["serial"]}: '
            f'expected (frame, bodies, state digest) {expected}, got {actual}'
        )
    return doc


def check_forks(sim, edges, node):
    check_node(sim, node, json.loads(node['commands']))
    count = 1
    for child in edges.get(node['serial'], []):
        with closing(sim.fork()) as branch:
            count += check_forks(branch, edges, child)
    return count


def check_node_probes(sim, reference, edges, node, points):
    """Compare candidates on the same parent and verify both restored and untouched roots."""
    commands = json.loads(node['commands'])
    for command in commands:
        if command.startswith('steer '):
            points = command.split(' ', 3)[3]
    serial = int(node['serial'])
    name = f'Level {node["level"]}, sector {node["sector"]}, node {serial}'
    for command in commands:
        sim.run(command)
        reference.run(command)
    sim.send('ivp-state 2')
    parent = sim.receive_snapshot()
    reference.send('ivp-state 1')
    ref_doc = reference.receive_snapshot()
    expected_meta = int(node['frame']), int(node['bodies']), node['state_sha256']
    ref_meta = ref_doc['frame'], len(ref_doc['ivp']), observation_digest(ref_doc)
    if ref_meta != expected_meta:
        raise ValueError(f'reference: {name}: expected {expected_meta}, got {ref_meta}')
    sim_meta = parent['frame'], len(parent['ivp_bits']), observation_digest(parent)
    if sim_meta != expected_meta:
        # Fall back to field-level compare() against the live reference snapshot.
        compare_snapshots(parent, ref_doc, context=f'checkpoint: {name}')
        raise ValueError(f'checkpoint: {name}: expected {expected_meta}, got {sim_meta}')
    if parent.pop('probe_backend', None) != 'checkpoint':
        raise ValueError(
            'probe verification needs a CLI built with NMO_ENABLE_CHECKPOINTS=ON and native IVP'
        )
    mask = 3 * (1 + serial % 3)
    keys = (mask, mask ^ 15, mask)
    # Exercise the steering phase on alternate nodes. Repeat the original
    # candidate after a different sibling to expose leaked per-branch state.
    after = 40 if serial % 2 else 0
    batch = sim.probe(40, after, keys, points)
    expected = reference.probe(40, after, keys, points)
    for slot, (actual, wanted) in enumerate(zip(batch, expected, strict=True)):
        if actual != wanted:
            raise ValueError(f'{name}, candidate {slot}: expected {wanted}, got {actual}')
    if batch[0] != batch[2]:
        raise ValueError(f'{name}: repeating a candidate returned a different result')
    sim.send('ivp-state 2')
    restored = sim.receive_snapshot()
    restored.pop('probe_backend', None)
    if restored != parent:
        compare_snapshots(restored, parent, context=f'{name} after probe')
        fields = sorted(
            key for key in parent.keys() | restored.keys() if parent.get(key) != restored.get(key)
        )
        raise ValueError(f'{name}: probe changed parent fields {fields}')
    count = 1
    for child in edges.get(node['serial'], []):
        with closing(sim.fork()) as branch, closing(reference.fork()) as oracle:
            count += check_node_probes(branch, oracle, edges, child, points)
    return count


def read_node_inventory():
    inventory = FIXTURES / 'nodes.csv'
    manifest = json.loads((FIXTURES / 'manifest.json').read_text())
    check_artifact(inventory, manifest['sha256'][inventory.name])
    groups = {}
    with inventory.open(encoding='utf-8', newline='') as source:
        for node in csv.DictReader(source):
            key = int(node['level']), int(node['sector'])
            groups.setdefault(key, []).append(node)
    return groups, manifest['capture']['levels']


def record_node_inputs(nmo, game, work, level, sector, commands, region):
    """Record applied masks, including early exits from a steer or step."""
    log = work / 'steer.csv'
    with closing(Sim.start(nmo, game, level, work, sector, steer_log=log, region=region)) as sim:
        tape = bytearray(sim.state.frame)  # harness opening steps hold no arrows
        for command in commands:
            kind, _, rest = command.partition(' ')
            if kind not in ('step', 'steer'):
                raise ValueError(f'unsupported node command {kind!r}')
            mask = int(rest.split()[1]) if kind == 'step' else 0
            end = sim.run(command).frame
            tape.extend(bytes([mask]) * (end - len(tape)))
        sim.send('ivp-state 1')
        digest = observation_digest(sim.receive_snapshot())
    with log.open(encoding='utf-8', newline='') as source:
        for row in csv.DictReader(source):
            tape[int(row['frame'])] = sum(
                int(row[key]) << i for i, key in enumerate(('up', 'down', 'left', 'right'))
            )
    return bytes(tape), digest


def repeat_node(nmo, game, work, level, sector, serial, runs, *, region=False):
    """Separate divergent steering decisions from physics under a frozen input tape."""
    groups, _ = read_node_inventory()
    nodes = {int(n['serial']): n for n in groups.get((level, sector), ())}
    if serial not in nodes:
        raise ValueError(f'unknown node {level}/{sector}/{serial}')
    history = []
    node = nodes[serial]
    while True:
        history.append(json.loads(node['commands']))
        if not node['parent']:
            break
        node = nodes[int(node['parent'])]
    commands = [cmd for edge in reversed(history) for cmd in edge]
    expected = nodes[serial]['state_sha256']
    counts, tapes = {}, {}
    for _ in range(runs):
        with TemporaryDirectory(dir=work) as folder:
            tape, digest = record_node_inputs(
                nmo, game, Path(folder), level, sector, commands, region
            )
        counts[digest] = counts.get(digest, 0) + 1
        tapes.setdefault((digest, hashlib.sha256(tape).hexdigest()), tape)
    result = dict(
        level=level,
        sector=sector,
        node=serial,
        runs=runs,
        expected=expected,
        command_results=counts,
        input_tapes=[],
        fixed_input=None,
    )
    golden = next((t for (digest, _), t in tapes.items() if digest == expected), None)
    for (digest, sha), tape in tapes.items():
        first = None
        if golden is not None and golden != tape:
            frame = next(
                (f for f, (a, b) in enumerate(zip(golden, tape)) if a != b),
                min(len(golden), len(tape)),
            )
            first = dict(
                frame_before_step=frame,
                baseline_mask=golden[frame] if frame < len(golden) else None,
                actual_mask=tape[frame] if frame < len(tape) else None,
            )
        result['input_tapes'].append(
            dict(result=digest, sha256=sha, frames=len(tape), first_different_input=first)
        )
    if golden is None:
        return result

    # Keep only the reference frame digests. Every trial opens a new world
    # and write directory, including the reference trial itself.
    reference = []
    first_difference = None
    matching_nodes = matching_traces = 0
    for trial in range(runs):
        same = True
        with (
            TemporaryDirectory(dir=work) as folder,
            closing(Sim.open(nmo, game, level, Path(folder), sector, region=region)) as sim,
        ):
            sim.send('ivp-state 1')
            for frame in range(len(golden) + 1):
                if frame:
                    sim.send(f'step 1 {golden[frame - 1]}')
                digest = observation_digest(sim.receive_snapshot())
                if trial == 0:
                    reference.append(digest)
                elif digest != reference[frame]:
                    same = False
                    first_difference = (
                        frame if first_difference is None else min(first_difference, frame)
                    )
        matching_nodes += digest == expected
        matching_traces += same
    result['fixed_input'] = dict(
        sha256=hashlib.sha256(golden).hexdigest(),
        matching_nodes=matching_nodes,
        matching_traces=matching_traces,
        reference_result=reference[-1],
        first_different_frame=first_difference,
    )
    return result


def replay_nodes(
    nmo: Nmo,
    game: Path,
    work: Path,
    mode: str,
    *,
    region: bool = False,
    reference: Nmo | None = None,
) -> dict:
    """Compare node observations from a parent fork or a fresh world's command history."""
    groups, levels = read_node_inventory()
    work.mkdir(parents=True, exist_ok=True)
    children = 0
    for (level, sector), nodes in groups.items():
        if mode in ('fork', 'probe'):
            edges = {}
            for node in nodes:
                edges.setdefault(node['parent'], []).append(node)
            (root,) = edges['']
            with closing(
                Sim.start(nmo, game, level, work / f'L{level}-S{sector}', sector, region=region)
            ) as sim:
                if mode == 'fork':
                    children += check_forks(sim, edges, root) - 1
                else:
                    points = next(
                        cmd.split(' ', 3)[3]
                        for row in nodes
                        for cmd in json.loads(row['commands'])
                        if cmd.startswith('steer ')
                    )
                    with closing(
                        Sim.start(
                            reference or nmo, game, level, work / f'fork-L{level}-S{sector}', sector
                        )
                    ) as oracle:
                        children += check_node_probes(sim, oracle, edges, root, points) - 1
        elif mode == 'replay':
            histories = {'': []}
            for node in nodes:
                history = histories[node['parent']] + json.loads(node['commands'])
                histories[node['serial']] = history
                with TemporaryDirectory(dir=work) as folder:
                    with closing(
                        Sim.start(nmo, game, level, Path(folder), sector, region=region)
                    ) as sim:
                        check_node(sim, node, history)
                children += bool(node['parent'])
        else:
            raise ValueError(f'unknown node replay mode {mode}')
    for field, actual in [('roots', len(groups)), ('children', children)]:
        expected = sum(level[field] for level in levels.values())
        if actual != expected:
            raise ValueError(f'node inventory: expected {expected} {field}, got {actual}')
    result = {'mode': mode, 'roots': len(groups), 'children': children}
    if mode == 'probe':
        result['probe_results'] = (len(groups) + children) * 3
    return result


def probe_steering_points():
    groups, _ = read_node_inventory()
    for level in (1, 6):
        points = next(
            command.split(' ', 3)[3]
            for row in groups[level, 1]
            if row['parent'] == '0'
            for command in json.loads(row['commands'])
            if command.startswith('steer ')
        )
        yield level, points


def replay_probes(nmo: Nmo, game: Path, work: Path) -> dict:
    """Cross-platform oracle: each candidate also runs as ordinary commands in a fresh process."""
    checked = 0
    for level, points in probe_steering_points():
        folder = work / f'L{level}'
        keys = (0, 4, 9)
        with closing(Sim.start(nmo, game, level, folder / 'probe', region=True)) as sim:
            sim.run(f'steer 10 0 {points}')
            sim.send('ivp-state 2')
            parent = sim.receive_snapshot()
            if parent.get('probe_backend') != 'checkpoint':
                raise ValueError(
                    'probe replay needs a CLI built with NMO_ENABLE_CHECKPOINTS=ON and native IVP'
                )
            for after in (0, 80):
                actual = sim.probe(19, after, keys, points)
                for mask, candidate in zip(keys, actual, strict=True):
                    with closing(
                        Sim.start(nmo, game, level, folder / f'replay-{after}-{mask}')
                    ) as replay:
                        root = replay.run(f'steer 10 0 {points}')
                        end = replay.run(f'step 19 {mask}')
                        if after and end.deaths == root.deaths and not end.finished:
                            end = replay.run(f'steer {after} 0 {points}')
                        # The probe wire format prints position to four places and velocity to five.
                        speed = struct.unpack('f', struct.pack('f', end.speed))[0]
                        expected = Probe(
                            mask,
                            end.frame,
                            end.deaths,
                            end.checkpoints,
                            end.finished,
                            tuple(round(x, 4) for x in end.at),
                            round(speed, 5),
                            tuple(round(x, 5) for x in end.velocity),
                        )
                        if candidate != expected:
                            raise ValueError(
                                f'Level {level}, after {after}, mask {mask}: '
                                f'expected {expected}, got {candidate}'
                            )
                sim.send('ivp-state 2')
                restored = sim.receive_snapshot()
                if restored != parent:
                    compare_snapshots(
                        restored, parent, context=f'Level {level}, after {after} probe restore'
                    )
                    raise ValueError(
                        f'Level {level}, after {after}: checkpoint probe changed parent'
                    )
                checked += len(keys)
            sim.send(f'steer 40 0 {points}')
            continuation = sim.receive_snapshot()
        with closing(Sim.start(nmo, game, level, folder / 'continuous', region=True)) as control:
            control.run(f'steer 10 0 {points}')
            control.run('ivp-state 2')
            control.send(f'steer 40 0 {points}')
            control_snap = control.receive_snapshot()
            if control_snap != continuation:
                compare_snapshots(
                    continuation, control_snap, context=f'Level {level} parent continuation'
                )
                raise ValueError(
                    f'Level {level}: parent continuation differs from uninterrupted run'
                )
    return {'levels': [1, 6], 'replayed_probe_results': checked, 'parent_continuations_match': True}


def compare_probes(nmo: Nmo, reference: Nmo, game: Path, work: Path, *, region: bool) -> dict:
    """Compare both phases of the actual probe command and the parent's continuation."""
    checked = 0
    for level, points in probe_steering_points():
        home = work / f'L{level}'
        results = {}
        for mode, executable in [('reference', reference), ('probe', nmo), ('continuous', nmo)]:
            folder = home / mode
            with closing(
                Sim.start(
                    executable,
                    game,
                    level,
                    folder,
                    trace=folder / 'physics.csv',
                    steer_log=folder / 'steer.csv',
                    region=region and mode != 'reference',
                )
            ) as sim:
                sim.send(f'steer 10 0 {points}')
                parent_snapshot = sim.receive_snapshot()
                if mode == 'probe' and parent_snapshot.get('probe_backend') != 'checkpoint':
                    raise ValueError('probe comparison requires the native checkpoint backend')
                parent = sim.state
                batches = []
                if mode != 'continuous':
                    for after in (0, 80, 80):
                        batch = sim.probe(19, after, (0, 4, 9), points)
                        if len(batch) != 3:
                            raise ValueError(f'Level {level}, {mode}: incomplete probe batch')
                        if mode == 'probe' and sim.state != parent:
                            raise ValueError(
                                f'Level {level}: probe changed parent frame {parent.frame}'
                            )
                        batches.append(batch)
                results[mode] = batches, sim.run(f'steer 40 0 {points}')
        batches, end = results['probe']
        if batches[1] != batches[2] or results['probe'] != results['reference']:
            raise ValueError(
                f'Level {level}: probe result or continuation differs from the reference'
            )
        if end != results['continuous'][1]:
            raise ValueError(f'Level {level}: probing changed the subsequent steer command')
        for name in ('physics.csv', 'steer.csv'):
            if not filecmp.cmp(home / 'probe' / name, home / 'continuous' / name, shallow=False):
                raise ValueError(f'Level {level}: probing changed parent log {name}')
        checked += sum(map(len, batches))
    return {'levels': [1, 6], 'probe_results': checked, 'parent_logs_match': True}
