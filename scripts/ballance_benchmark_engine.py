#!/usr/bin/env python3
"""Time level loads and frames through the control protocol, optionally against a baseline CLI.

Each sample is a fresh process. `open` runs from launch to the first snapshot
(base composition loaded), `opening` covers the harness frames that load the
level and start its sector, `idle` steps the started sector without input, and
`active` then plays a fixed arrow-key pattern (the ball rolls, falls and
respawns the same way every time). Frame costs are wall-clock nanoseconds per
frame on the caller's side; `cpu_ms` is the child's whole user and system time.
On macOS each segment also records the child's own CPU time, cycles and
retired instructions (`proc_pid_rusage`), which time spent waiting for a core
does not inflate.

With `--against`, every sample of the baseline CLI is paired with one of the
CLI under test, run back to back (alternating which goes first), and the gate
takes the median of the per-pair ratios, so machine load drift cancels out.
Where the counters exist the gate compares retired instructions, and CPU time
and cycles are reported beside them; elsewhere it compares wall time.
"""

import argparse
from contextlib import closing
import ctypes
import json
from pathlib import Path
import platform
import resource
import statistics
import sys
from tempfile import TemporaryDirectory
from time import perf_counter_ns

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ballance.autoplay.sim import Sim
from ballance.core.nmo import Nmo, add_nmo_argument
from ballance.verify.checkpoint_benchmark import distribution
from ballance.verify.play import steer_from

MODES = {'ivp': False, 'ivp-region': True}
FRAME_METRICS = ('idle_ns_per_frame', 'active_ns_per_frame')
LOAD_METRICS = ('load_ms',)
# With process counters, the gate uses retired instructions: an A/A run on a loaded machine
# stays within 0.3%, where wall time, CPU time and cycles move 3-11%. Those are reported too.
COUNTER_METRICS = {
    'idle_ns_per_frame': 'idle_instructions_per_frame',
    'active_ns_per_frame': 'active_instructions_per_frame',
    'load_ms': 'load_instructions',
}
REPORTED_METRICS = (
    'idle_cpu_ns_per_frame', 'idle_cycles_per_frame',
    'active_cpu_ns_per_frame', 'active_cycles_per_frame', 'load_cpu_ms',
)
PATTERN = ((1, 120), (4, 60), (1, 120), (8, 60), (2, 60))  # Up, Left, Up, Right, Down


class _RusageInfoV4(ctypes.Structure):
    _fields_ = [('uuid', ctypes.c_uint8 * 16)] + [
        (name, ctypes.c_uint64)
        for name in (
            'user_time', 'system_time', 'pkg_idle_wkups', 'interrupt_wkups', 'pageins',
            'wired_size', 'resident_size', 'phys_footprint', 'proc_start_abstime',
            'proc_exit_abstime', 'child_user_time', 'child_system_time',
            'child_pkg_idle_wkups', 'child_interrupt_wkups', 'child_pageins',
            'child_elapsed_abstime', 'diskio_bytesread', 'diskio_byteswritten',
            'cpu_time_qos_default', 'cpu_time_qos_maintenance', 'cpu_time_qos_background',
            'cpu_time_qos_utility', 'cpu_time_qos_legacy', 'cpu_time_qos_user_initiated',
            'cpu_time_qos_user_interactive', 'billed_system_time', 'serviced_system_time',
            'logical_writes', 'lifetime_max_phys_footprint', 'instructions', 'cycles',
            'billed_energy', 'serviced_energy', 'interval_max_phys_footprint', 'runnable_time',
        )
    ]


class ProcessCounters:
    """CPU time (ns), cycles and instructions of a live child, or nothing off macOS."""

    def __init__(self):
        self.lib = None
        if sys.platform == 'darwin':
            # libSystem exports proc_pid_rusage; the library lives in the dyld cache, not on disk.
            self.lib = ctypes.CDLL('/usr/lib/libSystem.B.dylib')
            base = (ctypes.c_uint32 * 2)()
            ctypes.CDLL(None).mach_timebase_info(ctypes.byref(base))
            self.tick_ns = base[0] / base[1]

    def read(self, pid):
        if self.lib is None:
            return None
        info = _RusageInfoV4()
        if self.lib.proc_pid_rusage(pid, 4, ctypes.byref(info)) != 0:
            return None
        return dict(
            cpu_ns=(info.user_time + info.system_time) * self.tick_ns,
            cycles=info.cycles,
            instructions=info.instructions,
        )


COUNTERS = ProcessCounters()


def counter_delta(before, after, frames, prefix):
    if before is None or after is None:
        return {}
    return {f'{prefix}_{key}_per_frame': (after[key] - before[key]) / frames for key in before}


def child_cpu_ms():
    usage = resource.getrusage(resource.RUSAGE_CHILDREN)
    return (usage.ru_utime + usage.ru_stime) * 1e3


def advance(sim, frames, keys):
    """Step `frames` frames with `keys` held; native events may end a batch early."""
    target = sim.state.frame + frames
    while sim.state.frame < target:
        before = sim.state.frame
        sim.step(target - before, keys)
        if sim.state.frame <= before:
            raise ValueError(f'no progress at frame {before}')


def sample(nmo, game, work, level, region, idle_frames, active_frames, chunk):
    cpu = child_cpu_ms()
    start = perf_counter_ns()
    with closing(Sim.open(nmo, game, level, work, region=region)) as sim:
        pid = sim.process.pid
        opened = perf_counter_ns()
        target = steer_from(1)
        frame0 = sim.state.frame
        advance(sim, target - frame0, 0)
        started = perf_counter_ns()
        idle0 = COUNTERS.read(pid)
        chunks = []
        done = 0
        while done < idle_frames:
            frames = min(chunk, idle_frames - done)
            t = perf_counter_ns()
            advance(sim, frames, 0)
            chunks.append((perf_counter_ns() - t) / frames)
            done += frames
        idle1 = COUNTERS.read(pid)
        played = 0
        t = perf_counter_ns()
        while played < active_frames:
            for keys, frames in PATTERN:
                frames = min(frames, active_frames - played)
                if frames <= 0:
                    break
                advance(sim, frames, keys)
                played += frames
        active_ns = perf_counter_ns() - t
        active1 = COUNTERS.read(pid)
    result = dict(
        open_ms=(opened - start) / 1e6,
        opening_ms=(started - opened) / 1e6,
        opening_frames=target - frame0,
        load_ms=(started - start) / 1e6,
        idle_ns_per_frame=sum(chunks) / len(chunks),
        idle_chunk_ns=chunks,
        active_ns_per_frame=active_ns / active_frames,
        cpu_ms=child_cpu_ms() - cpu,
    )
    if idle0 is not None:
        result['load_cpu_ms'] = idle0['cpu_ns'] / 1e6
        result['load_instructions'] = idle0['instructions']
    result.update(counter_delta(idle0, idle1, idle_frames, 'idle'))
    result.update(counter_delta(idle1, active1, active_frames, 'active'))
    return result


def summarize(samples):
    keys = [k for k, v in samples[0].items() if isinstance(v, (int, float))]
    out = {}
    for key in keys:
        values = [s[key] for s in samples]
        out[key] = distribution(values)
        out[key]['min'] = min(values)
        out[key]['mean'] = statistics.fmean(values)
    return out


def gate(cases, frame_limit, load_limit):
    """Median of per-pair ratios (current / baseline) for each gated metric."""
    rows = []
    for name, case in cases.items():
        current, base = case['samples'], case['baseline']['samples']
        for wall in FRAME_METRICS + LOAD_METRICS:
            limit = frame_limit if wall in FRAME_METRICS else load_limit
            counted = COUNTER_METRICS[wall]
            metric = counted if all(counted in s for s in current + base) else wall
            ratios = [c[metric] / b[metric] for c, b in zip(current, base)]
            change = statistics.median(ratios) - 1
            rows.append(
                dict(case=name, metric=metric, change=change, limit=limit, ok=change <= limit,
                     pairs=[r - 1 for r in ratios])
            )
        for metric in REPORTED_METRICS:
            if all(metric in s for s in current + base):
                ratios = [c[metric] / b[metric] for c, b in zip(current, base)]
                rows.append(
                    dict(case=name, metric=metric, change=statistics.median(ratios) - 1,
                         limit=None, ok=True, pairs=[r - 1 for r in ratios])
                )
    return rows


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    add_nmo_argument(parser)
    parser.add_argument('--against', help='baseline nmo CLI, sampled in pairs with --nmo')
    parser.add_argument('--game', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--levels', default='1,6,12')
    parser.add_argument('--modes', default='ivp,ivp-region')
    parser.add_argument('--repeats', type=int, default=7)
    parser.add_argument('--warmup', type=int, default=1, help='discarded samples per case and CLI')
    parser.add_argument('--idle-frames', type=int, default=30000)
    parser.add_argument('--active-frames', type=int, default=6000)
    parser.add_argument('--chunk', type=int, default=3000)
    parser.add_argument('--label', default='', help='free text stored with the report')
    parser.add_argument('--max-frame-regression', type=float, default=0.02)
    parser.add_argument('--max-load-regression', type=float, default=0.10)
    args = parser.parse_args()
    levels = [int(level) for level in args.levels.split(',')]
    modes = args.modes.split(',')
    if any(mode not in MODES for mode in modes):
        parser.error(f'modes: {", ".join(MODES)}')
    if min(args.repeats, args.idle_frames, args.active_frames, args.chunk) < 1 or args.warmup < 0:
        parser.error('counts must be positive, --warmup not negative')
    game = args.game.resolve()
    clis = {'current': Nmo(args.nmo)}
    if args.against:
        clis['baseline'] = Nmo(args.against)
    cases = {}
    with TemporaryDirectory() as temp:
        for mode in modes:
            for level in levels:
                samples = {name: [] for name in clis}
                for repeat in range(-args.warmup, args.repeats):
                    order = list(clis) if repeat % 2 == 0 else list(reversed(clis))
                    for name in order:
                        work = Path(temp) / f'{name}-{mode}-L{level}-{repeat + args.warmup}'
                        result = sample(
                            clis[name], game, work, level, MODES[mode],
                            args.idle_frames, args.active_frames, args.chunk,
                        )
                        if repeat < 0:
                            continue
                        samples[name].append(result)
                        print(
                            f'{name} {mode} L{level} #{repeat}: load {result["load_ms"]:.0f} ms, '
                            f'idle {result["idle_ns_per_frame"] / 1e3:.1f} us/frame, '
                            f'active {result["active_ns_per_frame"] / 1e3:.1f} us/frame',
                            file=sys.stderr,
                            flush=True,
                        )
                case = dict(
                    mode=mode,
                    level=level,
                    summary=summarize(samples['current']),
                    samples=samples['current'],
                )
                if 'baseline' in samples:
                    case['baseline'] = dict(
                        summary=summarize(samples['baseline']), samples=samples['baseline']
                    )
                cases[f'{mode}/L{level}'] = case
    report = dict(
        label=args.label,
        nmo=str(Path(clis['current'].executable).resolve()),
        against=str(Path(clis['baseline'].executable).resolve()) if args.against else None,
        platform=platform.platform(),
        machine=platform.machine(),
        repeats=args.repeats,
        warmup=args.warmup,
        idle_frames=args.idle_frames,
        active_frames=args.active_frames,
        pattern=PATTERN,
        chunk=args.chunk,
        cases=cases,
    )
    ok = True
    if args.against:
        report['gate'] = gate(cases, args.max_frame_regression, args.max_load_regression)
        ok = all(row['ok'] for row in report['gate'])
        for row in report['gate']:
            mark = 'info' if row['limit'] is None else 'ok  ' if row['ok'] else 'MISS'
            limit = 'reported' if row['limit'] is None else f'limit {row["limit"]:+.0%}'
            print(
                f'{mark} {row["case"]} {row["metric"]}: '
                f'{row["change"]:+.1%} ({limit}; pairs '
                + ' '.join(f'{p:+.1%}' for p in row['pairs']) + ')',
                file=sys.stderr,
            )
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, indent=1) + '\n')
    print(
        json.dumps(
            {
                name: {k: round(v['median'], 1) for k, v in case['summary'].items()}
                for name, case in cases.items()
            }
        ),
        flush=True,
    )
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
