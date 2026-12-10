#!/usr/bin/env python3
"""Learn to play a level along the road of a route already found (PPO).

    ballance_learn_level.py 1 --game ~/Ballance --route WORK/route.ctl --work DIR \\
        --nmo build/cli/nmo [--minutes 60] [--games 32]

Needs PyTorch (the app itself does not).  The route is one
ballance_seek_level.py wrote.  Episodes start all along it, and the guide to
each sector's goal says what getting on is (autoplay.learn).  Every so often
the player plays the whole level from its start, going back a little and
trying again where it loses the ball, and the quickest play that arrives is
written to DIR/learnt.ctl.
"""

from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import torch
from torch import nn

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from ballance.autoplay.learn import (  # noqa: E402
    HOLD, KEYS, LONGEST, SIZE, STUCK, Course, Farm, bodies_met,
    collect_demonstrations, evaluate_policy,
)
from ballance.autoplay.guide import Guide  # noqa: E402
from ballance.autoplay.sim import Sim  # noqa: E402
from ballance.autoplay.solve import Solver  # noqa: E402
from ballance.core.nmo import Nmo, add_nmo_argument  # noqa: E402
from ballance.runtime.run_input import level_source, resolve_run_input  # noqa: E402
from ballance.core.config import add_game_argument  # noqa: E402

GAMMA, LAMBDA, CLIP, EPOCHS, BATCH, RATE, ENTROPY = 0.995, 0.95, 0.2, 4, 2048, 3e-4, 0.01
STEPS = 128  # choices of each game between two lessons
KEEP = 40  # choices between the copies a play may go back to
KEPT = 8  # of them
AT_EACH = 10  # times it fails from one before going further back
RETRIES = 600  # times a play may go back in all
PACE = 8.0  # of the guide's cost a play must make in STUCK choices, not to be stuck


class Player(nn.Module):
    def __init__(self) -> None:
        super().__init__()
        self.acts = nn.Sequential(
            nn.Linear(SIZE, 256), nn.Tanh(), nn.Linear(256, 256), nn.Tanh(),
            nn.Linear(256, len(KEYS)),
        )
        self.worth = nn.Sequential(
            nn.Linear(SIZE, 256), nn.Tanh(), nn.Linear(256, 256), nn.Tanh(), nn.Linear(256, 1),
        )

    def forward(self, seen: torch.Tensor):
        return torch.distributions.Categorical(logits=self.acts(seen)), self.worth(seen)[:, 0]


def play(course: Course, player: Player, limit: int):
    """The level from its start, as the player thinks best; where the ball
    is lost or gets no further, the game goes back to a copy kept a little
    before and the player plays on by chance for a while, and further back
    if that keeps failing.  So a player that is quick but not sure still
    plays the level through.  Returns whether it arrived, the frame, the
    checkpoints it passed, the commands given, and the times it went back."""
    sim = course.starts[0].fork()
    since, deaths, given, back, failed, chance = 0, sim.state.deaths, [], 0, 0, 0
    marks, least, passed = sim.state.checkpoints, None, 0
    paced = (0, course.left(sim.state))
    kept: list[tuple] = []  # copies to go back to: game, the count so far, commands so far
    state = sim.state
    while not state.finished and state.frame < limit and back < RETRIES:
        if len(given) % KEEP == 0 and (not kept or kept[-1][2] != len(given)):
            kept.append((sim.fork(), (marks, least, passed), len(given)))
            for old in kept[:-KEPT]:
                old[0].close()
            kept = kept[-KEPT:]
        seen = torch.from_numpy(course.sees(state))[None]
        with torch.no_grad():
            choice, _ = player(seen)
        key = KEYS[int(choice.sample() if chance > 0 else choice.probs.argmax())]
        chance = max(0, chance - 1)
        given.append(f'step {HOLD} {key}')
        state = sim.step(HOLD, key)
        left = course.left(state) if state.deaths == deaths else None
        if state.checkpoints != marks:
            marks, least, passed, since = state.checkpoints, left, passed + 1, 0
            paced = (len(given), left)
        elif left is not None and (least is None or left < least - 0.5):
            least, since = left, 0
        else:
            since += 1
        slow = False
        if len(given) - paced[0] >= STUCK:
            # too little made of the last STUCK choices is being stuck as well
            slow = paced[1] is not None and least is not None and paced[1] - least < PACE
            paced = (len(given), least)
        if state.deaths != deaths or since >= STUCK or slow:
            back, failed = back + 1, failed + 1
            if failed > AT_EACH and len(kept) > 1:
                kept.pop()[0].close()
                failed = 0
            sim.close()
            sim = kept[-1][0].fork()
            state, since, chance = sim.state, 0, KEEP * 2
            marks, least, passed = kept[-1][1]
            del given[kept[-1][2]:]
            paced = (len(given), least)
    result = (
        state.finished and state.deaths == deaths, state.frame, passed, given, back,
        (state.at, least),
    )
    sim.close()
    for old in kept:
        old[0].close()
    return result


def main() -> int:
    parser = argparse.ArgumentParser(description='Learn to play a level along a route.')
    parser.add_argument(
        'level', type=level_source,
        help='An original level number (1..13), a .nmo file or a level project folder',
    )
    add_game_argument(parser)
    parser.add_argument('--route', type=Path, required=True, help='route.ctl of the level')
    parser.add_argument('--work', type=Path, required=True)
    parser.add_argument('--minutes', type=float, default=60.0)
    parser.add_argument('--processes', type=int, default=10, help='Processes playing games')
    parser.add_argument('--games', type=int, default=6, help='Games in each of them')
    parser.add_argument('--model', type=Path, help='A player saved before, to go on from')
    parser.add_argument(
        '--bc-epochs', type=int, default=5,
        help='Behavior-cloning warm-start epochs from --route before PPO (0 to disable)',
    )
    parser.add_argument(
        '--eval-episodes', type=int, default=3,
        help='Zero-rollback autonomous evaluation episodes run each checkpoint',
    )
    add_nmo_argument(parser)
    args = parser.parse_args()
    nmo = Nmo(args.nmo)
    args.work.mkdir(parents=True, exist_ok=True)
    run_input = resolve_run_input(args.level, nmo, args.game)
    ball = run_input.ball

    def start(trace=None, steer_log=None):
        return Sim.start(
            nmo, args.game, run_input.level_nmo, args.work / 'game', 1, ball,
            trace=trace, steer_log=steer_log, run_input=run_input,
        )

    first = start()
    opening = list(first.opening)
    first.close()
    commands = [c for c in args.route.read_text(encoding='utf-8').split('\n') if c]
    commands = commands[len(opening):-1]
    solver = Solver(
        nmo, args.game, args.level, args.work / 'ground', log=lambda *_: None,
        run_input=run_input,
    )
    # the ways of the level with every part that moves taken as such (not as ground), and a
    # guide to each sector's goal, joined to the sector's start where no way is known
    ways = solver.ways(SimpleNamespace(bodies=bodies_met(start, commands)))
    ground, marks = ways.ground, solver.ground.marks
    resets = sorted(name for name in marks if name.startswith('PR_Resetpoint_'))
    guides = []
    for goal, reset in zip(solver.goals, resets):
        guide = Guide(ways, marks[goal])
        begin_at = marks[reset]
        guide.start_from((begin_at[0], begin_at[1] - 1.6, begin_at[2]), ball)
        guide.origin = None  # worked out for the whole level from here on, not only near
        guide.stale = True
        guide.remaining(begin_at, ball)
        guides.append(guide)
    def make(number: int) -> Course:
        def begin(trace=None):
            return Sim.start(
                nmo, args.game, run_input.level_nmo, args.work / f'game{number}', 1, ball,
                trace=trace, run_input=run_input,
            )

        return Course(begin, commands, ground, guides)

    games = Farm(make, args.processes, args.games)  # before torch starts its threads
    course = Course(start, commands, ground, guides)
    base = course.first
    print(f'{len(guides)} sectors, {len(course.starts)} starts; '
          f'the route arrives at frame {base + course.frames}', flush=True)
    torch.manual_seed(1)
    torch.set_num_threads(4)
    player = Player()
    if args.model and args.model.is_file():
        player.load_state_dict(torch.load(args.model))
    elif args.bc_epochs > 0:
        demo_obs, demo_act = collect_demonstrations(course, start, commands, args.work)
        if len(demo_act) > 0:
            bc_opt = torch.optim.Adam(player.acts.parameters(), lr=1e-3)
            bc_loss_fn = nn.CrossEntropyLoss()
            obs_t = torch.from_numpy(demo_obs)
            act_t = torch.from_numpy(demo_act)
            bc_batch = min(256, len(demo_act))
            for _ in range(args.bc_epochs):
                for pick in torch.randperm(len(demo_act)).split(bc_batch):
                    logits = player.acts(obs_t[pick])
                    loss = bc_loss_fn(logits, act_t[pick])
                    bc_opt.zero_grad()
                    loss.backward()
                    bc_opt.step()
            with torch.no_grad():
                acc = (player.acts(obs_t).argmax(dim=1) == act_t).float().mean().item()
            print(f'bc warm-start: {len(demo_act)} samples, {args.bc_epochs} epochs, acc {acc:.1%}',
                  flush=True)
    tuner = torch.optim.Adam(player.parameters(), lr=RATE, eps=1e-5)
    seen = torch.from_numpy(games.seen.copy())
    began, lesson, best, best_auto = time.time(), 0, None, None
    count = games.count
    while time.time() - began < args.minutes * 60:
        lesson += 1
        saw = torch.zeros(STEPS, count, SIZE)
        did = torch.zeros(STEPS, count, dtype=torch.long)
        odds = torch.zeros(STEPS, count)
        worth = torch.zeros(STEPS, count)
        pay = torch.zeros(STEPS, count)
        over = torch.zeros(STEPS, count)
        ends: dict[str, int] = {}
        for t in range(STEPS):
            with torch.no_grad():
                choice, value = player(seen)
                act = choice.sample()
            saw[t], did[t], odds[t], worth[t] = seen, act, choice.log_prob(act), value
            after, got, done, cut, why = games.step(act.numpy())
            pay[t], over[t] = torch.from_numpy(got), torch.from_numpy(done.astype(np.float32))
            for w in why:
                ends[w] = ends.get(w, 0) + 1
            seen = torch.from_numpy(after)
        with torch.no_grad():
            _, last = player(seen)
        gain, edge = torch.zeros(STEPS, count), torch.zeros(count)
        for t in reversed(range(STEPS)):
            on = 1.0 - over[t]
            ahead = last if t == STEPS - 1 else worth[t + 1]
            delta = pay[t] + GAMMA * ahead * on - worth[t]
            edge = delta + GAMMA * LAMBDA * on * edge
            gain[t] = edge
        target = gain + worth
        flat = [v.reshape(-1, *v.shape[2:]) for v in (saw, did, odds, gain, target)]
        for _ in range(EPOCHS):
            for pick in torch.randperm(STEPS * count).split(BATCH):
                s, a, o, g, r = (v[pick] for v in flat)
                choice, value = player(s)
                ratio = (choice.log_prob(a) - o).exp()
                g = (g - g.mean()) / (g.std() + 1e-8)
                loss = (
                    -torch.min(ratio * g, ratio.clamp(1 - CLIP, 1 + CLIP) * g).mean()
                    + 0.5 * (value - r).pow(2).mean() - ENTROPY * choice.entropy().mean()
                )
                tuner.zero_grad()
                loss.backward()
                nn.utils.clip_grad_norm_(player.parameters(), 0.5)
                tuner.step()
        if lesson % 5 == 0:
            rate = lesson * STEPS * count / (time.time() - began)
            print(f'lesson {lesson}: pay {pay.mean():.3f} a choice, ends {ends}, '
                  f'{rate:.0f} choices a second', flush=True)
        if lesson % 25 == 0:
            torch.save(player.state_dict(), args.work / 'player.pt')
            limit = base + course.frames + LONGEST * HOLD
            if args.eval_episodes > 0:
                def choose(obs_vec: np.ndarray) -> int:
                    with torch.no_grad():
                        dist, _ = player(torch.from_numpy(obs_vec)[None])
                    return int(dist.probs.argmax())

                auto = evaluate_policy(course, choose, limit, episodes=args.eval_episodes)
                print(
                    f'  autonomous (0 rollbacks): {auto.successes}/{auto.episodes} '
                    f'({auto.success_rate:.0%}), mean checkpoints {auto.mean_checkpoints:.2f}, '
                    f'best frame {auto.best_frame}',
                    flush=True,
                )
                if auto.best_frame is not None and (best_auto is None or auto.best_frame < best_auto):
                    best_auto = auto.best_frame
                    (args.work / 'autonomous.ctl').write_text(
                        '\n'.join(opening + auto.commands + ['step 300 0']) + '\n',
                        encoding='utf-8',
                    )
            p = play(course, player, limit)
            at, left = p[5]
            print(f'  played: {"arrives" if p[0] else "does not arrive"} at frame {p[1]}, '
                  f'{p[2]} checkpoints passed, went back {p[4]} times; ended at '
                  f'({at[0]:.0f}, {at[1]:.0f}, {at[2]:.0f}) with {left} left', flush=True)
            if p[0] and (best is None or p[1] < best):
                best = p[1]
                (args.work / 'learnt.ctl').write_text(
                    '\n'.join(opening + p[3] + ['step 300 0']) + '\n', encoding='utf-8'
                )
                print(f'  kept: arrives at frame {best}', flush=True)
    games.close()
    course.close()
    torch.save(player.state_dict(), args.work / 'player.pt')
    print(f'best: {best}; autonomous best: {best_auto}; the route: {base + course.frames}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
