"""What trying has taught, kept by kind so that it holds elsewhere.

A try is made at one place, but what it shows is about a kind of thing: a
flight that needs this much speed with that much fall, a climb this steep, a
roll along something narrow, an option taken before such a step.  The book
counts wins and losses by kind and by ball, not by place.  A guide prices
its steps by them (a kind that keeps failing costs more wherever it is), and
a search takes first the options that have won before such steps.  Saved to
a file, the counts go on to the next sector and the next level.
"""

from __future__ import annotations

import json
from pathlib import Path

TRY_COST = 12.0  # cells a failed try is worth
DEAREST = 400.0  # the most a kind of step is made to cost
TRUST = 2.0  # wins a kind is given before any is seen
MOST = 20000  # a count that gets here is halved, with its other
# how often an option of each family gets on, before any is seen
FAMILIES = {
    'go': 0.6, 'rush': 0.4, 'aside': 0.3, 'stop': 0.25, 'runup': 0.3, 'careful': 0.35,
}


def _name(*parts) -> str:
    return '|'.join(str(p) for p in parts)


class Book:
    def __init__(self, path: Path | None = None) -> None:
        self.path = path
        self.version: int = 0
        self.steps: dict[str, list[int]] = {}  # ball|kind: wins, losses
        self.options: dict[str, list[int]] = {}  # ball|kind ahead|family: wins, tries
        self._step_keys: dict[tuple[str, tuple], str] = {}
        self._opt_keys: dict[tuple[str, tuple, str], str] = {}
        if path is not None and path.is_file():
            saved = json.loads(path.read_text(encoding='utf-8'))
            self.steps, self.options = saved.get('steps', {}), saved.get('options', {})

    def save(self) -> None:
        if self.path is not None:
            self.path.parent.mkdir(parents=True, exist_ok=True)
            kept = {'steps': self.steps, 'options': self.options}
            self.path.write_text(json.dumps(kept, indent=1, sort_keys=True), encoding='utf-8')

    def step(self, ball: str, kind: tuple, won: bool) -> None:
        sk = self._step_keys.get((ball, kind))
        if sk is None:
            sk = self._step_keys[(ball, kind)] = _name(ball, *kind)
        count = self.steps.get(sk)
        if count is None:
            count = self.steps[sk] = [0, 0]
        idx = 0 if won else 1
        count[idx] += 1
        self.version += 1
        if count[idx] >= MOST:  # both halved: the older counts fade
            count[0], count[1] = count[0] // 2, count[1] // 2

    def _odds(self, ball: str, kind: tuple, doubt: float = 0.0) -> float:
        sk = self._step_keys.get((ball, kind))
        if sk is None:
            sk = self._step_keys[(ball, kind)] = _name(ball, *kind)
        wins, losses = self.steps.get(sk, (0, 0))
        return (losses + doubt) / (wins + TRUST)

    def price(self, ball: str, kind: tuple, doubt: float = 0.0) -> float:
        """What a step of a kind costs more for having failed: the tries it
        is expected to take beyond what a roll on open ground takes (a try
        fails there too, now and then, for what comes after), each worth
        TRY_COST.  doubt: losses it is taken to have had before any is seen
        (a step thought hard), which wins wear away."""
        plain = self._odds(ball, ('roll', 'open'))
        return min(DEAREST, TRY_COST * max(0.0, self._odds(ball, kind, doubt) - plain))

    def option(self, ball: str, ahead: tuple, family: str, won: bool) -> None:
        ok = self._opt_keys.get((ball, ahead, family))
        if ok is None:
            ok = self._opt_keys[(ball, ahead, family)] = _name(ball, *ahead, family)
        count = self.options.get(ok)
        if count is None:
            count = self.options[ok] = [0, 0]
        count[0] += won
        count[1] += 1
        if count[1] >= MOST:
            count[0], count[1] = count[0] // 2, count[1] // 2

    def chance(self, ball: str, ahead: tuple, family: str) -> float:
        """How likely an option of a family is to get on, before a step of a kind."""
        ok = self._opt_keys.get((ball, ahead, family))
        if ok is None:
            ok = self._opt_keys[(ball, ahead, family)] = _name(ball, *ahead, family)
        wins, tries = self.options.get(ok, (0, 0))
        return (wins + TRUST * FAMILIES[family]) / (tries + TRUST)
