"""Source identity carried through expansion without adding geometry options.

Authored IDs are local to an instance (global for top-level pieces). Legacy
pieces retain positional IDs; their identity is explicitly not insertion-stable.
"""

from __future__ import annotations

import copy
from dataclasses import asdict, dataclass
import re
from typing import Any


def pointer(value: str) -> str:
    return value.replace('~', '~0').replace('/', '~1')


@dataclass(frozen=True)
class Origin:
    entity_id: str
    pointer: str
    instances: tuple[dict, ...] = ()
    stable: bool = False
    override_pointer: str | None = None

    def data(self) -> dict:
        result = asdict(self)
        if self.override_pointer is None:
            result.pop('override_pointer')
        return result


class Piece(dict):
    """A normal piece mapping with provenance preserved by deepcopy/mirror.

    It also notes each field the builder looks up, shared with its copies,
    so the fields it never reads (a misspelt one, most often) can be named.
    Iterating over it reads nothing."""

    def __init__(self, value: dict, origin: Origin, reads: set | None = None):
        super().__init__(value)
        self.origin = origin
        self.reads: set = set() if reads is None else reads

    def __getitem__(self, key: Any) -> Any:
        self.reads.add(key)
        return super().__getitem__(key)

    def __contains__(self, key: object) -> bool:
        self.reads.add(key)
        return super().__contains__(key)

    def get(self, key: Any, default: Any = None) -> Any:
        self.reads.add(key)
        return super().get(key, default)

    def pop(self, key: Any, *default: Any) -> Any:
        self.reads.add(key)
        return super().pop(key, *default)

    def setdefault(self, key: Any, default: Any = None) -> Any:
        self.reads.add(key)
        return super().setdefault(key, default)

    def copy(self) -> Piece:
        return Piece(self, self.origin, self.reads)

    def __deepcopy__(self, memo: dict) -> Piece:
        return Piece(copy.deepcopy(dict(self), memo), self.origin, self.reads)


def identify(
    item: dict, path: str, scope: str, fallback: str, version: int, stable_parent: bool
) -> tuple[str, bool]:
    name = item.get('id')
    if 'id' not in item:
        return f'{scope}/position/{fallback}', False
    if version != 1:
        raise ValueError(f'{path}: authored IDs require route schema_version 1')
    if not isinstance(name, str) or not re.fullmatch(r'[A-Za-z][A-Za-z0-9_.-]*', name):
        raise ValueError(f'{path}/id: use a letter followed by letters, digits, _, . or -')
    return f'{scope}/id/{name}', stable_parent


def part_id(part) -> str:
    """Stable identifier for a laid-out route Part."""
    return part.origin.entity_id if part.origin else f'sector/{part.sector}/{part.what}/{part.step}'
