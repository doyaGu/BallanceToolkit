"""Generic declarative spec loading, schema validation, and handler registries.

Every layer (`core`, `game`, `kit`, `route`, `rooms`, `plan`, `extract`,
`verify`) uses `Registry` and `load_spec` so domain kinds, traits, rules,
and handlers live in declarative tables rather than scattered `if/elif` chains.
"""

from __future__ import annotations

import copy
import functools
import hashlib
import json
from pathlib import Path
from typing import Any, Callable, Generic, Iterable, Iterator, TypeVar

T = TypeVar('T')

SPECS_DIR = Path(__file__).resolve().parents[1] / 'specs'


def spec_path(name: str) -> Path:
    """Return the path to a declarative JSON spec under `ballance/specs/`."""
    filename = name if name.endswith('.json') else f'{name}.json'
    return SPECS_DIR / filename


def spec_digest(value: Any) -> str:
    """Deterministic SHA-256 hex digest of any JSON-serializable spec payload."""
    canonical = json.dumps(value, sort_keys=True, separators=(',', ':'), allow_nan=False)
    return hashlib.sha256(canonical.encode('utf-8')).hexdigest()


@functools.lru_cache(maxsize=32)
def _load_spec_cached(filename: str, expected_version: int) -> dict[str, Any]:
    path = spec_path(filename)
    if not path.is_file():
        raise FileNotFoundError(f'missing declarative spec: {path}')
    raw = json.loads(path.read_text(encoding='utf-8'))
    if not isinstance(raw, dict):
        raise ValueError(f'{path.name}: top-level spec must be a JSON object')
    if raw.get('schema_version') != expected_version:
        raise ValueError(
            f'{path.name}: expected schema_version {expected_version}, got {raw.get("schema_version")!r}'
        )
    return raw


def load_spec(name: str, *, schema_version: int = 1) -> dict[str, Any]:
    """Load and deep-copy a versioned declarative JSON spec from `ballance/specs/`."""
    filename = name if name.endswith('.json') else f'{name}.json'
    return copy.deepcopy(_load_spec_cached(filename, schema_version))


def list_spec_files() -> list[Path]:
    """Return all declarative JSON spec files under `ballance/specs/` in sorted order."""
    if not SPECS_DIR.is_dir():
        return []
    return sorted(SPECS_DIR.glob('*.json'))


def validate_keys(
    mapping: Any,
    allowed: Iterable[str],
    *,
    required: Iterable[str] = (),
    context: str = 'object',
) -> dict[str, Any]:
    """Validate that `mapping` is a dict containing only `allowed` and all `required` keys."""
    if not isinstance(mapping, dict):
        raise ValueError(f'{context} must be an object')
    allowed_set = set(allowed)
    required_set = set(required)
    missing = sorted(required_set - set(mapping))
    if missing:
        raise ValueError(f'{context} missing required key(s): {", ".join(missing)}')
    unknown = sorted(set(mapping) - allowed_set)
    if unknown:
        raise ValueError(
            f'{context} has unknown key(s): {", ".join(unknown)}; allowed: {sorted(allowed_set)}'
        )
    return mapping


class Registry(Generic[T]):
    """Ordered, explicit key -> entry registry replacing scattered dispatch switches."""

    def __init__(self, name: str) -> None:
        self.name = name
        self._entries: dict[str, T] = {}

    def register(self, key: str, value: T, *, replace: bool = False) -> T:
        if not isinstance(key, str) or not key:
            raise ValueError(f'{self.name}: registry key must be a non-empty string')
        if not replace and key in self._entries:
            raise ValueError(f'{self.name}: duplicate registration for {key!r}')
        self._entries[key] = value
        return value

    def decorator(self, *keys: str, replace: bool = False) -> Callable[[T], T]:
        """Register one callable/class under one or more string keys."""
        if not keys:
            raise ValueError(f'{self.name}: decorator requires at least one key')

        def wrap(target: T) -> T:
            for key in keys:
                self.register(key, target, replace=replace)
            return target

        return wrap

    def get(self, key: str, default: T | None = None) -> T | None:
        return self._entries.get(key, default)

    def require(self, key: str, *, context: str | None = None) -> T:
        if key not in self._entries:
            label = context or self.name
            raise ValueError(
                f'unknown {label} {key!r}; supported: {", ".join(sorted(self._entries))}'
            )
        return self._entries[key]

    def names(self) -> tuple[str, ...]:
        return tuple(self._entries.keys())

    def items(self) -> tuple[tuple[str, T], ...]:
        return tuple(self._entries.items())

    def values(self) -> tuple[T, ...]:
        return tuple(self._entries.values())

    def as_dict(self) -> dict[str, T]:
        return dict(self._entries)

    def __contains__(self, key: object) -> bool:
        return key in self._entries

    def __len__(self) -> int:
        return len(self._entries)

    def __iter__(self) -> Iterator[str]:
        return iter(self._entries)

    def __getitem__(self, key: str) -> T:
        return self.require(key)
