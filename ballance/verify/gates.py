"""Declarative verification gate registry shared by `verify.report` and `ballance.cli`.

Each gate declares its `gate_id`, execution `phase`, `run(ctx)` callable, and
`format_summary(check)` renderer. Adding a new verification gate requires
registering one `VerificationGate` entry without touching orchestration or
summary formatting switchboards.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Callable, Literal

from ..core.diagnostics import GateResult
from ..core.nmo import Nmo
from ..core.registry import Registry

GatePhase = Literal['source', 'scene', 'route', 'play', 'post_play']


@dataclass
class VerifyContext:
    source: Path
    nmo: Nmo
    frames: int | None
    game: Path | None
    sector: int
    strict: bool
    checks: dict[str, dict[str, Any]] = field(default_factory=dict)
    scene: Any = None
    route_path: Path | None = None
    layout: Any = None
    assets: Any = None
    play_succeeded: bool = False


@dataclass(frozen=True)
class VerificationGate:
    gate_id: str
    phase: GatePhase
    run: Callable[[VerifyContext], dict[str, Any] | None]
    format_summary: Callable[[dict[str, Any]], tuple[str, list[str]]]
    description: str = ''


VERIFICATION_GATES: Registry[VerificationGate] = Registry('verification_gate')


def default_summary_formatter(check: dict[str, Any]) -> tuple[str, list[str]]:
    detail = str(check.get('error') or check.get('reason') or '')
    return detail, []


def to_gate_results(report: dict[str, Any]) -> list[GateResult]:
    """Convert a `verify.report` checks dictionary into typed `GateResult` objects."""
    results: list[GateResult] = []
    for gate_id, check in report.get('checks', {}).items():
        gate = VERIFICATION_GATES.get(gate_id)
        detail, _ = (
            gate.format_summary(check) if gate is not None else default_summary_formatter(check)
        )
        results.append(
            GateResult(
                gate_id=gate_id,
                status=check.get('status', 'unavailable'),
                summary=detail,
                scope=check.get('scope'),
                metrics={
                    k: v
                    for k, v in check.items()
                    if k not in ('status', 'scope', 'findings') and isinstance(v, (int, float, bool))
                },
            )
        )
    return results
