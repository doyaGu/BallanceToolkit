"""Unified structured diagnostic and verification-gate result models.

Shared across `extract`, `plan`, `route`, `rooms`, and `verify` so every
validator, compiler check, and verification gate emits a consistent,
JSON-serializable record without ad-hoc status switches.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any, Literal

Severity = Literal['error', 'warning', 'info']
GateStatus = Literal['passed', 'review', 'failed', 'skipped', 'unavailable']

VALID_SEVERITIES: tuple[Severity, ...] = ('error', 'warning', 'info')
VALID_GATE_STATUSES: tuple[GateStatus, ...] = (
    'passed',
    'review',
    'failed',
    'skipped',
    'unavailable',
)


@dataclass(frozen=True)
class Diagnostic:
    """One structured finding emitted by a check rule, compiler pass, or gate."""

    severity: Severity
    code: str
    message: str
    category: str = 'general'
    owner: str | None = None
    location: tuple[float, ...] | list[float] | None = None
    details: dict[str, Any] = field(default_factory=dict)

    def to_dict(self) -> dict[str, Any]:
        payload: dict[str, Any] = {
            'severity': self.severity,
            'code': self.code,
            'message': self.message,
        }
        if self.category != 'general':
            payload['category'] = self.category
        if self.owner is not None:
            payload['owner'] = self.owner
        if self.location is not None:
            payload['location'] = [round(float(v), 4) for v in self.location]
        if self.details:
            payload['details'] = dict(self.details)
        return payload


@dataclass(frozen=True)
class GateResult:
    """Uniform outcome returned by any declarative verification gate."""

    gate_id: str
    status: GateStatus
    summary: str = ''
    diagnostics: tuple[Diagnostic, ...] = ()
    metrics: dict[str, Any] = field(default_factory=dict)
    scope: str | None = None
    evidence: dict[str, Any] = field(default_factory=dict)

    @property
    def ok(self) -> bool:
        return self.status == 'passed'

    def count(self, severity: Severity) -> int:
        return sum(1 for item in self.diagnostics if item.severity == severity)

    def to_dict(self) -> dict[str, Any]:
        payload: dict[str, Any] = {
            'gate_id': self.gate_id,
            'status': self.status,
            'summary': self.summary,
            'diagnostics': [item.to_dict() for item in self.diagnostics],
        }
        if self.metrics:
            payload['metrics'] = dict(self.metrics)
        if self.scope is not None:
            payload['scope'] = self.scope
        if self.evidence:
            payload['evidence'] = dict(self.evidence)
        return payload


def overall_gate_status(statuses: list[GateStatus] | tuple[GateStatus, ...]) -> GateStatus:
    """Aggregate individual gate statuses using the canonical severity lattice."""
    if 'failed' in statuses:
        return 'failed'
    if 'review' in statuses:
        return 'review'
    if 'unavailable' in statuses:
        return 'unavailable'
    if 'passed' in statuses:
        return 'passed'
    return 'skipped'
