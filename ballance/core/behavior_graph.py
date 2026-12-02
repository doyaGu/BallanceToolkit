"""Low-level Virtools 2.1 CKBehavior patch-plan builder and script spec helpers.

Provides the declarative `BehaviorPlan` DSL targeting `nmo patch apply` v2
operations, plus shared Stock-BB GUID lookups and vector formatting helpers
used by both visual animation scripts and physical elevator state machines.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any

from .registry import load_spec
from .types import Vec3

# CK_SCENEOBJECT_START_ACTIVATE (0x0001) | CK_SCENEOBJECT_START_RESET (0x0040)
START_ACTIVATE_RESET = 0x0001 | 0x0040
# CKBEHAVIOR_SCRIPT (0x0002) | CKBEHAVIOR_TOPMOST (0x4000)
SCRIPT_TOPMOST_FLAGS = 0x0002 | 0x4000


@dataclass(frozen=True)
class ScriptContext:
    """Typed object/mesh lookup context supplied to each registered script emitter."""

    objects_by_name: dict[str, int]
    meshes_by_object: dict[str, int]
    index: int
    dispatcher_name: str


def script_rules() -> dict[str, Any]:
    """Load the declarative Stock-BB script rules specification."""
    return load_spec('script_rules')


def bb_guid(name: str) -> str:
    """Return the normalized Stock Virtools 2.1 Building Block GUID by name."""
    return str(script_rules()['building_blocks'][name]['guid'])


def op_guid(name: str) -> str:
    """Return the normalized Stock Virtools 2.1 Parameter Operation GUID by name."""
    return str(script_rules()['parameter_operations'][name])


def type_guid(name: str) -> str:
    """Return the normalized Stock Virtools 2.1 Parameter Type GUID by name."""
    return str(script_rules()['parameter_types'][name])


def vec3_str(p: Vec3 | list[float]) -> str:
    """Format a 3D vector for Virtools patch-plan parameter values."""
    return f'{float(p[0]):.4f},{float(p[1]):.4f},{float(p[2]):.4f}'


def vec3_tuple(p: list[float] | tuple[float, float, float], label: str) -> Vec3:
    """Validate and convert a 3-element coordinate sequence to a float tuple."""
    if not isinstance(p, (list, tuple)) or len(p) != 3:
        raise ValueError(f'{label} must be a 3-element vector')
    return (float(p[0]), float(p[1]), float(p[2]))


def resolve_target(objects_by_name: dict[str, int], name: str, label: str = 'target') -> int:
    """Resolve an object name in the packed scene or raise a clear ValueError."""
    if name not in objects_by_name:
        raise ValueError(f'{label} object {name!r} not found in packed level')
    return objects_by_name[name]


def default_script_name(spec: dict[str, Any]) -> str:
    """Resolve the canonical script name used by both emitters and keyframe schedules."""
    kind = str(spec['kind'])
    if kind == 'physics_elevator':
        return str(spec.get('script_name') or spec.get('platform') or spec.get('id') or 'Elevator')
    target = str(spec.get('target') or '')
    if kind == 'shuttle':
        return str(spec.get('script_name') or f'{target} Shuttle')
    if kind == 'waypoints':
        return str(spec.get('script_name') or f'{target} Waypoints')
    if kind == 'bob':
        return str(spec.get('script_name') or f'{target} Bob')
    if kind == 'rotate':
        return str(spec.get('script_name') or f'{target} Rotate')
    return str(spec.get('script_name') or spec.get('id') or target or kind)


class BehaviorPlan:
    """Declarative Virtools 2.1 patch-plan builder for CKBehavior graphs."""

    def __init__(self) -> None:
        self.ops: list[dict[str, Any]] = []

    def add(self, op: dict[str, Any]) -> int:
        self.ops.append(op)
        return len(self.ops) - 1

    @staticmethod
    def ref(key: str, where: tuple[int, str] | int) -> dict[str, Any]:
        if isinstance(where, int):
            return {f'{key}_id': where}
        return {f'{key}_operation': where[0] + 1, f'{key}_handle': where[1]}

    def graph(self, owner_id: int, name: str) -> tuple[int, str]:
        idx = self.add({'op': 'add_graph', 'behavior_id': owner_id, 'name': name})
        return (idx, 'node')

    def set_activity(self, behavior: tuple[int, str], flags: int) -> None:
        self.add(
            {
                'op': 'set_attributes',
                **self.ref('target', behavior),
                'kind': 'behavior',
                'flags': SCRIPT_TOPMOST_FLAGS,
                'has_activity': True,
                'activity_flags': flags,
            }
        )

    def set_io_active(self, io_port: tuple[int, str], active: bool = True) -> None:
        self.add(
            {
                'op': 'set_attributes',
                **self.ref('target', io_port),
                'kind': 'io',
                'active': active,
            }
        )

    def add_io(self, behavior: tuple[int, str], kind: str, name: str) -> tuple[int, str]:
        idx = self.add(
            {
                'op': 'add_io',
                **self.ref('behavior', behavior),
                'kind': kind,
                'name': name,
            }
        )
        return (idx, 'io')

    def node(
        self,
        parent: tuple[int, str],
        guid: str,
        name: str,
        values: dict[str, Any] | None = None,
    ) -> int:
        op: dict[str, Any] = {
            'op': 'add_node',
            **self.ref('behavior', parent),
            'guid': guid,
            'name': name,
        }
        if guid in (bb_guid('Send Message'), bb_guid('Wait Message')):
            op['manager_entry'] = {'policy': 'create_missing', 'schema': 'message'}
        idx = self.add(op)
        for pin, val in (values or {}).items():
            self.value((idx, f'input_param:{pin}'), val)
        return idx

    def value(
        self, parameter: tuple[int, str] | int, value: Any, *, message: bool = False
    ) -> None:
        op: dict[str, Any] = {'op': 'set_parameter_value', **self.ref('parameter', parameter)}
        if isinstance(value, bool):
            op['value'] = 'TRUE' if value else 'FALSE'
        else:
            op['value'] = str(value)
        if message:
            op['manager_entry'] = {'policy': 'create_missing', 'schema': 'message'}
        self.add(op)

    def link(
        self,
        parent: tuple[int, str],
        source: tuple[int, str],
        target: tuple[int, str],
        delay: int = 0,
    ) -> None:
        op: dict[str, Any] = {
            'op': 'add_behavior_link',
            **self.ref('parent', parent),
            **self.ref('from', source),
            **self.ref('to', target),
        }
        if delay:
            op['activation_delay'] = delay
        self.add(op)

    def wire(self, source: tuple[int, str], target: tuple[int, str]) -> None:
        self.add(
            {
                'op': 'connect_parameter',
                **self.ref('source', source),
                **self.ref('target', target),
            }
        )

    def local(
        self,
        parent: tuple[int, str],
        type_guid_str: str,
        name: str,
        value: Any = None,
    ) -> tuple[int, str]:
        p = self.add(
            {
                'op': 'add_parameter',
                **self.ref('owner', parent),
                'kind': 'local',
                'type_guid': type_guid_str,
                'name': name,
            }
        )
        if value is not None:
            self.value((p, 'parameter'), value)
        return (p, 'parameter')

    def operation(
        self,
        parent: tuple[int, str],
        guid: str,
        result_type: str,
        name: str,
        in1: tuple[int, str],
        in2: tuple[int, str] | None = None,
    ) -> tuple[int, str]:
        result = self.local(parent, result_type, name)
        op: dict[str, Any] = {
            'op': 'add_operation',
            **self.ref('parent', parent),
            'operation_guid': guid,
            **self.ref('in1', in1),
            **self.ref('out', result),
        }
        if in2 is not None:
            op.update(self.ref('in2', in2))
        return (self.add(op), 'out')

    def by_name(self, parent: tuple[int, str], name: str, target_type_guid: str) -> tuple[int, str]:
        text = self.local(parent, type_guid('String'), f'{name} Name', name)
        return self.operation(
            parent, op_guid('Get Object By Name'), target_type_guid, name, text
        )
