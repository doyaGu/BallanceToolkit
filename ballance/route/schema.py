"""A JSON Schema for route.json, made from the piece catalog.

Editors read it to complete piece kinds and their fields and to flag a piece
that names no kind.  Fields it does not list are allowed: the builder, not the
schema, is what decides a route is valid.
"""

from __future__ import annotations

from typing import Any

from ..game.resources import catalog as resource_catalog
from .ir.specs import PIECE_CATALOG
from .layout import HEADINGS

SCHEMA_ID = 'https://github.com/doyaGu/BallanceToolkit/route.schema.json'

# fields any piece may carry besides its kind's own
COMMON_PIECE_FIELDS: dict[str, dict[str, Any]] = {
    'id': {
        'type': 'string',
        'description': 'A name other parts of the route refer to this piece by',
    },
    'name': {'type': 'string', 'description': 'A label for the piece'},
    'deck': {'type': 'integer', 'description': 'The deck (height level) the piece is on'},
    'branches': {'type': 'array', 'description': 'Side routes leaving this piece'},
    'elements': {'description': 'Checkpoints, items and mechanisms placed along the piece'},
}

WORLD_POINT = {'type': 'array', 'items': {'type': 'number'}, 'minItems': 3, 'maxItems': 3}
SCRIPT_ITEM = {
    'type': 'object',
    'if': {'properties': {'kind': {'const': 'latch'}}, 'required': ['kind']},
    'then': {
        'required': ['id', 'sensors', 'moves'],
        'properties': {
            'id': {'type': 'string', 'minLength': 1},
            'sector': {
                'type': 'integer',
                'minimum': 1,
                'description': 'Sector that arms this one-shot lock',
            },
            'mode': {
                'enum': ['any', 'all', 'sequence', 'collect'],
                'default': 'all',
                'description': 'collect remembers up to five contacts in any order',
            },
            'duration_ms': {'type': 'number', 'exclusiveMinimum': 0},
            'sensors': {
                'type': 'array',
                'minItems': 1,
                'maxItems': 32,
                'items': {
                    'type': 'object',
                    'required': ['body', 'socket', 'radius'],
                    'properties': {
                        'body': {'type': 'string'},
                        'socket': {'type': 'string'},
                        'radius': {'type': 'number', 'exclusiveMinimum': 0},
                    },
                },
            },
            'moves': {
                'type': 'array',
                'minItems': 1,
                'items': {
                    'type': 'object',
                    'required': ['target', 'from', 'to'],
                    'properties': {
                        'target': {'type': 'string'},
                        'from': WORLD_POINT,
                        'to': WORLD_POINT,
                        'solid': {
                            'enum': ['never', 'before', 'after'],
                            'description': 'Fixed convex collision before travel or after docking',
                        },
                    },
                },
            },
        },
    },
}

TOP_LEVEL_FIELDS: dict[str, dict[str, Any]] = {
    'schema_version': {'const': 1},
    'name': {'type': 'string', 'description': 'The level name'},
    'description': {'type': 'string'},
    'sector_names': {'type': 'array', 'items': {'type': 'string'}},
    'placements': {'description': 'Elements placed by position rather than along a piece'},
    'mechanisms': {'description': 'Mechanism settings'},
    'passages': {'description': 'Ways between sectors besides the main road'},
    'death_zones': {'description': 'Death zones besides the generated ones'},
    'scenery': {'description': 'Scenery placed around the route'},
    'props': {
        'type': 'array',
        'description': 'Custom models (OBJ, glTF or parts) placed in the level',
        'items': {
            'type': 'object',
            'properties': {
                'shadow': {
                    'enum': ['auto', True, False, 'deck', 'layered'],
                    'description': 'deck follows motion. layered splits static OBJ or parts only.',
                },
                'shadow_materials': {
                    'type': 'array',
                    'items': {'type': 'string'},
                    'description': 'Top material filter for layered receivers',
                },
            },
        },
    },
    'prop_defs': {'type': 'object', 'description': 'Reusable prop definitions'},
    'materials': {'description': 'Material overrides'},
    'progression': {
        'type': 'object',
        'required': ['regions', 'start', 'finish', 'edges'],
        'description': 'Puzzle graph with named regions and cross-sector edges.',
        'properties': {
            'regions': {
                'type': 'object',
                'additionalProperties': {'type': 'integer', 'minimum': 1},
            },
            'start': {'type': 'string'},
            **{
                k: {'type': 'array', 'items': {'type': 'string'}, 'uniqueItems': True}
                for k in ('flags', 'initial', 'finish')
            },
            'edges': {
                'type': 'array',
                'items': {
                    'type': 'object',
                    'required': ['id', 'from', 'to'],
                    'properties': {
                        **{k: {'type': 'string'} for k in ('id', 'from', 'to')},
                        **{
                            k: {'type': 'array', 'items': {'type': 'string'}}
                            for k in ('needs', 'excludes', 'set', 'clear')
                        },
                        'both': {'type': 'boolean'},
                    },
                },
            },
        },
    },
    'surface_checks': {
        'type': 'object',
        'description': 'World-space joints, required receivers and closed solids',
        'properties': {
            'joints': {
                'type': 'array',
                'items': {
                    'type': 'object',
                    'required': ['left', 'right', 'start', 'end'],
                    'properties': {
                        'left': {'description': 'Object name or names'},
                        'right': {'description': 'Object name or names'},
                        'start': WORLD_POINT,
                        'end': WORLD_POINT,
                        'positions': {'description': 'Absolute docking positions by object name'},
                    },
                },
            },
            'tolerance': {'type': 'number', 'exclusiveMinimum': 0, 'maximum': 0.1},
            'receivers': {'type': 'array', 'items': {'type': 'string'}},
            'solids': {'type': 'array', 'items': {'type': 'string'}},
            'sweeps': {
                'type': 'array',
                'items': {
                    'type': 'object',
                    'required': ['target', 'to', 'avoid'],
                    'description': 'Conservative translation test against named keep-out objects',
                    'properties': {
                        'target': {'type': 'string'},
                        'to': WORLD_POINT,
                        'avoid': {'type': 'array', 'items': {'type': 'string'}},
                        'clearance': {'type': 'number', 'minimum': 0},
                    },
                },
            },
        },
    },
    'scripts': {
        'description': 'Stock motion scripts or proximity latches (all, any, sequence, collect)',
        'items': SCRIPT_ITEM,
        'properties': {'items': {'type': 'array', 'items': SCRIPT_ITEM}},
    },
    'gameplay': {'description': 'Gameplay scenarios the level is verified against'},
    'definitions': {
        'type': 'object',
        'description': 'Named groups of pieces, with parameters, that pieces lay with "use"',
    },
}


def _piece(kind: str) -> dict[str, Any]:
    spec = PIECE_CATALOG.require(kind)
    properties: dict[str, Any] = {kind: {'description': f'{kind} ({spec.category} piece)'}}
    for field in spec.editable_fields:
        if field != kind:
            properties.setdefault(field, {})
    for field, rule in COMMON_PIECE_FIELDS.items():
        properties.setdefault(field, rule)
    return {
        'title': kind,
        'type': 'object',
        'required': [kind],
        'properties': properties,
    }


def _resource_piece() -> dict[str, Any]:
    """A piece laid from a named native resource, with that resource's parameters."""
    names: list[str] = []
    parameters: set[str] = set()
    for name, spec in resource_catalog().items():
        placement = spec.get('placement', {})
        if 'route' in placement or 'module' in placement:
            names.append(name)
            parameters.update(placement.get('parameters', ()))
    properties: dict[str, Any] = {
        'resource': {'enum': sorted(names), 'description': 'A native resource laid as a piece'},
    }
    for field in sorted(parameters):
        properties.setdefault(field, {})
    for field, rule in COMMON_PIECE_FIELDS.items():
        properties.setdefault(field, rule)
    return {
        'title': 'resource',
        'type': 'object',
        'required': ['resource'],
        'properties': properties,
    }


def route_schema() -> dict[str, Any]:
    """The route.json schema for this toolkit's pieces."""
    kinds = sorted(PIECE_CATALOG.all_kinds())
    piece = {
        'description': 'One route piece: an object with exactly one piece kind key',
        'anyOf': [
            *({'$ref': f'#/$defs/piece_{kind}'} for kind in kinds),
            {'$ref': '#/$defs/use'},
            {'$ref': '#/$defs/resource'},
        ],
    }
    use = {
        'title': 'use',
        'description': 'Pieces of a definition from the top-level "definitions", filled in',
        'type': 'object',
        'required': ['use'],
        'additionalProperties': False,
        'properties': {
            'use': {'type': 'string', 'description': 'The definition to lay'},
            'with': {'type': 'object', 'description': "Values for the definition's parameters"},
            'repeat': {'type': 'integer', 'minimum': 1},
            'mirror': {'type': 'boolean'},
            'id': {'type': 'string'},
        },
    }
    pieces = {'type': 'array', 'items': {'$ref': '#/$defs/piece'}}
    return {
        '$schema': 'https://json-schema.org/draft/2020-12/schema',
        '$id': SCHEMA_ID,
        'title': 'Ballance route',
        'type': 'object',
        'required': ['start', 'sectors'],
        'properties': {
            '$schema': {'type': 'string'},
            **TOP_LEVEL_FIELDS,
            'start': {
                'type': 'object',
                'description': 'Where the ball starts and which way the route leaves',
                'required': ['x', 'z'],
                'properties': {
                    'x': {'type': 'number'},
                    'y': {'type': 'number'},
                    'z': {'type': 'number'},
                    'heading': {'enum': list(HEADINGS)},
                },
            },
            'sectors': {
                'type': 'array',
                'minItems': 1,
                'description': 'The sectors in order, each a list of pieces',
                'items': pieces,
            },
        },
        '$defs': {
            'piece': piece,
            'use': use,
            'resource': _resource_piece(),
            **{f'piece_{kind}': _piece(kind) for kind in kinds},
        },
    }
