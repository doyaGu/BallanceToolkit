"""Pure native mechanism dynamics parameter validation and joint-angle clamps.

Separated from `route.dynamics` NMO code generation so mechanism placement and
motion-volume analysis depend downward on a pure leaf module with zero cycles.
"""

from __future__ import annotations

from functools import lru_cache
import json
from pathlib import Path

from ...core import project
from ...core.path import number

CATALOG = Path(__file__).resolve().parents[3] / 'data/mechanism_parameters.json'


@lru_cache(maxsize=1)
def profiles():
    return json.loads(CATALOG.read_text(encoding='utf-8'))['profiles']


def parameters(kind: str, value: dict) -> dict:
    profile = profiles().get(kind, {})
    if not isinstance(value, dict) or set(value) - profile.keys():
        raise ValueError(f'{kind}: unsupported dynamics parameters')
    result = {key: parameter['default'] for key, parameter in profile.items()}
    for key, parameter_value in value.items():
        parameter = profile[key]
        if type(parameter['default']) is bool:
            if type(parameter_value) is not bool:
                raise ValueError(f'{kind}.{key} must be boolean')
        else:
            parameter_value = number(parameter_value, key)
            if not parameter['min'] <= parameter_value <= parameter['max']:
                raise ValueError(
                    f'{kind}.{key} must be in [{parameter["min"]}, {parameter["max"]}]'
                )
        result[key] = parameter_value
    if result.get('limits_enabled') and result['lower_angle'] >= result['upper_angle']:
        raise ValueError('A joint needs a nonzero angular range containing its initial pose')
    return result


def variant(identifier: str, kind: str, values: dict) -> str | None:
    defaults = parameters(kind, {})
    if values == defaults:
        return None
    return kind + '_Edit_' + project.content_identity({'id': identifier, 'values': values})[:16]


def joint_angles(instance: dict, recipe: dict) -> list[float]:
    angles = list(recipe.get('angles', [-180, 180]))
    settings = instance.get('settings', {}).get('physics', {})
    if settings.get('limits_enabled'):
        angles = [max(angles[0], settings['lower_angle']), min(angles[1], settings['upper_angle'])]
    if instance.get('stops'):
        angles = [
            max(angles[0], instance['stops']['angles'][0]),
            min(angles[1], instance['stops']['angles'][1]),
        ]
    return angles
