"""The names the game reads a level by (docs/ballance-level-format.md):
groups, element kinds, markers, and the mechanisms the PH templates make."""

from __future__ import annotations

import re
from typing import NamedTuple

from ..core.registry import load_spec
from ..core.types import normalize_ball_kind

_RULES = load_spec('game_rules')
_MECHANISM_RULES = load_spec('mechanism_rules')

MECHANISM_RIDE_PENALTIES: dict[str, dict[str, float]] = {
    part: {ball: float(entry['cost']) for ball, entry in per_ball.items()}
    for part, per_ball in _MECHANISM_RULES['ride_penalties'].items()
}
MECHANISM_PUSH_PENALTIES: dict[str, dict[str, float]] = {
    part: {ball: float(entry['cost']) for ball, entry in per_ball.items()}
    for part, per_ball in _MECHANISM_RULES['push_penalties'].items()
}
FAN_BLOCKER_PREFIXES: tuple[str, ...] = tuple(_MECHANISM_RULES['fan_blocker_prefixes'])


def mechanism_step_penalty(action: str, part: str, ball: str) -> float:
    """Return soft prior penalty for a ball riding or pushing a mechanism part kind."""
    table = (
        MECHANISM_RIDE_PENALTIES
        if action == 'ride'
        else MECHANISM_PUSH_PENALTIES
        if action == 'push'
        else None
    )
    if not table:
        return 0.0
    direct = table.get(part)
    if direct is not None:
        return direct.get(ball, 0.0)
    for prefix, per_ball in table.items():
        if part.startswith(prefix):
            return per_ball.get(ball, 0.0)
    return 0.0

# The classes the original level files hold.
LEVEL_CLASSES: set[str] = set(_RULES['level_classes'])

# The markers: start, checkpoints, reset points, balloon.
MARKERS: list[str] = list(_RULES['markers'])

# Levelinit's PH_Groups: the element kinds, each a template in 3D Entities/PH.
ELEMENT_KINDS: list[str] = list(_RULES['element_kinds'])

SOUND_GROUPS = [f'Sound_{kind}ID_0{i}' for i in (1, 2, 3) for kind in ('Roll', 'Hit')]
# Groups the game looks up by name; without one it logs a single error.
NAMED_GROUPS = ['Phys_FloorRails', 'Phys_FloorStopper', 'Shadow'] + SOUND_GROUPS

# The groups a generated level makes.
LEVEL_GROUPS = [
    'PS_Levelstart',
    'PE_Levelende',
    'PC_Checkpoints',
    'PR_Resetpoints',
    'Phys_Floors',
    'Phys_FloorRails',
    'Phys_FloorStopper',
    'Shadow',
    'DepthTestCubes',
    'Sound_RollID_01',
    'Sound_HitID_01',
    'Sound_RollID_02',
    'Sound_HitID_02',
    'Sound_RollID_03',
    'Sound_HitID_03',
]

GROUP_PRESETS: dict[str, list[str]] = {
    key: list(groups) for key, groups in _RULES['group_presets'].items()
}
STONE_FLOOR_GROUPS: list[str] = list(GROUP_PRESETS['stone_floor'])
STONE_BLOCK_GROUPS: list[str] = list(GROUP_PRESETS['stone_block'])
WOOD_FLOOR_GROUPS: list[str] = list(GROUP_PRESETS['wood_floor'])
RAIL_GROUPS: list[str] = list(GROUP_PRESETS['rail'])
RAILING_GROUPS: list[str] = list(GROUP_PRESETS['railing'])
STOPPER_GROUPS: list[str] = list(GROUP_PRESETS['stopper'])

FLOOR_MATERIALS: set[str] = set(_RULES['material_roles']['floor_materials'])
SCENERY_MATERIALS: list[str] = list(_RULES['material_roles']['scenery_materials'])
FLAMES_TEXTURE: dict[str, str] = dict(_RULES['material_roles']['flames_texture'])
GAMEPLAY_MESSAGES: frozenset[str] = frozenset(_RULES['gameplay_messages'])
FINISH_BALLOON_RULES: dict[str, object] = dict(_RULES['finish_balloon'])
FINISH_BALLOON_PREFERRED_BALLS: tuple[str, ...] = tuple(
    _RULES['finish_balloon']['preferred_balls']
)
FINISH_BALLOON_ALLOWED_BALLS: tuple[str, ...] = tuple(
    _RULES['finish_balloon']['allowed_balls']
)
FINISH_BALLOON_FORBIDDEN_BALLS: tuple[str, ...] = tuple(
    _RULES['finish_balloon']['forbidden_balls']
)
FINISH_BALLOON_OVERWEIGHT_REASON: str = str(_RULES['finish_balloon']['reason'])
SHADOW_RULES: dict[str, float] = {k: float(v) for k, v in _RULES['shadow'].items()}
CHECK_RULES: dict[str, object] = dict(_RULES['check_rules'])
CAMERA_RULES: dict[str, object] = dict(_RULES['camera'])
CAMERA_DIRECTIONS: dict[str, tuple[float, float, float]] = {
    name: (float(vec[0]), float(vec[1]), float(vec[2]))
    for name, vec in _RULES['camera']['directions'].items()
}
SHADOW_REGRESSION_RULES: dict[str, object] = dict(_RULES['shadow_regression'])
RETAIL_TEXTURES: frozenset[str] = frozenset(name.lower() for name in _RULES['retail_textures'])

_COLLISION_PHYS_GROUP: dict[str, str | None] = {
    'none': None,
    'floor': 'Phys_Floors',
    'wood': 'Phys_Floors',
    'rail': 'Phys_FloorRails',
    'railing': 'Phys_FloorRails',
    'stopper': 'Phys_FloorStopper',
}
_COLLISION_AUTO_SOUND: dict[str, str] = {
    'none': 'none',
    'stopper': 'none',
    'floor': 'stone',
    'wood': 'wood',
    'rail': 'metal',
    'railing': 'metal',
}
_SOUND_ID: dict[str, str] = {'stone': '01', 'wood': '02', 'metal': '03'}


def resolve_collision_groups(collision: str, sound: str, shadow: str | bool) -> list[str]:
    """Resolve Virtools physics/sound/shadow group memberships from declarative role tokens."""
    if collision not in _COLLISION_PHYS_GROUP:
        raise ValueError(f'unknown prop collision mode: {collision!r}')
    if sound not in ('auto', 'stone', 'wood', 'metal', 'none'):
        raise ValueError(f'unknown prop sound mode: {sound!r}')
    if shadow != 'auto' and not isinstance(shadow, bool):
        raise ValueError(f'prop shadow must be "auto" or boolean, got {shadow!r}')

    groups: list[str] = []
    phys = _COLLISION_PHYS_GROUP[collision]
    if phys is not None:
        groups.append(phys)

    resolved_sound = _COLLISION_AUTO_SOUND[collision] if sound == 'auto' else sound
    sound_id = _SOUND_ID.get(resolved_sound)
    if sound_id is not None:
        if collision == 'railing':
            groups.append(f'Sound_HitID_{sound_id}')
        else:
            groups.extend([f'Sound_RollID_{sound_id}', f'Sound_HitID_{sound_id}'])

    want_shadow = collision in ('floor', 'wood') if shadow == 'auto' else shadow
    if want_shadow:
        groups.append('Shadow')
    return groups


def finish_balloon_ball_error(ball: str | None) -> str | None:
    """Return an error message when `ball` is overweight for `PE_Balloon`."""
    if not ball:
        return None
    kind = normalize_ball_kind(ball, allow_none=True)
    if kind in FINISH_BALLOON_FORBIDDEN_BALLS:
        allowed = ' or '.join(name.lower() for name in FINISH_BALLOON_ALLOWED_BALLS)
        return (
            f'the ball reaches PE_Balloon as {kind.lower()}: '
            f'{FINISH_BALLOON_OVERWEIGHT_REASON} '
            f'Transform back to {allowed} before the finish balloon.'
        )
    return None


def element_kind(name: str) -> str | None:
    """The element kind of an object's name: P_Box_03 -> P_Box,
    P_Modul_18_07 -> P_Modul_18."""
    for kind in ELEMENT_KINDS:
        if re.fullmatch(re.escape(kind) + r'_\d+\w*', name):
            return kind
    return None


class Mechanism(NamedTuple):
    key: str  # the group, or for a marker the start of its name ("PS_")
    name: str
    colour: tuple[int, int, int]
    note: str  # how it plays, as far as known


# The mechanisms, elements and markers, as the level views name them.
MECHANISMS = [
    Mechanism(
        'P_Modul_01',
        'pusher',
        (255, 120, 60),
        'stone key in a groove under the road and a frame with a target; woken near the ball',
    ),
    Mechanism('P_Modul_03', 'gate', (190, 140, 255), 'walls and a gate on a floor of its own'),
    Mechanism('P_Modul_08', 'swing', (120, 220, 120), 'a swing hung from a fixed frame'),
    Mechanism('P_Modul_17', 'rotating arms', (255, 90, 160), 'arms turning over the track'),
    Mechanism('P_Modul_18', 'fan', (80, 200, 255), 'lifts a paper ball 21 up'),
    Mechanism('P_Modul_19', 'flaps', (230, 200, 90), 'flaps on an axle'),
    Mechanism(
        'P_Modul_25', 'drawbridge', (255, 170, 60), 'plank the ball pushes over a gap 10 long'
    ),
    Mechanism('P_Modul_26', 'sack', (200, 120, 70), 'swings across the track'),
    Mechanism('P_Modul_29', 'plates', (140, 200, 200), 'nine plates'),
    Mechanism('P_Modul_30', 'seesaw', (170, 230, 70), 'a seesaw'),
    Mechanism(
        'P_Modul_34',
        'stone on box',
        (180, 180, 220),
        'stands on a box in a lower channel; drops flush when the box is pushed out',
    ),
    Mechanism(
        'P_Modul_37',
        'switch',
        (255, 60, 60),
        "a stone ball on the target tips the plank across the cross track's gap",
    ),
    Mechanism(
        'P_Modul_41', 'slabs', (60, 220, 200), 'tip under a wood or stone ball; paper crosses'
    ),
    Mechanism('P_Trafo_Paper', 'to paper', (245, 245, 245), 'ball changer'),
    Mechanism('P_Trafo_Stone', 'to stone', (150, 150, 160), 'ball changer'),
    Mechanism('P_Trafo_Wood', 'to wood', (190, 130, 70), 'ball changer'),
    Mechanism('P_Ball_Paper', 'paper ball', (235, 235, 210), 'loose ball to push'),
    Mechanism('P_Ball_Stone', 'stone ball', (120, 120, 130), 'loose ball to push'),
    Mechanism('P_Ball_Wood', 'wood ball', (170, 110, 50), 'loose ball to push'),
    Mechanism('P_Box', 'box', (150, 95, 50), 'box to push'),
    Mechanism('P_Dome', 'dome', (90, 170, 90), 'dome'),
    Mechanism('P_Extra_Point', 'extra point', (250, 220, 40), 'points'),
    Mechanism('P_Extra_Life', 'extra life', (250, 120, 200), 'a life'),
    Mechanism('PS_', 'start', (230, 40, 40), 'the level starts here'),
    Mechanism('PC_', 'checkpoint', (230, 40, 40), 'ends a sector'),
    Mechanism('PR_', 'reset point', (240, 110, 110), 'the ball comes back here'),
    Mechanism('PE_', 'balloon', (230, 40, 40), 'the level ends here'),
]


def mechanism_of(name: str, groups: list[str]) -> Mechanism | None:
    """The mechanism, element or marker an object is, by its groups or, for a
    marker, its name."""
    for mechanism in MECHANISMS:
        key = mechanism.key
        if key.endswith('_') and name.startswith(key) or key in groups:
            return mechanism
    return None
