"""Shared headless IVP constants and `All_Gameplay` log event parsers."""

from __future__ import annotations

import re

from ..core.types import BALL_ENTITY_NAMES
from ..game.death_zone_timing import DEFAULT_FRAME_MS

FRAME_MS_STR = f'{DEFAULT_FRAME_MS:g}'
ALL_BALL_ENTITIES = ','.join(BALL_ENTITY_NAMES.values())

GAMEPLAY_EVENT_RE = re.compile(r'^\[(\d+)\]\s+.+?#\d+ sends "([^"]+)" to All_Gameplay')
GAMEPLAY_FULL_EVENT_RE = re.compile(
    r'^\[(\d+)\]\s+.+?#(\d+) sends "([^"]+)" to All_Gameplay#(\d+)\s*$'
)
GAMEPLAY_OR_SOUND_EVENT_RE = re.compile(
    r'^\[(\d+)\]\s+Send Message#\d+ sends "([^"]+)" to (All_Gameplay|All_Sound)'
)
